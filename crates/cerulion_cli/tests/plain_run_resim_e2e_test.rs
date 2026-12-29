// SPDX-License-Identifier: AGPL-3.0-only
//! **THE PLAIN-RUN ACCEPTANCE.** The project's rule is that
//! every Flashback capture must be re-executable. This file is that claim on the
//! shape a robot actually runs: a plain `cerulion graph run`, no flags.
//!
//! # Why this file, when `flashback_resim_e2e_test` exists
//!
//! That file's arm (`a_capture_taken_off_a_real_record_run_is_a_bag_bag_play_resim_accepts`)
//! is the SAME closed loop driven by `graph run --record --single-process`. It is
//! the loop's proof on the shape somebody deliberately set up to record. Before
//! the always-on rings, that was the ONLY shape that could pass it: trace-ring tags were
//! stamped under `if record.is_some()`, so a plain run minted none, the always-on
//! window recorder was handed no `--ring`, and every capture of the DEFAULT run
//! shape reported `ResimGap::NoTrace`. The gate is `!no_rings` instead;
//! this file is the acceptance test for that flip, and it is deliberately its own
//! binary rather than an arm in the record file — the harnesses share no
//! workspace, no graph and no guard (that file's `BagdGuard` keys on the
//! `--record` bagd's own `--out recordings/fbresim_` cmdline, which a plain run
//! never produces).
//!
//! # The arms, and what each one alone cannot see
//!
//! 1. **THE LOOP** (`a_capture_taken_off_a_plain_run_is_a_bag_bag_play_resim_accepts`) —
//!    a plain 1-group multi-process run, a real `cerulion flashback`, and
//!    `cerulion bag play --resim all` on what it wrote. Exit 0 is the headline;
//!    the recorded frames are anchored to a HAND ORACLE first, so the exit code
//!    is a claim about real data rather than about an empty bag.
//! 2. **`--no-rings`** (`no_rings_takes_no_capture_and_its_attach_bag_is_refused_by_resim`) —
//!    by design, with no rings the window recorder is not spawned at
//!    all, so there is no capture to be un-resimmable. What an operator gets
//!    instead is asserted on BOTH surfaces: `cerulion flashback` reports that
//!    nothing answered, and a `bag record --run` attach to that same run carries
//!    the run's own DECLINED statement and is refused by `bag play --resim`.
//! 3. **THE ATTACH** (`a_bag_record_run_attach_to_a_plain_run_carries_its_trace`) —
//!    the OTHER consumer of the same rings. A capture proves the standing
//!    recorder can read them; this proves a recorder that arrives later can too,
//!    which is the half `run.json`'s ring declaration exists for.
//! 4. **NO-INERT-SHIPPING** (`a_flashback_switched_off_run_still_stamps_rings_for_a_later_attach`) —
//!    rings are NOT gated on the Flashback kill switch, or `bag record
//!    --run` would lose the trace on every `CERULION_FLASHBACK=off` run.
//! 5. **THE CO-TENANT** and the D4 run-half (`a_capture_holding_a_co_tenants_topic_is_still_a_bag_resim_accepts`,
//!    `a_run_writes_its_window_recorder_decision_into_run_json`); see their docs.
//! 6. **THE ONE-RANK FREE-RUN LOOP** (`a_free_run_one_rank_capture_resims_and_verifies_byte_exact_and_catches_a_changed_constant`):
//!    the same run under the explicit `CERULION_EXECUTION_MODE=free_run`
//!    spelling, a capture taken MID-RUN, `bag play --resim all --verify` exit 0
//!    twice with one report, and the perturbed ticker caught at exit 1 naming
//!    its topic. The negative control is the base tree: without the admission
//!    the same arm exits 2 by name at the resim.
//! 7. **THE DEFAULT TWIN** (`a_default_one_rank_capture_free_runs_and_resims_and_verifies_byte_exact`):
//!    arm 6 with the variable REMOVED from the run's environment. Free-run is
//!    the default for a multi-process run, so the capture must stamp
//!    `coordination: free_run`, the run must read `gating: recorded_wall`, and
//!    the whole loop must hold with nothing exported. A default that fell back
//!    to lockstep fails it at the stamp.
//! 8. **THE OPT-OUT TWIN** (`a_lockstep_opt_out_one_rank_capture_stamps_lockstep_and_resims_and_verifies_byte_exact`):
//!    the same loop under `CERULION_EXECUTION_MODE=lockstep`: the capture
//!    stamps `coordination: lockstep`, the run reads `gating: quantum`, and the
//!    mid-run resume is the ordinary lockstep one. Arms 7 and 8 are each
//!    other's positive control: both read the stamp and the label, and the two
//!    answers differ.
//! 9. **THE WINDOW HEAD** (`a_one_rank_capture_whose_window_starts_after_the_first_reads_verifies_by_read_identity`):
//!    arm 6's loop with the rolling window shortened below the run's age and
//!    checkpoints inside it, so the capture holds none of the run's first
//!    reads and their writer annotations. It begins at a checkpoint window
//!    head, whose first boundary carries bit 0, and `--verify` feeds it by
//!    read identity: exit 0 twice with one report, the perturbed ticker exit 1.
//! 10. **THE WINDOW-HEAD COUNT** (`the_window_heads_of_the_plain_run_graph_stay_clear_of_its_stage_rims`):
//!     a capture taken as arm 9's is, and captures at a short cadence taken off
//!     one run until their window heads reach a floor (a capture holds few,
//!     since it resumes from one of the last checkpoints the recorder holds at
//!     its close), measured per read stage: the records each window staged
//!     where its reopened runs open, against the stage's rim, with no window
//!     at its rim or with an overflow marker there, and a `--verify` of every
//!     capture that refuses neither `read_log_record_dropped` nor
//!     `read_identity_batch_unattributed`. Each stage of each capture prints
//!     one `WINDOW_HEADS` line.
//!
//! Arms 1, 3 and 5 drive the DEFAULT execution mode and SAY SO
//! (`DEFAULT_MODE_ENV`) rather than leaving it to whatever a plain run happens
//! to resolve to, and each derives its frame-stamp rule from the `gating`
//! label that mode implies. A multi-process run free-runs, so a capture off
//! any of them may legitimately carry a bounded catch-up burst, which the
//! strict lockstep rule forbids.
//!
//! # What each arm alone catches
//!
//! Each fails EXACTLY the arm that is named for it, with the others green — which
//! is the evidence the arms cover different seams rather than several spellings
//! of one. (Arm 5, the co-tenant acceptance, was added later and has its
//! own verification recorded separately below.)
//!
//! - `&& !flashback_switched_off()` added to the ring-stamping predicate
//!   (`graph_cmd.rs`'s `if !no_rings`) fails EXACTLY arm 4, at the run's own
//!   `DECLINED scheduler-trace rings at launch` — the kill switch reaching a
//!   plane it has no business reaching. Arms 1-3 run with the plane ON, so that
//!   addition is inert for them and they stay green.
//! - The supervisor handing its window recorder NO rings
//!   (`ring_names: &flashback_ring_names[..0]` — the slice rather than `&[]`,
//!   because `unused_variables = deny` refuses the naive form) fails EXACTLY
//!   arm 1, and it fails it with exactly this report:
//!   `"resimmable": false`, `"trace_rings_configured": 0`, and the
//!   `ResimGap::NoTrace` sentence. Arms 2-4 never look at a capture.
//! - Deleting the declined-plane refusal (`if state_rings.declines_state_plane()` →
//!   `if false`, so the attach SWEEPS the run's state rings) fails EXACTLY
//!   arm 3, on the attachment the sweep produces: `a DECLINED attach sweeps no
//!   state rings, so it writes no `__cerulion/state_coverage.json``. Arm 3 sees
//!   this only because the attach does not race the worker's first
//!   step — see the note in its body.
//!
//! # The declined-plane refusal, and where each half of it is pinned
//!
//! A `bag record --run` attach must REFUSE state-ring
//! discovery when a standing recorder already holds the run's state rings —
//! those are `OverrunPolicy::Backpressure`, where every consumer stores its
//! cursor into ONE shared header slot, so two of them lap each other. Under
//! the default configuration every plain run has a standing window recorder, so arm 3
//! drives exactly that shape.
//!
//! It IS implemented, and the two halves are pinned apart because
//! they fail apart. The RUN's half — that a real `graph run` writes its
//! window-recorder decision into `run.json` under `state_ring_consumer` — is
//! arm 5 below, which needs a real binary and is why it lives here. The
//! ATTACH's half — that the reader refuses on `standing`, proceeds on `none`,
//! and proceeds-with-a-warning on an absent key — is pinned over hand-written
//! manifests in `cerulion_cli_engine/tests/bag_record_run_attach_test.rs`,
//! where every state is reachable without spawning a graph to produce it.
//!
//! Arm 3 drives the `standing` row of that table over a REAL run: it asserts
//! the bag's own `state_rings` statement as well as the trace, which is the one
//! thing a hand-written manifest cannot check — that a real plain run and a real
//! attach reach the decline at all. (See the note
//! in its body about what is timing-shaped.) The refusal is scoped to
//! the STATE plane, which is the point of the note below — the two ring kinds
//! have different consumer rules, and the bag still carries its TRACE.
//!
//! Note the contrast, because the two rings differ and the difference is the
//! whole reason arm 3 works at all: a TRACE ring is `FailLoud`, where each
//! consumer holds a LOCAL cursor and publishes nothing, so one producer and N
//! independent readers is sound by design, which is exactly what
//! arm 3 exercises, a standing window recorder and a mid-run attach reading the
//! same rings.
//!
//! # The hand oracle, and why it is what it is
//!
//! The graph is the repo's standard record fixture pair — `ticker`
//! (`test_node_macro_period_cdylib`, `period_ms = 50`) feeding `relay`
//! (`test_node_macro_data_trigger_cdylib`), both publishing `geometry_msgs/Vector3`.
//! Read off those two fixtures' SOURCE, every frame either node publishes is a
//! 40-byte wire header carrying `Vector3::SCHEMA_HASH` followed by 24 bytes of
//! zero: the ticker writes `cmd.x = 0.0` and touches nothing else, and the relay
//! forwards that same `x`. So the oracle is written from the fixtures, not read
//! off the run, and it is checked BEFORE the resim — a bag whose frames are not
//! what those nodes produce makes an exit-0 resim prove nothing.
//!
//! The rest of the wire HEADER carries the other half — `total_size`, an empty
//! offset table, a strictly ascending `sequence` and a strictly advancing
//! gating-clock `timestamp_ns`. That is the part a constant payload cannot
//! state, and it is what a bag carrying a frame twice, or one whose headers were
//! re-stamped, would break.
//!
//! # `--resim all`, and why there is no `--verify` leg
//!
//! Exit 0 from a bare `--resim all` means "the re-execution could be performed" —
//! replay-grade bag, cdylibs loaded, no candidate panic — which is the gate
//! the always-on rings moved.
//!
//! `--verify` is deliberately NOT driven, and that was MEASURED rather than
//! inherited from the `--record` sibling's convention: a rolling window is lossy
//! by construction, so the re-execution produces frames the window dropped and
//! every frame after the first hole carries a shifted `sequence`. Driven for
//! real: `recorded 817 frame(s), replay produced 837`, first difference at byte
//! 20 — the sequence field — 0 of 2 topics matched, on a capture the same
//! command had just accepted. The full reasoning sits at the end of arm 1.
//!
//! Hermetic on every axis: `CERULION_NETWORK=off` (no gateway, no scouting),
//! `CERULION_HOME` and `CERULION_FLASHBACK_DIR` under the test's own tempdir.
//! `#![cfg(unix)]` (signals, `pgrep`, the recorder and the trigger channel all
//! are) and `#[serial]`: the run's data plane AND the `/__cerulion/flashback`
//! trigger channel are on the DEFAULT iceoryx2 namespace, so two of these at once
//! would answer each other's requests. Per-arm unique graph prefixes keep topic
//! names apart from the sibling suites and from a SIGKILLed earlier run of this
//! one.
//!
//! Prerequisites:
//! `cargo build -p test_node_macro_period_cdylib -p test_node_macro_data_trigger_cdylib \
//!  -p test_node_macro_period_perturbed_cdylib`

#![cfg(not(target_os = "macos"))]
// WAIVED WHOLE on macOS: upstream iceoryx2 0.10.0 defect 2034. Every arm here
// spawns a `cerulion` supervisor child that loads plugin nodes, and on macOS such a
// process cannot create any further event resource. The mechanism, the derivation
// that selects this file, and the coverage this costs are stated once in
// `cerulion_core/tests/upstream_waivers_test.rs`. Runs normally on Linux.
#![cfg(unix)]

use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

// The capture's coverage manifest is read back through the SAME type
// a `--record` bag's is — that the two artifacts carry ONE document is the whole
// point, so parsing it some other way would not check the claim.
use cerulion_bagd::{
    RecordCoverage, TapSource, TappedTopic, CAPTURE_RECORDER_HEALTH_ATTACHMENT,
    RECORD_COVERAGE_ATTACHMENT,
};
use cerulion_core::trace_ring::{
    unpack_read_outcome_meta, TraceRingRecord, READ_OUTCOME_BATCH_FRAME,
    READ_OUTCOME_DRAINED_BATCH, READ_OUTCOME_SERVED, READ_OUTCOME_TAKEN, RECORD_TYPE_READ_OUTCOME,
    RECORD_TYPE_STEP_BOUNDARY, STEP_BOUNDARY_FLAG_RUNS_REOPENED,
};
use cerulion_core::transport::subscriber::ListenerDrain;
use cerulion_core::wake::{FdWake, FdWakeSet};
use cerulion_core::wire::{MaxSliceLen, WireHeader};
use cerulion_core::TransportManager;
use indexmap::IndexSet;
use serial_test::serial;

mod mp_support;
mod saved_checkpoint;
use mp_support::{
    dylib_file, fixture_cdylib, read_file, send_signal, window_head_occupancy, ChildGuard,
};

const PERIOD_FIXTURE: &str = "test_node_macro_period_cdylib";
const RELAY_FIXTURE: &str = "test_node_macro_data_trigger_cdylib";

/// Generous liveness ceilings. Load can delay every one of these; none is a wall
/// stated in units of the thing under test (the load-robustness rule).
const READY_DEADLINE: Duration = Duration::from_secs(90);
/// The capture verb waits out the default post window (15 s) and then the bag
/// write, so its ceiling is generous by a wide margin.
const CAPTURE_COMPLETES: Duration = Duration::from_secs(240);
const EXIT_DEADLINE: Duration = Duration::from_secs(60);
const RESIM_COMPLETES: Duration = Duration::from_secs(300);
/// `bag record --run --duration N` stops itself; this bounds the wait for it.
const ATTACH_COMPLETES: Duration = Duration::from_secs(180);
/// A LIVENESS ceiling for the wait until the run's worker has provably executed
/// steps (arm 3's mid-run precondition).
///
/// A ceiling on a CONDITION, never a sleep, and stated in seconds rather than in
/// multiples of the fixture's 50 ms period. Load can only make the wait LONGER,
/// which is the direction that keeps the property true.
const WORKER_STEPPED_DEADLINE: Duration = Duration::from_secs(90);
/// How often that wait asks.
const WORKER_STEPPED_POLL: Duration = Duration::from_millis(10);
/// How many ticker frames prove the worker is PAST its first step.
///
/// ONE would not be enough, and the reason is the push order: a step's boundary
/// record and the fires inside it are two separate pushes, so a single observed
/// frame leaves it open whether step 0's boundary has been pushed yet. Frames
/// from several distinct steps close that whichever order the two take — the
/// ticker fires at most once per step, so N frames means N steps executed.
///
/// 5 rather than 2 is margin, and it is nearly free: the fixture's period is
/// 50 ms, so this is ~250 ms of a run whose recorder then takes a whole process
/// spawn to arrive.
const WORKER_STEPPED_FRAMES: usize = 5;

/// The run has FINISHED deciding whether to hold a rolling window.
///
/// Emitted unconditionally after the spawn decision, which is what makes it
/// usable as a landmark: the GO breadcrumb is emitted BEFORE that decision, so a
/// snapshot taken there is a snapshot of the moment before the code under test
/// has run.
const FLASHBACK_DECISION: &str = "the window-recorder decision for this run is taken";

/// The window recorder is up and holding.
const WINDOW_HELD: &str = "flashback: holding a rolling window";

/// The ATTACHING recorders in this file record the run's DECLARED topics and
/// nothing else, so their assertions are about the run under test rather than
/// about whatever else the desk happens to be publishing.
///
/// It is set only where it is LEGAL. The always-on WINDOW recorder cannot take
/// it: `write_flashback_topics` hands that child an empty `--topics-json` ON
/// PURPOSE (the live-discovery argument applied to a black box: a static
/// declaration can name four topics while ~71 dynamically-registered bridge
/// routes stream unrecorded, as measured on a Unitree Go2), so with discovery off it refuses
/// to arm at all — in its own words: `the topic list is empty and live discovery
/// is OFF, so this recorder would tap NOTHING for its whole life`. See
/// [`assert_capture_holds_only_this_runs_topics`] for what that costs the
/// capture arm.
const DISCOVERY_OFF: (&str, &str) = ("CERULION_RECORD_DISCOVERY", "off");

/// A prefix no other run on this machine can be using.
///
/// These arms publish on the DEFAULT iceoryx2 namespace and graph topics are
/// SINGLE-WRITER, so a fixed prefix collides with a publisher port left behind by
/// an earlier SIGKILLed run of the same test — which is exactly what a failing
/// arm's own `ChildGuard` teardown produces, so the next run fails for a reason
/// that has nothing to do with what it asserts.
fn unique_prefix(stem: &str) -> String {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.subsec_nanos())
        .unwrap_or(0);
    format!("{stem}{}{nanos}", std::process::id())
}

/// Strip CSI escape sequences.
///
/// `tracing`'s fmt layer wraps a field's NAME and its `=` in escapes (its `ansi`
/// default is a compile-time feature, not a tty probe), so `window="…"` is NOT a
/// substring of the raw capture and a `key=value` assertion against it is
/// silently unsatisfiable. Same helper, same reason, as `flashback_argv_e2e_test`.
fn strip_ansi(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out: Vec<u8> = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == 0x1b {
            i += 1;
            if i < bytes.len() && bytes[i] == b'[' {
                i += 1;
                while i < bytes.len() && !bytes[i].is_ascii_alphabetic() {
                    i += 1;
                }
                i += 1;
            }
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

/// The 1-GROUP multi-process workspace: `ticker` (Period) -> `relay`
/// (DataTrigger), both in ONE process group.
///
/// The group is DECLARED rather than derived, and that is the arm's shape rather
/// than a convenience. An unpartitioned two-node graph derives PROCESS-PER-NODE
/// under the default, i.e. two workers, two state rings, and the capture
/// judge's `MultiRing` refusal — a real limitation, and not the one
/// this file is about. One group gives a genuine multi-process run (the
/// supervisor never collapses to a monolith, even at one group) with the single
/// worker ring the judge can reason about.
fn build_workspace(root: &Path, prefix: &str) {
    std::fs::create_dir_all(root.join("graphs")).unwrap();
    std::fs::create_dir_all(root.join("target/debug")).unwrap();
    std::fs::write(
        root.join("Cargo.toml"),
        "[workspace]\nresolver = \"2\"\nmembers = []\n",
    )
    .unwrap();
    let fixtures = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("test_fixtures");
    for (node_type, fixture) in [("ticker", PERIOD_FIXTURE), ("relay", RELAY_FIXTURE)] {
        std::fs::create_dir_all(root.join(format!("nodes/{node_type}/src"))).unwrap();
        std::fs::copy(
            fixtures.join(fixture).join("src/lib.rs"),
            root.join(format!("nodes/{node_type}/src/lib.rs")),
        )
        .expect("copy fixture src");
        std::fs::copy(
            fixture_cdylib(fixture),
            root.join("target/debug").join(dylib_file(node_type)),
        )
        .expect("copy fixture cdylib");
    }
    std::fs::write(
        root.join("graphs/plainrun.yaml"),
        format!(
            "name: plainrun\n\
             prefix: {prefix}\n\
             process_groups:\n\
             \x20 p0:\n\
             \x20 - ticker\n\
             \x20 - relay\n\
             nodes:\n\
             - id: ticker\n\
             \x20 type: ticker\n\
             \x20 inputs: []\n\
             \x20 outputs:\n\
             \x20 - name: cmd\n\
             \x20\x20\x20 schema: geometry_msgs/Vector3\n\
             - id: relay\n\
             \x20 type: relay\n\
             \x20 inputs:\n\
             \x20 - name: trigger_in\n\
             \x20\x20\x20 source: ticker/cmd\n\
             \x20 outputs:\n\
             \x20 - name: cmd\n\
             \x20\x20\x20 schema: geometry_msgs/Vector3\n"
        ),
    )
    .unwrap();
}

/// A running `graph run` that reaps its WORKERS on the way out, panic or not.
///
/// `RunGuard` exists because a SIGKILLed supervisor cannot run its own teardown
/// — its `graph run-worker` children would be re-parented to init and keep
/// publishing on the DEFAULT iceoryx2 namespace, where the NEXT arm's window
/// recorder taps them (see [`assert_capture_holds_only_this_runs_topics`]). The
/// inner `ChildGuard` tears down the whole process GROUP and reports any
/// survivor, so this type's job is narrow: send the SIGINT the
/// supervisor HANDLES, so the graceful path runs before the group teardown.
///
/// MEASURED, and it is why this type exists rather than a bare `ChildGuard`: an
/// early version of arm 2 panicked on an assertion, leaked its worker, and the
/// next full-file run failed arm 1 with `/plainnr…/ticker/cmd` in a capture that
/// had nothing to do with it. A leaked worker outlives the whole test binary, so
/// the damage is not confined to the run that leaked it.
///
/// SIGINT first, because that is the signal the supervisor HANDLES: it drives
/// the graceful shutdown that reaps the workers. The inner `ChildGuard`'s
/// SIGKILL still runs afterwards and is a no-op on an already-exited child.
struct RunGuard(ChildGuard);

impl RunGuard {
    fn pid(&self) -> u32 {
        self.0.id()
    }
}

impl Drop for RunGuard {
    fn drop(&mut self) {
        // A REAPED child's pid is free for the kernel to reuse, and a raw
        // kill(2) — unlike `Child::kill`, which refuses after a wait — would
        // deliver SIGINT to whatever unrelated process now holds it. Every
        // happy-path arm reaches this Drop AFTER `stop_run` has already
        // reaped, so consult the cached status first and signal only a child
        // this guard still owns; an unobservable child (`Err`) is treated as
        // not-ours, because an unjustified signal is worse than a leak
        // the inner `ChildGuard`'s (reap-safe) SIGKILL still bounds.
        if !matches!(self.0.try_wait_noting(), Ok(None)) {
            return;
        }
        let pid = self.pid();
        // SAFETY: kill(2) with a pid this process still owns (un-reaped, per
        // the try_wait gate above) and a valid signal; no memory is touched.
        // ESRCH on a child that exits between the gate and this call is the
        // expected no-op — un-reaped, its pid cannot be reused.
        unsafe {
            libc::kill(pid as libc::pid_t, libc::SIGINT);
        }
        let _ = self.0.wait_bounded(EXIT_DEADLINE);
    }
}

/// Spawn `cerulion graph run plainrun` with the given extra flags and env,
/// hermetic on all three axes.
fn spawn_run(
    root: &Path,
    home: &Path,
    flashbacks: &Path,
    extra: &[&str],
    env: &[(&str, &str)],
) -> (RunGuard, PathBuf) {
    let stderr_path = root.join("run.stderr");
    let mut args = vec!["graph", "run", "plainrun", "--no-validate"];
    args.extend_from_slice(extra);
    let mut cmd = Command::new(env!("CARGO_BIN_EXE_cerulion"));
    // HERMETIC on the execution mode: the supervisor reads
    // `CERULION_EXECUTION_MODE` from ITS environment, which this spawn
    // forwards, so a value exported by the developer's shell would otherwise
    // decide every arm. Removed first; an arm that names a mode passes it in
    // `env`, which is applied after this line.
    cmd.env_remove("CERULION_EXECUTION_MODE")
        .env("RUST_LOG", "cerulion=info,cerulion_cli_engine=info");
    for (k, v) in env {
        cmd.env(k, v);
    }
    cmd.args(&args)
        .current_dir(root)
        .env_remove("CARGO_TARGET_DIR")
        .env("CERULION_NETWORK", "off")
        .env("CERULION_HOME", home)
        .env("CERULION_FLASHBACK_DIR", flashbacks)
        .stdin(Stdio::null())
        .stdout(Stdio::from(
            std::fs::File::create(root.join("run.stdout")).unwrap(),
        ))
        .stderr(Stdio::from(std::fs::File::create(&stderr_path).unwrap()));
    // A PLAIN `graph run`: no `--single-process`, so the auto-partitioner derives a partition
    // and this supervisor has workers to tear down.
    let guard = ChildGuard::spawn_group_leader(&mut cmd).expect("spawn cerulion graph run");
    (RunGuard(guard), stderr_path)
}

/// Bounded poll for `needle` in the growing log; panics at the deadline (the
/// caller's `ChildGuard` reaps on the unwind).
fn wait_for_log_line(child: &mut ChildGuard, path: &Path, needle: &str) {
    let start = Instant::now();
    loop {
        if read_file(path).contains(needle) {
            return;
        }
        // A DEAD graph is a different diagnosis from a slow one, and both look
        // identical from a log poll — the run's own stderr is empty in exactly
        // the case where it failed before logging anything.
        if let Ok(Some(status)) = child.try_wait_noting() {
            panic!(
                "graph run EXITED ({status:?}) before logging {needle:?}; stderr:\n{}",
                read_file(path)
            );
        }
        assert!(
            start.elapsed() < READY_DEADLINE,
            "log line {needle:?} not seen within {READY_DEADLINE:?}; log so far:\n{}",
            read_file(path)
        );
        std::thread::sleep(Duration::from_millis(50));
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

/// SIGINT the run and require a clean exit.
fn stop_run(guard: &mut RunGuard, stderr_path: &Path) {
    send_signal(guard.pid(), libc::SIGINT);
    let status = guard.0.wait_bounded(EXIT_DEADLINE).unwrap_or_else(|| {
        panic!(
            "the run did not exit on SIGINT — stderr:\n{}",
            read_file(stderr_path)
        )
    });
    assert_eq!(
        status.code(),
        Some(0),
        "a graceful SIGINT exits cleanly: {status:?} — stderr:\n{}",
        read_file(stderr_path)
    );
}

/// One millisecond, in the nanoseconds the wire header stamps.
const NS_PER_MS: u64 = 1_000_000;

/// The fixture ticker's `period_ms = 50`, in nanoseconds: the unit the
/// free-run burst bound below is DERIVED in rather than tuned against.
const FIXTURE_PERIOD_NS: u64 = 50 * NS_PER_MS;

/// The most frames one step may stamp with the SAME gating-clock target,
/// whatever its own advance says it owes.
///
/// A run this long means a step that charged the clock more than
/// `7 * 50 ms = 350 ms` (the derived ceiling is `advance.div_ceil(period)`, so
/// eight frames are owed from just past seven periods) on a two-node fixture
/// whose whole job is to publish 24 zero bytes, which is the "the clock stopped
/// advancing per step" shape and not a catch-up. The deepest burst ever
/// measured is TWO frames (see
/// [`gating_stamp_violation`]), so a loaded machine has 4x of room before it
/// reaches this.
const MAX_CATCH_UP_BURST_FRAMES: usize = 8;

/// Which coordination contract the run under test executed under.
///
/// A PARAMETER rather than one rule for every caller because the gating clock
/// stamps frames differently in the two, and the looser of the two rules is
/// blind to a fault the stricter one catches. See [`gating_stamp_violation`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Gating {
    /// `CERULION_EXECUTION_MODE=lockstep`, the OPT-OUT: the quantum is the
    /// TIGHTEST period in the graph, so a step never owes a `period_ms` node a
    /// second fire and every frame carries its own boundary target.
    Lockstep,
    /// `CERULION_EXECUTION_MODE=free_run`: the rank's controlled clock advances
    /// ONCE per step by the measured wall elapsed and is CONSTANT within the
    /// step.
    FreeRun,
}

/// The frame-stamp rule implied by the `gating` label an arm states.
///
/// ONE source for the two halves of the same fact. A shared arm body already
/// says which gating clock it expects `run.json` to name (`want_gating`), and
/// the stamp rule is a PROPERTY of that clock rather than an independent
/// choice: `quantum` is the tightest period, so a step never owes a
/// `period_ms` node a second fire and every frame carries its own boundary
/// target; `recorded_wall` is constant within a step, so it admits the bounded
/// catch-up burst. Deriving the rule here is what stops a body shared by arms
/// of DIFFERENT modes from judging one of them under the other's rule, which
/// is strictly weaker (see [`gating_stamp_violation`]) and would pass a fault
/// the strict rule catches.
///
/// An unknown label PANICS rather than defaulting: a new gating clock has to
/// state its stamp contract, and a silent fallback to the loose rule is the
/// exact hole this exists to close.
fn stamp_rule_for(want_gating: &str) -> Gating {
    match want_gating {
        "quantum" => Gating::Lockstep,
        "recorded_wall" => Gating::FreeRun,
        other => panic!(
            "no frame-stamp rule is stated for the gating label `{other}`: name its \
             contract in `stamp_rule_for`, never judge it under whichever rule happens to \
             be the default"
        ),
    }
}

/// **THE DEFAULT EXECUTION MODE, SPELLED OUT**, and the `gating` label
/// `run.json` reads under it.
///
/// A multi-process `graph run` FREE-RUNS unless the operator opts out, so this
/// pair is what a plain run resolves to. An arm whose subject is the recorder
/// plane rather than the coordination contract hands `spawn_run` this env
/// instead of an empty one, so it STATES the mode it executes under, and it
/// derives its frame-stamp rule from [`DEFAULT_MODE_GATING`] through
/// [`stamp_rule_for`] rather than naming a [`Gating`] variant by hand. The two
/// halves therefore move together, which is the property a hand-written
/// `Gating::Lockstep` on a plain run did not have: the mode flipped to free
/// run under it, the strict rule stayed, and the first machine slow enough to
/// produce a catch-up burst failed an arm about recording.
const DEFAULT_MODE_ENV: &[(&str, &str)] = &[("CERULION_EXECUTION_MODE", "free_run")];

/// The `gating` label [`DEFAULT_MODE_ENV`] implies; see its doc.
const DEFAULT_MODE_GATING: &str = "recorded_wall";

/// **THE GATING-CLOCK STAMP RULE**, as a pure function over one topic's stamps
/// so that BOTH of its sides can be pinned by hand oracles rather than by a run
/// that happens to produce the shape.
///
/// Returns the reason the series breaks the rule, or `None`.
///
/// # Lockstep: STRICTLY increasing, no exception
///
/// The quantum is the tightest period, so a step cannot owe a `period_ms` node
/// two fires and two frames of one topic cannot share a boundary target.
///
/// # Free run: strictly increasing EXCEPT a catch-up burst, which must LOOK like one
///
/// A free-run rank's clock advances once per step by the measured wall elapsed
/// and is constant within the step, so a wall-delayed step fires the node for
/// every period it owes and stamps each of those frames with the same target,
/// which is exactly what a resim re-advances to. Measured on one Linux capture:
/// 345 ticker frames, 338 deltas at 50 ms, and exactly TWO 0 ns deltas, each
/// right after a 101 ms / 110 ms step and followed by a 49 ms / 40 ms one.
///
/// # Why a BOUND, and why these
///
/// "Never decreasing, and the last exceeds the first" is not a rule: over N
/// frames it admits N-2 consecutive EQUAL stamps. A gating clock that stopped
/// advancing per step (one quantised to a coarse tick, or advanced on the
/// anchor cadence instead of per step) passes it unseen, and the STRICT
/// sequence check cannot see it either, because sequences are the producer's
/// commit counter and keep counting through a frozen clock. The measured
/// justification for admitting anything at all was 2 zero deltas in 345 frames;
/// that rule admits 343.
///
/// So a zero delta is admitted only where it is SHAPED like the burst:
///
/// 1. **The advance that produced the repeated target exceeded one period.** A
///    step the clock charged 50 ms or less owes exactly ONE fire, so a second
///    frame at that target is not a catch-up.
/// 2. **The run is no longer than that advance OWES AT ANY PHASE.** How many
///    fires an advance of `d` owes is NOT `d / 50 ms`: it depends on where the
///    node's deadline sits inside that advance. A fire leaves the deadline in
///    `(now, now + 50 ms]` (`period_advance` carries it by whole periods until
///    it is strictly past `now`), so a step at `now + d` fires the node
///    `(d - offset) / 50 ms + 1` times for that offset, which is largest at the
///    smallest offset. The phase-independent ceiling is therefore
///    `d.div_ceil(50 ms)`: a 99 ms advance owes TWO fires and a 101 ms advance
///    owes THREE, and the plain quotient refuses the last frame of each. The
///    measured 101 ms step carried 2 frames, well inside that.
///    [`MAX_CATCH_UP_BURST_FRAMES`] caps it on top of that, which is what makes
///    a coarse-tick or anchor-cadence clock FAIL: those repeat a target far
///    longer than any advance a healthy step takes.
///
///    `the_derived_bound_covers_every_phase_the_scheduler_can_fire_from` pins
///    this against `period_advance` itself, the ONE advance the live scheduler
///    and the replay re-derivation both call, rather than against a hand
///    number, and it pins BOTH directions: no phase may fire more than the
///    ceiling, and some phase must fire exactly it.
///
/// The one place rule 1 cannot apply is the series' FIRST stamp run: a rolling
/// window trims its head at an arbitrary frame, so a capture may legitimately
/// begin part-way through a burst with the advance that produced it cut away.
/// There the absolute ceiling stands alone: a long stall at the head still
/// fails, a trimmed burst does not.
fn gating_stamp_violation(stamps: &[u64], gating: Gating) -> Option<String> {
    // The advance the most recent step charged the clock (`None` until the
    // series shows one), and how many frames already carry the target it
    // produced.
    let mut last_advance: Option<u64> = None;
    let mut run_len: usize = 1;
    for (i, pair) in stamps.windows(2).enumerate() {
        let (prev, cur) = (pair[0], pair[1]);
        let frame = i + 1;
        if cur < prev {
            return Some(format!(
                "runs the gating clock BACKWARDS at frame {frame} ({prev} -> {cur})"
            ));
        }
        if cur > prev {
            last_advance = Some(cur - prev);
            run_len = 1;
            continue;
        }
        if gating == Gating::Lockstep {
            return Some(format!(
                "repeats the stamp {cur} at frame {frame}, and under lockstep the quantum is \
                 the tightest period: a step never owes a `period_ms` node a second fire, so \
                 every frame carries its own boundary target"
            ));
        }
        run_len += 1;
        let ceiling = match last_advance {
            // Head of the series: the window trimmed whatever advance produced
            // this target, so only the absolute ceiling can speak.
            None => MAX_CATCH_UP_BURST_FRAMES,
            Some(d) if d <= FIXTURE_PERIOD_NS => {
                return Some(format!(
                    "repeats the stamp {cur} at frame {frame} after a step advance of {d} ns, \
                     which is not more than the fixture's {FIXTURE_PERIOD_NS} ns period: a step \
                     the clock charged one period owes ONE fire, so this is a clock that stopped \
                     advancing per step and not a CATCH-UP BURST"
                ));
            }
            // `div_ceil`, never the plain quotient: rule 2 above, and
            // `the_derived_bound_covers_every_phase_the_scheduler_can_fire_from`.
            Some(d) => (d.div_ceil(FIXTURE_PERIOD_NS) as usize).min(MAX_CATCH_UP_BURST_FRAMES),
        };
        if run_len > ceiling {
            let advance = last_advance.map_or_else(
                || "an advance the window trimmed away".to_string(),
                |d| format!("a {d} ns step advance"),
            );
            return Some(format!(
                "carries the stamp {cur} on {run_len} frames (through frame {frame}), past the \
                 {ceiling} that {advance} owes at a {FIXTURE_PERIOD_NS} ns period (absolute \
                 ceiling {MAX_CATCH_UP_BURST_FRAMES}): a CATCH-UP BURST cannot be that long, \
                 and a clock quantised to a coarse tick or advanced on the anchor cadence \
                 instead of per step is exactly this shape"
            ));
        }
    }
    None
}

/// **THE HAND ORACLE.** Every frame these two fixtures publish, written from
/// their SOURCE rather than read off the run.
///
/// `ticker` (`period_ms = 50`) writes `cmd.x = 0.0` and touches no other field;
/// `relay` forwards `cmd.x = trigger_in.x`. `geometry_msgs/Vector3` is three
/// `f64`s and carries no variable field, so a frame on either topic is exactly a
/// 40-byte wire header plus 24 zero bytes.
///
/// Also asserts the per-topic wire SEQUENCE is STRICTLY ASCENDING, which is the
/// half a constant payload cannot state: a bag carrying a frame twice, or one
/// whose sequences were re-stamped, breaks it while every payload still matches.
///
/// STRICTLY ASCENDING and not GAP-FREE, and that distinction is MEASURED rather
/// than assumed. An oracle that demands gap-free fails
/// against a real capture on `…/ticker/cmd` at `[…, 58, 59, 65, 66, …]` — a
/// five-frame hole. A rolling window is fed by ordinary data-only taps, so a
/// burst past a tap's provisioned queue depth is the documented `frames_lost`
/// class and the capture's own `record_health.json` accounts for it;
/// gap-free is a property of the PRODUCER's commit counter, never a
/// promise about what a recorder caught. Demanding it here would make this arm
/// fail on a healthy robot for a reason that has nothing to do with the property under test.
///
/// `gating` is the coordination contract the run under test executed under, and
/// it decides the STAMP rule: strictly increasing under lockstep, strictly
/// increasing except a bounded catch-up burst under free run. The caller states
/// it rather than the bag, and every caller driving a real run derives it from
/// the `gating` label that run's execution mode implies (see
/// [`stamp_rule_for`]), so the arm that opts out to lockstep keeps the strict
/// rule while the arms on the default are judged under the rule their clock
/// actually obeys. See [`gating_stamp_violation`] for what the loose rule
/// cannot catch.
fn assert_frames_match_the_fixture_oracle(
    bag: &Path,
    prefix: &str,
    context: &str,
    gating: Gating,
) -> usize {
    let reader = cerulion_bag::BagReader::open(bag)
        .unwrap_or_else(|e| panic!("{context}: open {}: {e}", bag.display()));
    let (msgs, completeness) = reader
        .recover_messages()
        .unwrap_or_else(|e| panic!("{context}: recover: {e}"));
    assert!(
        completeness.is_finalized(),
        "{context}: the bag must be finalized, got {completeness:?}"
    );

    const VECTOR3_WIRE_BYTES: usize = 24;
    const HEADER_BYTES: usize = WireHeader::SIZE;
    let hash =
        <native_ros2_messages::geometry_msgs::Vector3 as cerulion_core::ShmMessage>::SCHEMA_HASH;

    let mut graph_frames = 0usize;
    for topic_suffix in ["ticker/cmd", "relay/cmd"] {
        let topic = format!("/{prefix}/{topic_suffix}");
        let mut seqs: Vec<u32> = Vec::new();
        let mut stamps: Vec<u64> = Vec::new();
        for m in msgs.iter().filter(|m| m.topic == topic) {
            assert_eq!(
                m.data.len(),
                HEADER_BYTES + VECTOR3_WIRE_BYTES,
                "{context}: a {topic} frame is a wire header plus a fixed Vector3 — these \
                 fixtures publish nothing else"
            );
            let header = cerulion_core::wire::WireHeader::read_from_buf(&m.data[..HEADER_BYTES])
                .unwrap_or_else(|| panic!("{context}: {topic} frame carries no readable header"));
            assert_eq!(
                header.schema_hash, hash,
                "{context}: {topic} carries geometry_msgs/Vector3"
            );
            assert_eq!(
                &m.data[HEADER_BYTES..],
                &[0u8; VECTOR3_WIRE_BYTES][..],
                "{context}: `ticker` writes `cmd.x = 0.0` and touches nothing else, and `relay` \
                 forwards that x — so every {topic} payload is 24 zero bytes. A frame that is \
                 not makes the resim below a claim about data these nodes did not produce."
            );
            assert_eq!(
                header.total_size as usize,
                HEADER_BYTES + VECTOR3_WIRE_BYTES,
                "{context}: {topic} the header's own `total_size` agrees with the frame it \
                 heads — a header that describes a different frame is the one shape a payload \
                 comparison cannot see"
            );
            assert_eq!(
                header.offset_table_count, 0,
                "{context}: {topic} `geometry_msgs/Vector3` carries no variable field, so its \
                 offset table is empty"
            );
            seqs.push(header.sequence);
            stamps.push(header.timestamp_ns);
            graph_frames += 1;
        }
        assert!(
            !seqs.is_empty(),
            "{context}: {topic} must carry frames, or the resim's exit code says nothing"
        );
        for pair in seqs.windows(2) {
            assert!(
                pair[1] > pair[0],
                "{context}: {topic} sequences are STRICTLY ascending — a bag carrying a frame \
                 twice, or one whose sequences were re-stamped, breaks this while every \
                 constant payload above still matches. Got {seqs:?}"
            );
        }
        // The gating-clock stamp: nonzero, then the mode's own rule. The STRICT
        // sequence check above is what catches a frame carried twice or
        // re-stamped, in either mode; the rule below is what catches a clock
        // that stopped advancing per step, which the sequences cannot see.
        assert!(
            stamps.first().is_some_and(|s| *s > 0),
            "{context}: {topic} frames carry a real loan-time stamp, not a default"
        );
        if let Some(reason) = gating_stamp_violation(&stamps, gating) {
            panic!("{context}: {topic} under {gating:?} {reason}. Got {stamps:?}");
        }
        assert!(
            stamps.len() < 2 || stamps[stamps.len() - 1] > stamps[0],
            "{context}: {topic} wire timestamps advance with the gating clock over the \
             capture. Got {stamps:?}"
        );
    }
    graph_frames
}

/// A stamp series built from its DELTAS, so an oracle below states the shape it
/// means (`50 ms, 101 ms, 0, 49 ms`) rather than a column of absolute numbers a
/// reader has to subtract.
fn stamps_from_deltas(first: u64, deltas: &[u64]) -> Vec<u64> {
    let mut stamps = vec![first];
    let mut at = first;
    for d in deltas {
        at += d;
        stamps.push(at);
    }
    stamps
}

/// The CATCH-UP BURST shape [`gating_stamp_violation`]'s rule 2 bounds: ONE
/// step advance of `advance` ns, then `frames` frames carrying the target that
/// advance produced.
///
/// Built at whatever depth a caller wants to probe, so an arm can drive the
/// rule at exactly the burst an advance owes and at one frame past it instead
/// of hand writing a delta list per phase.
fn burst_stamps(first: u64, advance: u64, frames: usize) -> Vec<u64> {
    let mut deltas = vec![advance];
    deltas.resize(frames.max(1), 0);
    stamps_from_deltas(first, &deltas)
}

/// **THE BURST, ADMITTED.** The measured free-run capture's own shape, the one
/// the rule exists to let through: two catch-up bursts, each a 0 ns delta right
/// after a step the clock charged 101 ms / 110 ms and followed by a short one.
#[test]
#[serial]
fn the_stamp_rule_admits_the_measured_free_run_catch_up_burst() {
    let stamps = stamps_from_deltas(
        1_000 * NS_PER_MS,
        &[
            FIXTURE_PERIOD_NS,
            FIXTURE_PERIOD_NS,
            101 * NS_PER_MS,
            0,
            49 * NS_PER_MS,
            FIXTURE_PERIOD_NS,
            110 * NS_PER_MS,
            0,
            40 * NS_PER_MS,
            FIXTURE_PERIOD_NS,
        ],
    );
    assert_eq!(
        gating_stamp_violation(&stamps, Gating::FreeRun),
        None,
        "the shape MEASURED on a real free-run capture must pass: {stamps:?}"
    );
}

/// **THE STALL, REFUSED**, and the arm that states what the relaxed rule cost.
///
/// A gating clock quantised to a coarse 1 s tick with the fixture's 50 ms
/// period: it never decreases and its last stamp exceeds its first, so the
/// "never decreasing plus last > first" rule this replaced accepted it in full.
/// That is asserted here rather than described, so the oracle is a comparison of
/// the two rules and not a claim about one.
#[test]
#[serial]
fn the_stamp_rule_refuses_a_stalled_stretch_the_relaxed_rule_admitted() {
    let mut deltas: Vec<u64> = Vec::new();
    for _ in 0..3 {
        deltas.push(1_000 * NS_PER_MS);
        deltas.extend_from_slice(&[0; 19]);
    }
    let stamps = stamps_from_deltas(1_000 * NS_PER_MS, &deltas);

    // The rule this replaced, spelled out: it passes.
    assert!(
        stamps.windows(2).all(|p| p[1] >= p[0])
            && stamps[stamps.len() - 1] > stamps[0]
            && stamps[0] > 0,
        "the relaxed rule must ACCEPT this series, or this arm proves nothing: {stamps:?}"
    );

    let reason = gating_stamp_violation(&stamps, Gating::FreeRun)
        .unwrap_or_else(|| panic!("a clock that stamps 20 frames per tick must be REFUSED"));
    assert!(
        reason.contains("CATCH-UP BURST"),
        "…and refused as the burst it is not: {reason}"
    );
}

/// A healthy series (one stamp per step, every step) passes under BOTH modes.
/// The free-run relaxation is an EXCEPTION, not a different rule.
#[test]
#[serial]
fn the_stamp_rule_admits_a_strictly_increasing_series_under_both_modes() {
    let stamps = stamps_from_deltas(7 * NS_PER_MS, &[FIXTURE_PERIOD_NS; 8]);
    for gating in [Gating::Lockstep, Gating::FreeRun] {
        assert_eq!(
            gating_stamp_violation(&stamps, gating),
            None,
            "{gating:?}: {stamps:?}"
        );
    }
}

/// A clock that runs BACKWARDS is refused under both modes, the half neither
/// relaxation may ever reach.
#[test]
#[serial]
fn the_stamp_rule_refuses_a_decreasing_pair_under_both_modes() {
    let stamps = vec![
        100 * NS_PER_MS,
        150 * NS_PER_MS,
        120 * NS_PER_MS,
        200 * NS_PER_MS,
    ];
    for gating in [Gating::Lockstep, Gating::FreeRun] {
        let reason = gating_stamp_violation(&stamps, gating)
            .unwrap_or_else(|| panic!("{gating:?} must refuse a decreasing pair: {stamps:?}"));
        assert!(reason.contains("BACKWARDS"), "{gating:?}: {reason}");
    }
}

/// **THE MODE IS LOAD-BEARING.** The very burst the free-run rule admits is a
/// FAILURE under lockstep, which is what makes passing the mode in worth doing:
/// the opt-out arm keeps a strict rule the default arms cannot be held to.
#[test]
#[serial]
fn the_stamp_rule_refuses_under_lockstep_the_burst_it_admits_under_free_run() {
    let stamps = stamps_from_deltas(
        1_000 * NS_PER_MS,
        &[101 * NS_PER_MS, 0, 49 * NS_PER_MS, FIXTURE_PERIOD_NS],
    );
    assert_eq!(gating_stamp_violation(&stamps, Gating::FreeRun), None);
    let reason = gating_stamp_violation(&stamps, Gating::Lockstep)
        .unwrap_or_else(|| panic!("lockstep must refuse a repeated boundary target: {stamps:?}"));
    assert!(reason.contains("under lockstep"), "{reason}");
}

/// A zero delta after a step the clock charged ONE period or less owes no second
/// fire, so it is a stopped clock however short the run of it is, the half the
/// absolute ceiling alone would miss.
#[test]
#[serial]
fn the_stamp_rule_refuses_a_zero_delta_after_an_ordinary_step() {
    let stamps = stamps_from_deltas(
        1_000 * NS_PER_MS,
        &[FIXTURE_PERIOD_NS, FIXTURE_PERIOD_NS, 0, FIXTURE_PERIOD_NS],
    );
    let reason = gating_stamp_violation(&stamps, Gating::FreeRun)
        .unwrap_or_else(|| panic!("a 50 ms step owes ONE fire: {stamps:?}"));
    assert!(reason.contains("CATCH-UP BURST"), "{reason}");
}

/// A burst LONGER than its own advance owes is refused even though the advance
/// cleared one period: the owed-fire count is the bound, not the mere fact of an
/// overrun.
#[test]
#[serial]
fn the_stamp_rule_refuses_a_burst_longer_than_its_advance_owes() {
    // An advance ONE MILLISECOND past two periods owes at most THREE fires, at
    // the phase where the fire before it left the deadline just past that
    // earlier stamp, so a FOURTH frame at the target is one no phase of that
    // step ever owed. Every padding here comes off [`FIXTURE_PERIOD_NS`], the
    // unit the bound is derived in, so the bracket follows the fixture's
    // period rather than a typed millisecond that stops bracketing it.
    let over_two_periods = 2 * FIXTURE_PERIOD_NS + NS_PER_MS;
    let short_tail = FIXTURE_PERIOD_NS - NS_PER_MS;
    let stamps = stamps_from_deltas(1_000 * NS_PER_MS, &[over_two_periods, 0, 0, 0, short_tail]);
    let reason = gating_stamp_violation(&stamps, Gating::FreeRun).unwrap_or_else(|| {
        panic!("an advance of {over_two_periods} ns owes THREE fires, not four: {stamps:?}")
    });
    assert!(reason.contains("CATCH-UP BURST"), "{reason}");
}

/// **THE PHASE BOUNDARY, PINNED BY HAND**, beside the exhaustive arm below.
///
/// A ticker fired at a step one millisecond past its period leaves its deadline
/// one period further on; a step two periods along then owes it BOTH that
/// deadline and the next, and carries two frames at one target behind an
/// advance one millisecond SHORT of two periods. The plain quotient admits one
/// of those two and REDS a capture the scheduler produced, which is the phase
/// dependence this bound was carrying. The admission stays BOUNDED at the next
/// frame, and one millisecond PAST two periods it is three. Every padding is
/// derived from [`FIXTURE_PERIOD_NS`] so the arms keep bracketing the same
/// boundary if the fixture's period moves.
#[test]
#[serial]
fn the_stamp_rule_admits_the_burst_an_offset_phase_owes_and_still_bounds_it() {
    let under_two_periods = 2 * FIXTURE_PERIOD_NS - NS_PER_MS;
    let over_two_periods = 2 * FIXTURE_PERIOD_NS + NS_PER_MS;
    let long_tail = FIXTURE_PERIOD_NS + NS_PER_MS;
    let short_tail = FIXTURE_PERIOD_NS - NS_PER_MS;
    let two = stamps_from_deltas(1_000 * NS_PER_MS, &[under_two_periods, 0, long_tail]);
    assert_eq!(
        gating_stamp_violation(&two, Gating::FreeRun),
        None,
        "an advance of {under_two_periods} ns owes TWO fires at the phase a {long_tail} ns \
         stamp leaves: {two:?}"
    );
    let three = stamps_from_deltas(1_000 * NS_PER_MS, &[under_two_periods, 0, 0, long_tail]);
    let reason = gating_stamp_violation(&three, Gating::FreeRun).unwrap_or_else(|| {
        panic!("an advance of {under_two_periods} ns owes TWO fires, not three: {three:?}")
    });
    assert!(reason.contains("CATCH-UP BURST"), "{reason}");
    let three_at_over_two =
        stamps_from_deltas(1_000 * NS_PER_MS, &[over_two_periods, 0, 0, short_tail]);
    assert_eq!(
        gating_stamp_violation(&three_at_over_two, Gating::FreeRun),
        None,
        "an advance of {over_two_periods} ns owes THREE fires at the tightest phase: \
         {three_at_over_two:?}"
    );
}

/// **THE DERIVED BOUND, MEASURED AGAINST THE SCHEDULER** rather than read off
/// one hand-chosen phase.
///
/// [`gating_stamp_violation`]'s rule 2 derives its ceiling from the step's own
/// advance, and what an advance owes depends on the PHASE of the node's
/// deadline inside it. So the ceiling is checked here against
/// `period_advance`, the ONE advance the live scheduler and the replay
/// re-derivation both call: a fire leaves the deadline somewhere in
/// `(now, now + period]`, and the fire count at the next step falls as that
/// offset grows, so the offsets below bracket the count (the tightest and
/// loosest deadlines, and the pair either side of the advance's remainder,
/// which is where a quotient and a ceiling part company).
///
/// BOTH directions, because a bound that is merely never exceeded is satisfied
/// by a ceiling of infinity: no phase may fire MORE than the derived ceiling,
/// and some phase must fire EXACTLY it.
#[test]
#[serial]
fn the_derived_bound_covers_every_phase_the_scheduler_can_fire_from() {
    use cerulion_core::scheduler::catchup_clamp::period_advance;

    let period = FIXTURE_PERIOD_NS;
    let prev = 1_000 * NS_PER_MS;
    // The domain that matters is every advance a burst can CARRY, which the
    // absolute ceiling caps at [`MAX_CATCH_UP_BURST_FRAMES`] periods, plus two
    // periods of margin that show the cap still holding past its own reach.
    // Derived from the two constants rather than typed, so it follows them.
    let deepest_advance_ms = (MAX_CATCH_UP_BURST_FRAMES as u64 + 2) * FIXTURE_PERIOD_NS / NS_PER_MS;
    for advance_ms in 1..=deepest_advance_ms {
        let d = advance_ms * NS_PER_MS;
        // The rule's DERIVED half, before the absolute ceiling caps it.
        let derived = d.div_ceil(period);
        let remainder = d % period;
        let mut deepest = 0_u64;
        for offset in [1, remainder, remainder + 1, period - 1, period] {
            if offset == 0 || offset > period {
                continue;
            }
            let fired =
                u64::from(period_advance(prev + offset, prev + d, period, u32::MAX).fire_count);
            assert!(
                fired <= derived,
                "an advance of {d} ns whose deadline sits {offset} ns into it fires {fired} \
                 times, past the {derived} the stamp rule derives: the rule would REFUSE a \
                 burst the scheduler itself produced"
            );
            deepest = deepest.max(fired);
        }
        assert_eq!(
            deepest, derived,
            "the derived bound must be TIGHT: no phase of a {d} ns advance fires {derived} \
             times, so the rule admits a run no step can owe"
        );
        // …and the RULE itself, driven at the burst this advance owes and at
        // one frame past it, rather than a second copy of its ceiling
        // expression measured against the scheduler. Without this the arm is
        // an oracle for the FORMULA, and a ceiling loosened inside
        // `gating_stamp_violation` reads green on every advance here.
        let cap = derived.min(MAX_CATCH_UP_BURST_FRAMES as u64) as usize;
        let at_limit = burst_stamps(prev, d, cap);
        assert_eq!(
            gating_stamp_violation(&at_limit, Gating::FreeRun),
            None,
            "an advance of {d} ns owes {cap} frame(s) at one target, so the rule REFUSES a \
             burst the scheduler itself produces: {at_limit:?}"
        );
        let past_limit = burst_stamps(prev, d, cap + 1);
        assert!(
            gating_stamp_violation(&past_limit, Gating::FreeRun).is_some(),
            "an advance of {d} ns owes {cap} frame(s) at one target, so a run of {} carries a \
             frame no phase of that step ever owed: {past_limit:?}",
            cap + 1
        );
    }
}

/// **The co-tenancy hole, CLOSED, and this check
/// is its INVERSE.**
///
/// The always-on window recorder records what is LIVE on the DEFAULT iceoryx2
/// namespace (see [`DISCOVERY_OFF`] for why it cannot be told otherwise), and
/// every `graph run` on the machine publishes there. So a co-tenant graph — or
/// an ORPHANED `graph run-worker` from a crashed one, or a leaked service
/// directory `cerulion clean` does not sweep — puts a foreign topic in this
/// run's capture.
///
/// Without coverage this would be a PRECONDITION demanding a clean desk, because
/// `replay_engine::classify_topics` would then REFUSE the whole bag: an unmodelled
/// recorded topic is tolerated only when `record_coverage.json` marks it
/// `source: discovered`, and a capture with no coverage manifest at
/// all has nothing to mark it. MEASURED against a stale service left by a
/// long-dead sibling test:
///
/// ```text
/// bag/graph mismatch on topic `/fbnorings…/ticker/cmd`: … the bag and its
/// embedded graph disagree (corrupt or hand-edited recording)
/// ```
///
/// That is a resimmability hole (an un-resimmable capture) reported as a
/// corruption that has not happened. A capture therefore carries the manifest, and
/// replay's escape for discovered topics applies UNCHANGED.
///
/// So the check does not demand a clean desk. It demands the
/// capture EXPLAIN ITSELF, which is strictly stronger — it holds on a dirty desk
/// AND on a clean one, and it fails if the manifest ever stops being written.
/// The `source` assertion is the load-bearing one: `classify_topics` skips an
/// unmodelled topic ONLY on `discovered`, so a manifest marking these
/// `declared` is refused exactly as no manifest at all is.
///
/// Returns the topics from OUTSIDE this run's graph, so the caller can assert on
/// the resim's own `unmodelled` warn.
fn assert_the_capture_accounts_for_every_topic_it_holds(bag: &Path, prefix: &str) -> Vec<String> {
    let reader = cerulion_bag::BagReader::open(bag).expect("open the capture");
    let topics: Vec<String> = reader
        .channels()
        .expect("channels")
        .iter()
        .map(|c| c.topic.clone())
        .filter(|t| !t.starts_with(cerulion_bag::RESERVED_PREFIX))
        .collect();

    let attachment = reader
        .attachment(RECORD_COVERAGE_ATTACHMENT)
        .expect("attachment lookup")
        .unwrap_or_else(|| {
            panic!(
                "this capture carries NO `{RECORD_COVERAGE_ATTACHMENT}`. Without it \
                 `bag play --resim` refuses the whole bag as `corrupt or hand-edited` the moment \
                 it holds any topic this run's graph does not model — which the window recorder \
                 has no way to avoid, since it records what is LIVE on the shared namespace."
            )
        });
    let coverage: RecordCoverage = serde_json::from_slice(&attachment.data).unwrap_or_else(|e| {
        panic!(
            "a capture's coverage manifest must parse as the SAME `RecordCoverage` a recording's \
             does: {e}\n{}",
            String::from_utf8_lossy(&attachment.data)
        )
    });

    assert!(
        coverage.window_capture,
        "a capture's manifest must declare itself a WINDOW capture, or its frame counts read as \
         the recorder's lifetime account: {coverage:?}"
    );
    let foreign: Vec<String> = topics
        .iter()
        .filter(|t| !t.starts_with(&format!("/{prefix}/")))
        .cloned()
        .collect();
    for topic in &topics {
        let tap = coverage.tapped.get(topic).unwrap_or_else(|| {
            panic!("the manifest describes every channel in the bag; `{topic}` is missing")
        });
        // The `source` mark DECIDES only for a topic the graph models nowhere:
        // `classify_topics` tests produced-then-consumed FIRST, so this run's own
        // topics are replayed normally whatever the manifest says about how their
        // taps were opened. Asserting `Discovered` on them too would pin the
        // window recorder's SPAWN decision (its `--topics-json` is empty),
        // which is not what this file is about — and the failure message would be
        // wrong for them, since `declared` costs a graph-modelled topic nothing.
        if !foreign.contains(topic) {
            continue;
        }
        assert_eq!(
            tap.source,
            TapSource::Discovered,
            "`{topic}` comes from OUTSIDE this run's graph and must be marked `discovered` — \
             that mark is the whole of the evidence `replay_engine::classify_topics` accepts for \
             skipping a topic the graph does not model, and `declared` is refused exactly as an \
             absent manifest is (the bag would be rejected at exit 2 as `corrupt or \
             hand-edited`). If this is unexpected, an ORPHANED `cerulion graph run-worker` \
             (check `pgrep -f 'graph run-worker'`) or a leaked service directory is publishing \
             on the shared namespace: {coverage:?}"
        );
    }

    foreign
}

/// Run `cerulion bag play <bag> --resim all [extra…]` and return
/// `(exit code, stderr)`.
fn resim(root: &Path, bag: &Path, extra: &[&str], stem: &str) -> (Option<i32>, String) {
    let err_path = root.join(format!("{stem}.stderr"));
    let mut child = ChildGuard::single_process(
        Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["bag", "play"])
            .arg(bag)
            .args(["--resim", "all"])
            .args(extra)
            .current_dir(root)
            .env_remove("CARGO_TARGET_DIR")
            .env("CERULION_NETWORK", "off")
            .stdout(Stdio::from(
                std::fs::File::create(root.join(format!("{stem}.stdout"))).unwrap(),
            ))
            .stderr(Stdio::from(std::fs::File::create(&err_path).unwrap()))
            .spawn()
            .expect("spawn cerulion bag play --resim"),
    );
    let status = child
        .wait_bounded(RESIM_COMPLETES)
        .unwrap_or_else(|| panic!("`cerulion bag play --resim` never returned"));
    (status.code(), read_file(&err_path))
}

/// What ONE line of a resim's stderr says about the re-execution, if anything.
#[derive(Debug, PartialEq, Eq)]
enum ResimSummary {
    /// The re-executed step count.
    Steps(u64),
    /// A verdict saying the re-execution did not pass, verbatim.
    Failed(String),
}

/// Is this line a top-level FAIL verdict header, `<HEADER>: <bag>`?
///
/// The class headers come from [`cerulion_cli_engine::replay_engine::DivergenceClass`]
/// itself rather than from transcribed literals, so a rename of the vocabulary
/// moves this parser with it instead of silently making it read nothing.
/// `NODE FAILURE` (the verdict's panic-class block) and `resim FAILED` (the
/// NEUTRAL renderer's crash line) are not classes and are named here.
///
/// The head must be the WHOLE of what precedes the first `": "`, which is what
/// keeps a `NOTE:` line carrying a class header out: its head is `NOTE`. The read
/// log's own notes are that shape, `NOTE: read-log enforcement: ...` and
/// `NOTE: read-log quarantine ...`, rendered on the pass path; a RETAINED
/// read-log divergence is a verdict with its own `EDGE-READ DIVERGENCE` header,
/// which this parser reads as one.
fn fail_verdict(line: &str) -> Option<&str> {
    let (head, _) = line.split_once(": ")?;
    let is_class = cerulion_cli_engine::replay_engine::DivergenceClass::ALL
        .iter()
        .any(|c| c.header() == head);
    (is_class || head == "NODE FAILURE" || head == "resim FAILED").then_some(line)
}

/// Classify one line of a resim's stderr. PURE, so the wordings below can be
/// pinned by hand oracles rather than by a run.
fn classify_resim_line(line: &str) -> Option<ResimSummary> {
    let line = line.trim();
    // The FAIL verdicts FIRST. A failing `--verify` run prints no line this
    // parser can read a count off, and the two failures need different next
    // steps from whoever reads the log.
    if let Some(verdict) = fail_verdict(line) {
        return Some(ResimSummary::Failed(verdict.to_string()));
    }
    // A bare `--resim` run: `re-executed N step(s), M produced topic(s)`.
    if let Some(rest) = line.strip_prefix("re-executed ") {
        return rest
            .split_once(" step(s)")?
            .0
            .parse::<u64>()
            .ok()
            .map(ResimSummary::Steps);
    }
    // A `--verify` run's PASS verdict, whose count REPLACES the bare summary:
    // `replay PASS: <bag> (N tick(s) replayed, ...)`.
    //
    // Anchored on the ` tick(s) replayed` marker and walked BACKWARDS over the
    // digits in front of it, never on the opening ` (`: the verdict may carry a
    // DECLINED suffix that opens a SECOND parenthesis
    // (`; 1 DECLINED (1 of them matched under the fallback, not credited)`), so
    // a right-split on ` (` lands inside that one and reads no count at all.
    let rest = line.strip_prefix("replay PASS: ")?;
    let head = rest.split_once(" tick(s) replayed")?.0;
    let digits = head.len() - head.trim_end_matches(|c: char| c.is_ascii_digit()).len();
    head[head.len() - digits..]
        .parse::<u64>()
        .ok()
        .map(ResimSummary::Steps)
}

/// The re-executed step count a resim's whole stderr reports, or the sentence
/// [`executed_steps`] panics with. PURE, so the failure wording is an oracle's
/// to check rather than a panic's.
fn resim_step_count(stderr: &str) -> Result<u64, String> {
    match stderr.lines().find_map(classify_resim_line) {
        Some(ResimSummary::Steps(n)) => Ok(n),
        Some(ResimSummary::Failed(verdict)) => Err(format!(
            "the resim was JUDGED and did not pass, so it reported no step count: {verdict}"
        )),
        None => Err("the resim summary must report its step count".to_string()),
    }
}

/// The re-executed step count the resim summary reports, in either wording:
/// a bare `--resim` run's `re-executed N step(s)`, or a `--verify` run's
/// verdict line `replay PASS: <bag> (N tick(s) replayed, ...)`, which REPLACES
/// the bare summary.
///
/// Every end-to-end arm in this file drives a BARE `--resim` — the module doc
/// says why `--verify` is deliberately not driven here — so the verdict
/// wordings are pinned by the hand oracles below and by nothing else in this
/// file. Their first end-to-end caller is the verify arm the next change in
/// this series adds.
fn executed_steps(stderr: &str) -> u64 {
    match resim_step_count(stderr) {
        Ok(n) => n,
        Err(why) => panic!("{why}\n{stderr}"),
    }
}

// The oracles below are PURE — no process, no transport — and they are still
// `#[serial]`, for the reason `cerulion_core`'s `serial_discipline_test` states:
// this file reaches the process-global iceoryx2 manager
// (`TransportManager::get_or_init` in `await_the_worker_has_stepped`) and the
// `cerulion_cli` package is NOT run with `-- --test-threads=1` in CI, so the
// rule is per FILE, not per test. A pure arm left unmarked would run beside a
// live one on a CI lane and cost the live one its serialisation.

/// The bare `--resim` wording, which the live arms also drive.
#[test]
#[serial]
fn a_bare_resim_summary_line_reports_its_step_count() {
    assert_eq!(
        classify_resim_line("  re-executed 47 step(s), 2 produced topic(s)"),
        Some(ResimSummary::Steps(47)),
        "the neutral renderer indents its summary, so the line is trimmed first"
    );
    assert_eq!(
        resim_step_count(
            "resim (no verdict): /cap.mcap\n  re-executed 47 step(s), 2 produced topic(s)\n  \
             no verdict was made\n"
        ),
        Ok(47)
    );
}

/// The `--verify` PASS wording, which no arm in this file drives.
#[test]
#[serial]
fn a_verify_pass_verdict_reports_its_tick_count() {
    let line = "replay PASS: /cap.mcap (47 tick(s) replayed, 2/2 topic(s) matched \
                byte-for-byte and were credited)";
    assert_eq!(
        classify_resim_line(line),
        Some(ResimSummary::Steps(47)),
        "the verdict REPLACES the bare summary, so its tick count is the step count"
    );
    assert_eq!(
        resim_step_count(&format!("coordination: lockstep\n{line}\n")),
        Ok(47)
    );
}

/// The same verdict carrying the DECLINED suffix — a SECOND parenthesis inside
/// the first, which is the shape a right-split on ` (` reads nothing from.
#[test]
#[serial]
fn a_verify_pass_verdict_with_a_declined_suffix_still_reports_its_tick_count() {
    assert_eq!(
        classify_resim_line(
            "replay PASS: /cap.mcap (47 tick(s) replayed, 1/2 topic(s) matched byte-for-byte \
             and were credited; 1 DECLINED (1 of them matched under the fallback, not \
             credited))"
        ),
        Some(ResimSummary::Steps(47))
    );
}

/// A verdict that did NOT pass is named, rather than reported as a missing
/// summary: the panic an operator reads must say the replay was judged and
/// lost, not send them looking at this parser.
#[test]
#[serial]
fn a_failing_verify_verdict_is_named_rather_than_read_as_a_missing_summary() {
    let stderr = "coordination: lockstep\n\
                  FRAME-CONTENT DIVERGENCE: /cap.mcap\n  \
                  47 tick(s) replayed; 1/2 topic(s) matched and were credited; 1 violation(s):\n  \
                  - /xr/relay/out [frame content]: first difference at byte 20\n";
    let why = resim_step_count(stderr).expect_err("a failing verdict reports no step count");
    assert!(
        why.contains("did not pass") && why.contains("FRAME-CONTENT DIVERGENCE: /cap.mcap"),
        "the verdict must be NAMED: {why}"
    );
    // The panic-class block and the neutral renderer's crash line are verdicts
    // too, and a `NOTE:` line that carries a class header is NOT. The line below is
    // SYNTHETIC: the rule is about the HEAD, and no renderer emits that wording
    // any more, because a retained read-log divergence now takes the verdict.
    assert_eq!(
        classify_resim_line("NODE FAILURE: /cap.mcap"),
        Some(ResimSummary::Failed("NODE FAILURE: /cap.mcap".to_string()))
    );
    assert_eq!(
        classify_resim_line("resim FAILED: /cap.mcap"),
        Some(ResimSummary::Failed("resim FAILED: /cap.mcap".to_string()))
    );
    assert_eq!(
        classify_resim_line(
            "NOTE: EDGE-READ DIVERGENCE (redundant per-edge verifier; the verdict and exit \
             code are UNAFFECTED): 2 edge(s) diverged across 3 step(s):"
        ),
        None,
        "a `NOTE:`-headed line must never read as a verdict, whatever it carries"
    );
}

/// A line the parser cannot read a count off yields NOTHING, rather than a
/// number it invented.
#[test]
#[serial]
fn a_malformed_summary_line_is_not_read_as_a_count() {
    for line in [
        "re-executed many step(s), 2 produced topic(s)",
        "re-executed 47 steps",
        "replay PASS: /cap.mcap (no tick count at all)",
        "replay PASS: /cap.mcap (many tick(s) replayed, 2/2 topic(s) matched)",
        "read log: verified clean (4 edge(s) compared)",
        "",
    ] {
        assert_eq!(classify_resim_line(line), None, "line: {line:?}");
    }
    assert_eq!(
        resim_step_count("resim (no verdict): /cap.mcap\nread log: inert\n"),
        Err("the resim summary must report its step count".to_string())
    );
}

/// Attach a full recorder to the live run for `secs` and return the bag path.
///
/// `--duration` rather than a signal: the verb stops itself, so the arm needs no
/// second signal path and the recorder's own finalize is the one under test.
fn record_the_run(root: &Path, home: &Path, out: &Path, secs: u64) -> String {
    let err_path = root.join("attach.stderr");
    let mut child = ChildGuard::single_process(
        Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["bag", "record", "--run"])
            .arg("-o")
            .arg(out)
            .args(["--duration", &secs.to_string()])
            .current_dir(root)
            .env_remove("CARGO_TARGET_DIR")
            .env("CERULION_NETWORK", "off")
            .env("CERULION_HOME", home)
            .env(DISCOVERY_OFF.0, DISCOVERY_OFF.1)
            .env("RUST_LOG", "cerulion=info,cerulion_cli_engine=info")
            .stdout(Stdio::from(
                std::fs::File::create(root.join("attach.stdout")).unwrap(),
            ))
            .stderr(Stdio::from(std::fs::File::create(&err_path).unwrap()))
            .spawn()
            .expect("spawn cerulion bag record --run"),
    );
    let status = child
        .wait_bounded(ATTACH_COMPLETES)
        .unwrap_or_else(|| panic!("`cerulion bag record --run` never returned"));
    let stderr = read_file(&err_path);
    assert_eq!(
        status.code(),
        Some(0),
        "`bag record --run` must attach to the live run and finalize: {status:?}\nstderr:\n\
         {stderr}\nstdout:\n{}",
        read_file(&root.join("attach.stdout"))
    );
    stderr
}

/// Block until the run's worker has provably EXECUTED steps, by observing the
/// frames its ticker published.
///
/// # Why arm 3 cannot attach without this
///
/// `bag record --run` opens the run's trace ring at its LIVE cursor
/// (`open_at_live`), so the bag's trace begins at whatever step the worker
/// writes NEXT. If the worker has pushed nothing yet, that cursor is ZERO and
/// the recording genuinely begins at STEP 0 — where `plan_restore` answers
/// `FromStart`, because the constructor's state IS the state at step 0. Such a
/// bag is replay-grade with no anchors at all, and `bag play --resim` re-executes
/// it and exits 0, correctly.
///
/// That is not the shape arm 3 is about, and MEASURED on an idle desk the margin
/// was THREE STEPS: the run reaching [`WINDOW_HELD`] says nothing about the
/// worker, which the supervisor spawns around the same moment. Under CI load the
/// margin went to zero and the arm read its own `Some(0)` as a product failure.
///
/// So this is the rendezvous that makes the attach a MID-RUN attach by
/// CONSTRUCTION. It is a CONDITION on the run's own data plane rather than a
/// wall: load delays the frames and the wait with them, so the ordering it
/// establishes — worker steps, THEN recorder opens the ring — holds at any speed.
///
/// The subscriber is dropped before returning, so the slot it borrowed is free
/// again before the recorder attaches its own tap.
fn await_the_worker_has_stepped(topic: &str) {
    await_the_worker_has_published(topic, WORKER_STEPPED_FRAMES);
}

/// The same wait, for a caller that needs the worker FURTHER along than arm 3's
/// rendezvous does; see [`FREE_RUN_MID_RUN_FRAMES`].
fn await_the_worker_has_published(topic: &str, wanted: usize) {
    let mgr = TransportManager::get_or_init().expect("the step probe's transport");
    let start = Instant::now();
    let mut subscriber = None;
    let mut frames = 0usize;
    // The topic does not exist until the worker builds its graph, and
    // `create_subscriber_open_only` never creates one — so an early failure here
    // is "not yet", and only its LAST reason is worth reporting at the deadline.
    let mut last_open_error = String::from("(never attempted)");
    loop {
        if subscriber.is_none() {
            match mgr.create_subscriber_open_only(topic) {
                Ok(sub) => subscriber = Some(sub),
                Err(err) => last_open_error = format!("{err}"),
            }
        }
        if let Some(sub) = &subscriber {
            // Drain what is queued: the ticker publishes once per fire, so each
            // frame is one executed step.
            while sub.try_receive_one(|_| {}).unwrap_or(false) {
                frames += 1;
                if frames >= wanted {
                    return;
                }
            }
        }
        assert!(
            start.elapsed() < WORKER_STEPPED_DEADLINE,
            "the run never published {wanted} frame(s) on `{topic}` after {:?} \
             (saw {frames}; last open error: {last_open_error}). Every assertion below is about a \
             MID-RUN attach, so this is a FAILURE of the run or of this harness rather than the \
             property under test",
            start.elapsed()
        );
        std::thread::sleep(WORKER_STEPPED_POLL);
    }
}

/// The step of the bag's FIRST rank-0 `STEP_BOUNDARY` record — the number
/// `bag play --resim` derives its resume point from.
///
/// This MIRRORS `replay_engine`'s `first_recorded_boundary` (a rank-0 walk of the
/// same records) rather than deriving anything of its own: the whole point is to
/// read the value the engine will read. Zero means the recording begins at step
/// 0 and needs no anchor; anything above it is a mid-run recording, which needs
/// a complete anchor at `step - 1`.
///
/// The departure ring cannot be mistaken for rank 0 — its records carry the
/// `u32::MAX` sentinel, which `rank()` masks to `0x7FFF_FFFF`.
fn first_rank0_boundary_step(bag: &Path) -> Option<u64> {
    first_rank0_boundary(bag).map(|r| r.step)
}

/// The bag's FIRST rank-0 `STEP_BOUNDARY` record itself (see
/// [`first_rank0_boundary_step`]): its `global_level` carries the boundary's
/// flags.
fn first_rank0_boundary(bag: &Path) -> Option<TraceRingRecord> {
    let reader = cerulion_bag::BagReader::open(bag).expect("open the bag");
    let (msgs, _) = reader.recover_messages().expect("recover the bag");
    msgs.into_iter()
        .filter(|m| m.topic == cerulion_bag::SCHEDULER_TRACE_TOPIC)
        .map(|m| TraceRingRecord::from_bytes(m.data[..40].try_into().expect("a 40-byte record")))
        .find(|r| r.record_type == RECORD_TYPE_STEP_BOUNDARY && r.rank() == 0)
}

/// The bag's own `__cerulion/run.json` — what the attaching recorder recorded
/// about the run it attached to.
fn attach_run_manifest(bag: &Path) -> serde_json::Value {
    let reader = cerulion_bag::BagReader::open(bag).expect("open the attach bag");
    let att = reader
        .attachment("__cerulion/run.json")
        .expect("read attachments")
        .expect("a `--run` attach bag carries the run manifest it attached to");
    serde_json::from_slice(&att.data).expect("the attach run manifest is valid JSON")
}

/// **ARM 1 — THE CLOSED LOOP ON THE DEFAULT RUN SHAPE.**
///
/// The property the resimmability rule turns on, on the shape a robot runs: a plain
/// `cerulion graph run` with no flags, a real `cerulion flashback`, and a real
/// `cerulion bag play --resim` on what it wrote.
///
/// The assertion ORDER is load-bearing, and it matches the order the
/// `--record` sibling uses. The hand oracle comes FIRST (a bag whose
/// frames are not what these nodes produce makes every later assertion a claim
/// about the wrong data), then the capture's own `resimmable` verdict (so an
/// exit-0 below is the two answers AGREEING rather than both being absent), then
/// the resim itself.
#[test]
#[serial]
fn a_capture_taken_off_a_plain_run_is_a_bag_bag_play_resim_accepts() {
    // The window recorder's startup race (see `frames_begin_late`) is retried
    // with a fresh run, counted and printed; any other refusal fails the arm.
    let mut frames_not_held = 0usize;
    let mut accepted = None;
    for attempt in 1..=CLEAN_CAPTURE_ATTEMPTS {
        let tmp = tempfile::tempdir().expect("tempdir");
        let root = tmp.path();
        let prefix = unique_prefix("plainfb");
        build_workspace(root, &prefix);
        let home = root.join("home");
        let flashbacks = root.join("flashbacks");
        std::fs::create_dir_all(&home).unwrap();
        std::fs::create_dir_all(&flashbacks).unwrap();

        // ------------------------------------------------------------------ leg 1
        // A PLAIN run. No `--record`, no `--single-process`, no `--no-rings`. The
        // execution mode is STATED, not inherited: this arm's subject is the
        // recorder plane, so it runs the DEFAULT and says which one that is.
        let (mut run, stderr_path) = spawn_run(root, &home, &flashbacks, &[], DEFAULT_MODE_ENV);
        wait_for_log_line(&mut run.0, &stderr_path, WINDOW_HELD);

        // Let the window fill: the ticker is `period_ms = 50`, so a second of run
        // time is ~20 frames per topic. A capture over an empty window is a
        // perfectly good capture and carries no frames to compare.
        std::thread::sleep(Duration::from_secs(2));

        // ------------------------------------------------------------------ leg 2
        // CAPTURE, through the operator's own verb. It waits out the post window and
        // prints the FINISHED verdict, so its exit is the capture's.
        let mut flash = ChildGuard::single_process(
            Command::new(env!("CARGO_BIN_EXE_cerulion"))
                .args(["flashback", "--note", "plain-run probe"])
                .current_dir(root)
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
        let flash_stdout = read_file(&root.join("flash.stdout"));
        assert!(
            flash_status.success(),
            "a PLAIN `graph run` holds a rolling window, so `cerulion flashback` must capture: \
             {flash_status:?}\nstdout:\n{flash_stdout}\nstderr:\n{}\nrun log:\n{}",
            read_file(&root.join("flash.stderr")),
            read_file(&stderr_path)
        );

        let captures = mcaps(&flashbacks);
        assert_eq!(
            captures.len(),
            1,
            "exactly one capture in this run's own directory, got {captures:?}\n{flash_stdout}"
        );
        let capture = captures[0].clone();

        // The run has served its purpose; stop it before the resim so the replay's
        // transport does not share a desk with the run's.
        stop_run(&mut run, &stderr_path);

        // ------------------------------------------------- the oracle, then the CLAIM
        let foreign = assert_the_capture_accounts_for_every_topic_it_holds(&capture, &prefix);
        let frames = assert_frames_match_the_fixture_oracle(
            &capture,
            &prefix,
            "the capture",
            stamp_rule_for(DEFAULT_MODE_GATING),
        );
        assert!(
            frames > 0,
            "a capture over a live window carries frames from both graph topics"
        );

        let reader = cerulion_bag::BagReader::open(&capture).expect("open the capture");
        let manifest: serde_json::Value = serde_json::from_slice(
            &reader
                .attachment("__cerulion/flashback.json")
                .expect("read the capture manifest")
                .expect("a capture carries its own manifest")
                .data,
        )
        .expect("the capture manifest is valid JSON");
        if let Some(reason) = frames_begin_late(&manifest, &prefix) {
            frames_not_held += 1;
            eprintln!(
                "attempt {attempt}: the capture judge refused the capture with the \
                 frames-begin-late reason, the window recorder's startup race: {reason}"
            );
            continue;
        }
        accepted = Some((tmp, capture, foreign, reader, manifest));
        break;
    }
    eprintln!(
        "plain-run capture: {frames_not_held} capture(s) discarded as frames-not-held before an \
         accepted one"
    );
    let Some((tmp, capture, foreign, reader, manifest)) = accepted else {
        panic!(
            "every one of {CLEAN_CAPTURE_ATTEMPTS} captures was refused with the frames-begin-late \
             reason, so the window recorder never caught the ticker's first resumed frames"
        );
    };
    let root = tmp.path();
    assert_eq!(
        manifest["anchor"]["resimmable"],
        serde_json::json!(true),
        "THE PLAIN-RUN PROPERTY: a capture off a PLAIN run must CLAIM resimmable. Before the \
         always-on rings this read false with `ResimGap::NoTrace`, because the supervisor \
         stamped ring tags only under `--record`: {manifest}"
    );
    let covered = manifest["anchor"]["resim_covered_through_ns"]
        .as_u64()
        .unwrap_or_else(|| {
            panic!(
                "a resimmable capture must STATE the instant its claim reaches — a `null` here \
                 means the recorder measured no boundary in the trace it carries, which the \
                 verdict above contradicts: {manifest}"
            )
        });
    assert!(
        covered > 0,
        "the range is a real gating-clock instant from this run's own trace: {manifest}"
    );

    // ------------------------------------------------------------------ leg 3
    // RESIM. NEUTRAL first: exit 0 means the re-execution could be PERFORMED,
    // which is the gate the always-on rings moved.
    let (code, resim_err) = resim(root, &capture, &[], "resim");
    assert_eq!(
        code,
        Some(0),
        "THE CLOSED LOOP on the default run shape: a capture this recorder stamped \
         `resimmable: true` must be a bag `bag play --resim` accepts. Exit 2 naming a missing \
         `__cerulion/trace_manifest_rank<N>.json` is a run that minted no rings — the plain-run \
         defect itself; exit 2 naming a `bag/graph mismatch` on one of {foreign:?} is the \
         co-tenancy hole, which this desk happened to reproduce.\nstderr:\n{resim_err}"
    );
    let executed = executed_steps(&resim_err);
    assert!(
        executed > 0,
        "the resim must actually re-execute the capture's suffix, got {executed} step(s):\n\
         {resim_err}"
    );

    // The OVER-BROAD-ESCAPE control. On a desk where nothing else is
    // publishing, a capture holds only this run's topics — every one of which
    // the graph MODELS — so the escape must not fire at all.
    //
    // Precisely what it covers, since arm 5's own third assertion (the line does
    // NOT name this run's topics) already rules out a classifier that reports them:
    // this catches an escape that fires when there is nothing foreign to escape
    // — a classifier that skipped topics on some other evidence, or one whose
    // `discovered` set was not read from the manifest at all.
    //
    // Secondary cost: it re-introduces a dependency on a clean desk. A
    // co-tenant left running by something else on this machine fails HERE rather
    // than at a labelled precondition — check `pgrep -f 'graph run-worker'` and
    // the iceoryx2 service directory before suspecting the classifier.
    let warns = unmodelled_lines(&resim_err);
    assert!(
        warns.is_empty(),
        "a capture of a clean desk models every topic it holds, so the replay skips NOTHING. \
         A line here names a topic that got into this capture from outside the run — an \
         ORPHANED `cerulion graph run-worker` (check `pgrep -f 'graph run-worker'`) or a leaked \
         service directory will each produce it: {warns:?}"
    );

    // …and the rank-0 trace manifest the gate above refuses a bag without.
    // Asserted AFTER the resim, deliberately: it is a REFINEMENT of the exit-0
    // claim, not a substitute — read earlier it PREEMPTS the headline, so a
    // ring-less run would fail on an attachment count rather than on the verb
    // REFUSING the bag, which is the failure this arm exists to reproduce.
    assert!(
        reader
            .attachment("__cerulion/trace_manifest_rank0.json")
            .expect("read the rank-0 trace manifest")
            .is_some(),
        "the resim accepted this bag, so a missing rank-0 trace manifest would mean the gate \
         stopped reading one — `load_trace_manifests` refuses a bag with zero manifests"
    );

    // ---------------------------------------------------- what `--verify` is NOT
    //
    // The byte-identity half of this arm is the HAND ORACLE above, not a
    // `--verify` leg, and that is a MEASURED conclusion rather than the
    // `--record` sibling's convention inherited unexamined.
    //
    // `--verify` is the byte-exact diff of what the re-execution PRODUCED
    // against what the bag HOLDS, and a rolling window is lossy by construction:
    // it is fed by ordinary data-only taps, so a burst past a tap's provisioned
    // queue depth is gone (counted as `frames_lost`). The replay re-executes
    // every step and produces them all, so the two counts differ and every frame
    // after the first hole carries a shifted wire `sequence`. MEASURED on this
    // fixture, driven for real before this leg was dropped:
    //
    // ```text
    // recorded 817 frame(s), replay produced 837 on '…/ticker/cmd'
    // frame 43 differs at byte 20 …          (byte 20 IS the sequence field)
    // ```
    //
    // (A byte-mismatch line names that header field in its wire-header form,
    // `differs in the wire header at sequence`.)
    //
    // — 0 of 2 topics matched, on a capture the same command had just accepted.
    // So a `--verify` leg here would not be a stronger plain-run assertion; it
    // would be an assertion that the window is lossless, which it does not claim
    // to be. Byte-exactness against a LOSSLESS recording is `--record`'s
    // property and has its own e2e (`mp_record_replay_e2e_test`).
    //
    // What is asserted instead, and what it is worth: the recorded frames are
    // byte-exact against a hand oracle written from the fixtures' source (their
    // full 40-byte header AND their payload), and this same bag re-executes.
    // The golden is independently checked; nothing here is a self-compare.
}

/// A live producer on the DEFAULT namespace that this run's graph knows nothing
/// about: a CO-TENANT, the shape the capture's coverage manifest exists for.
///
/// It publishes on its own thread so its frames span the whole capture window,
/// and stops on `Drop` — a leaked publisher on the shared namespace outlives the
/// whole test binary and shows up in the NEXT arm's capture (the hazard
/// [`RunGuard`] guards against for leaked workers).
struct CoTenant {
    stop: Arc<AtomicBool>,
    joiner: Option<std::thread::JoinHandle<()>>,
}

impl CoTenant {
    /// Publish ~50 Hz on `topic` until dropped.
    ///
    /// A hand-built wire frame, not a typed publish: what matters is that the
    /// recorder's discovery finds a LIVE producer and taps it, and a valid
    /// 40-byte header is all a tap needs to record one (a headerless frame is
    /// recorded too, but with a FABRICATED sequence, which would make the
    /// capture's own health report describe this test rather than the feature).
    fn spawn(topic: &str) -> Self {
        let mgr = TransportManager::get_or_init().expect("the co-tenant's transport");
        let mut publisher = mgr
            .create_publisher(topic, MaxSliceLen::const_new(256), 0)
            .expect("the co-tenant's publisher");
        let stop = Arc::new(AtomicBool::new(false));
        let flag = Arc::clone(&stop);
        let joiner = std::thread::spawn(move || {
            let mut seq = 0u32;
            while !flag.load(Ordering::Relaxed) {
                let body = b"co-tenant";
                let total = WireHeader::SIZE + body.len();
                let mut header =
                    WireHeader::new(0x1420_1420_1420_1420, seq, 1_000 + u64::from(seq));
                header.total_size = total as u32;
                let mut frame = vec![0u8; total];
                header.write_to_buf(&mut frame[..WireHeader::SIZE]);
                frame[WireHeader::SIZE..].copy_from_slice(body);
                // A publish failure is not this arm's subject and must not abort
                // a detached thread mid-run; the arm's own PRECONDITION (the
                // topic really is in the capture) is what fails if nothing lands.
                let _ = publisher.publish_raw(&frame);
                seq = seq.wrapping_add(1);
                std::thread::sleep(Duration::from_millis(20));
            }
        });
        Self {
            stop,
            joiner: Some(joiner),
        }
    }
}

impl Drop for CoTenant {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(joiner) = self.joiner.take() {
            let _ = joiner.join();
        }
    }
}

fn await_co_tenant_window(ticker_topic: &str) -> u64 {
    let mgr = TransportManager::get_or_init().expect("the ticker observer's transport");
    let subscriber = mgr
        .create_subscriber_open_only(ticker_topic)
        .expect("the recorder has already opened the ticker topic");
    let deadline = Instant::now() + WORKER_STEPPED_DEADLINE;
    let mut wake = FdWakeSet::new();
    wake.watch(subscriber.event_listener_fd());
    let mut first = None;
    let mut last = 0;
    let mut frames = 0;
    let mature_span_ns = (WINDOW_HEAD_WINDOW_MS + 2 * WINDOW_HEAD_CADENCE_MS) * NS_PER_MS;
    while Instant::now() < deadline {
        // A wake can carry no frame. Clear notifications before the read so a
        // publisher racing an empty read can still wake the next wait.
        subscriber
            .drain_event_notifications()
            .expect("drain ticker notifications");
        let received = subscriber
            .try_receive_one_with(ListenerDrain::ByNextWait, |message| {
                last = message.header().timestamp_ns;
                first.get_or_insert(last);
                frames += 1;
            })
            .expect("observe ticker delivery after the recorder's first drains");
        if received {
            if let Some(first) = first.filter(|stamp| {
                frames >= WINDOW_HEAD_RUN_FRAMES && last.saturating_sub(*stamp) >= mature_span_ns
            }) {
                return first;
            }
        } else if wake.wait(deadline.saturating_duration_since(Instant::now())) == FdWake::TimedOut
        {
            break;
        }
    }
    panic!(
        "`{ticker_topic}` did not span a rolling window and two checkpoint cadences within \
         {WORKER_STEPPED_DEADLINE:?} after the recorder's first drains: {frames} frames, \
         first stamp {first:?}, last stamp {last}"
    );
}

fn assert_resume_input_and_collect_foreign_topics(
    bag: &Path,
    ticker_topic: &str,
    relay_topic: &str,
    stranger_topic: &str,
    observed_start_ns: u64,
) -> IndexSet<String> {
    let reader = cerulion_bag::BagReader::open(bag).expect("open the capture");
    let trace_manifest = reader
        .attachment("__cerulion/trace_manifest_rank0.json")
        .expect("read the rank-0 trace manifest")
        .expect("the capture has a rank-0 trace manifest");
    let manifest: serde_json::Value =
        serde_json::from_slice(&trace_manifest.data).expect("parse the rank-0 trace manifest");
    let relay = manifest["node_ids"]
        .as_array()
        .expect("the trace names its nodes")
        .iter()
        .position(|node| node == "relay")
        .expect("the trace names the relay");
    assert_eq!(
        manifest["inputs"]["relay"],
        serde_json::json!(["trigger_in"]),
        "the relay's only input is wired to the ticker"
    );

    let trace = reader.scheduler_trace().expect("read the finalized trace");
    let resume = trace
        .iter()
        .find(|r| r.rank() == 0 && r.record_type == RECORD_TYPE_STEP_BOUNDARY)
        .expect("the capture has a rank-0 step boundary");
    assert!(resume.step > 0, "the capture must begin at a mid-run step");
    let first_read = trace
        .iter()
        .filter(|r| r.rank() == 0 && r.step >= resume.step)
        .find(|r| {
            if r.record_type != RECORD_TYPE_READ_OUTCOME || r.node_idx as usize != relay {
                return false;
            }
            let (input, kind) = unpack_read_outcome_meta(r.global_level);
            input == 0
                && matches!(
                    kind,
                    READ_OUTCOME_BATCH_FRAME
                        | READ_OUTCOME_DRAINED_BATCH
                        | READ_OUTCOME_SERVED
                        | READ_OUTCOME_TAKEN
                )
        })
        .expect("the resumed trace must read a ticker frame");
    let required = u32::try_from(first_read.fire_time_ns).expect("a read names a wire sequence");

    let mut saved = None;
    let mut stranger_frames = 0;
    let mut recorded_foreign = IndexSet::new();
    for message in reader.messages().expect("read the finalized capture") {
        let message = message.expect("read a capture message");
        if message.topic == ticker_topic {
            let header =
                WireHeader::read_from_buf(&message.data).expect("read the ticker wire header");
            if header.sequence == required {
                saved = Some(header.timestamp_ns);
            }
        } else if message.topic != relay_topic
            && !message.topic.starts_with(cerulion_bag::RESERVED_PREFIX)
        {
            if message.topic == stranger_topic {
                assert_eq!(
                    message.data.get(WireHeader::SIZE..),
                    Some(b"co-tenant".as_slice()),
                    "the capture must hold the live stranger's payload"
                );
                stranger_frames += 1;
            }
            recorded_foreign.insert(message.topic);
        }
    }
    assert!(
        stranger_frames > 0,
        "no recorded frames on `{stranger_topic}`"
    );
    assert!(
        saved.is_some_and(|stamp| stamp >= observed_start_ns),
        "capture precondition: `{ticker_topic}` sequence {required}, first read at step {}, \
         must be saved in the mature window (saved stamp {saved:?}, observed start \
         {observed_start_ns})",
        first_read.step
    );
    recorded_foreign
}

/// Every `unmodelled` line a resim printed — the replay emits ONE for the whole
/// skipped set, so the COUNT is a claim about the reporting as well as about
/// the classifying.
fn unmodelled_lines(stderr: &str) -> Vec<&str> {
    stderr
        .lines()
        .filter(|l| l.contains("its graph does not model"))
        .collect()
}

/// **ARM 5: THE CO-TENANT.**
///
/// Arm 1 is the closed loop on a desk where nothing else is publishing. This is
/// the same loop on the desk a robot actually has: a SECOND live producer on the
/// DEFAULT iceoryx2 namespace that this run's graph neither produces nor
/// consumes — another graph, an orphaned `graph run-worker`, a leaked service.
///
/// Without a coverage manifest that ONE stranger topic makes the capture un-resimmable.
/// `replay_engine::classify_topics` tolerates an unmodelled recorded topic only
/// when the bag's own `record_coverage.json` marks it `source: discovered`; a
/// capture carrying no such manifest is refused at exit 2 as
/// "corrupt or hand-edited" — a corruption that has not happened, on a black box
/// the operator most needs when something else on the machine has gone wrong.
///
/// The oracle is the OUTCOME (exit 0) plus EXACTLY ONE `unmodelled` warn naming
/// every foreign topic with a recorded frame, including the stranger. BEFORE
/// resim, the run's own frames must match the SAME hand oracle arm 1 uses.
///
/// Arm 1 covers the case with no foreign topic to skip.
#[test]
#[serial]
fn a_capture_holding_a_co_tenants_topic_is_still_a_bag_resim_accepts() {
    let window = WINDOW_HEAD_WINDOW_MS.to_string();
    let cadence = WINDOW_HEAD_CADENCE_MS.to_string();
    let mut env = DEFAULT_MODE_ENV.to_vec();
    env.extend([
        ("CERULION_FLASHBACK_WINDOW_MS", window.as_str()),
        ("CERULION_FLASHBACK_CADENCE_MS", cadence.as_str()),
        ("NO_COLOR", "1"),
        (
            "RUST_LOG",
            "cerulion=info,cerulion_cli_engine=info,cerulion_bagd=info",
        ),
    ]);

    let mut frames_not_held = 0usize;
    let mut accepted = None;
    for attempt in 1..=CLEAN_CAPTURE_ATTEMPTS {
        let tmp = tempfile::tempdir().expect("tempdir");
        let root = tmp.path();
        let prefix = unique_prefix("plainco");
        build_workspace(root, &prefix);
        let home = root.join("home");
        let flashbacks = root.join("flashbacks");
        std::fs::create_dir_all(&home).unwrap();
        std::fs::create_dir_all(&flashbacks).unwrap();

        // The stranger. Started BEFORE the run so the window recorder's arm-time
        // scan (and every rescan after it) can see a live producer; its topic is
        // process-unique for the reason `unique_prefix` exists - a fixed name
        // collides with a service left behind by a SIGKILLed earlier run.
        let stranger_topic = format!("/{}/stranger, aux", unique_prefix("cotenant"));
        let stranger = CoTenant::spawn(&stranger_topic);

        // The DEFAULT execution mode, stated (see `DEFAULT_MODE_ENV`), with the
        // rolling window and checkpoint cadence shortened to `WINDOW_HEAD_*` so
        // pre-tap startup steps age out before capture.
        let (mut run, stderr_path) = spawn_run(root, &home, &flashbacks, &[], &env);
        wait_for_log_line(&mut run.0, &stderr_path, WINDOW_HELD);

        let ticker_topic = format!("/{prefix}/ticker/cmd");
        let relay_topic = format!("/{prefix}/relay/cmd");
        // The recorder learns each schema from the first frame it actually drains.
        for topic in [&ticker_topic, &relay_topic, &stranger_topic] {
            wait_for_log_line(
                &mut run.0,
                &stderr_path,
                &format!(
                    "bagd learned attach-mode schema (name \"unknown\", observability-grade) topic={topic} "
                ),
            );
        }
        let observed_start_ns = await_co_tenant_window(&ticker_topic);

        let mut flash = ChildGuard::single_process(
            Command::new(env!("CARGO_BIN_EXE_cerulion"))
                .args(["flashback", "--note", "co-tenant probe"])
                .current_dir(root)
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
        let flash_stdout = read_file(&root.join("flash.stdout"));
        assert!(
            flash_status.success(),
            "a PLAIN `graph run` holds a rolling window, so `cerulion flashback` must capture: \
             {flash_status:?}\nstdout:\n{flash_stdout}\nstderr:\n{}\nrun log:\n{}",
            read_file(&root.join("flash.stderr")),
            read_file(&stderr_path)
        );

        let captures = mcaps(&flashbacks);
        assert_eq!(
            captures.len(),
            1,
            "exactly one capture in this run's own directory, got {captures:?}\n{flash_stdout}"
        );
        let capture = captures[0].clone();

        stop_run(&mut run, &stderr_path);
        // The stranger has served its purpose; stop it before the resim so the
        // replay's transport does not share a namespace with a live publisher.
        drop(stranger);

        let reader = cerulion_bag::BagReader::open(&capture).expect("open the capture");
        let manifest: serde_json::Value = serde_json::from_slice(
            &reader
                .attachment("__cerulion/flashback.json")
                .expect("read the capture manifest")
                .expect("a capture carries its own manifest")
                .data,
        )
        .expect("the capture manifest is valid JSON");
        drop(reader);
        if let Some(reason) = frames_begin_late(&manifest, &prefix) {
            frames_not_held += 1;
            eprintln!(
                "attempt {attempt}: the capture judge refused the co-tenant capture with the \
                 frames-begin-late reason, the window recorder's startup race: {reason}"
            );
            continue;
        }
        accepted = Some((
            tmp,
            prefix,
            ticker_topic,
            relay_topic,
            stranger_topic,
            observed_start_ns,
            capture,
        ));
        break;
    }
    eprintln!(
        "co-tenant capture: {frames_not_held} capture(s) discarded as frames-not-held before an \
         accepted one"
    );
    let Some((tmp, prefix, ticker_topic, relay_topic, stranger_topic, observed_start_ns, capture)) =
        accepted
    else {
        panic!(
            "every one of {CLEAN_CAPTURE_ATTEMPTS} captures was refused with the frames-begin-late \
             reason, so the window recorder never caught the ticker's first resumed frames"
        );
    };
    let root = tmp.path();

    // THE PRECONDITION, asserted rather than assumed: without the stranger IN
    // the capture this arm reduces to arm 1 and proves nothing about co-tenancy.
    let foreign = assert_the_capture_accounts_for_every_topic_it_holds(&capture, &prefix);
    assert!(
        foreign.contains(&stranger_topic),
        "PRECONDITION: the capture must hold a CHANNEL for the co-tenant's topic \
         `{stranger_topic}`. Without it this arm is arm 1 with extra steps. Foreign topics \
         found: {foreign:?}"
    );
    let recorded_foreign = assert_resume_input_and_collect_foreign_topics(
        &capture,
        &ticker_topic,
        &relay_topic,
        &stranger_topic,
        observed_start_ns,
    );

    // The run's OWN frames still match the fixtures' hand oracle, so exit 0
    // below is a claim about real data.
    let frames = assert_frames_match_the_fixture_oracle(
        &capture,
        &prefix,
        "the capture",
        stamp_rule_for(DEFAULT_MODE_GATING),
    );
    assert!(frames > 0, "a capture over a live window carries frames");

    let (code, resim_err) = resim(root, &capture, &[], "resim");
    assert_eq!(
        code,
        Some(0),
        "project rule: a capture holding a co-tenant's topic must still be a \
         bag `bag play --resim` ACCEPTS. Exit 2 naming a `bag/graph mismatch` on \
         `{stranger_topic}` is the co-tenancy hole itself — the capture's coverage manifest is \
         missing, unreadable, or marks that topic `declared`.\nstderr:\n{resim_err}"
    );

    // …and it SAYS what it skipped.
    let warns = unmodelled_lines(&resim_err);
    assert_eq!(
        warns.len(),
        1,
        "the replay reports the topics it skipped ONCE for the whole set, never one \
         per topic: {warns:?}\n{resim_err}"
    );
    let warning = strip_ansi(warns[0]);
    let (count, topics) = warning
        .split_once(" skipped_topics=")
        .and_then(|(_, fields)| fields.split_once(" topics="))
        .unwrap_or_else(|| panic!("missing skipped topic fields: {warning}"));
    assert_eq!(count, recorded_foreign.len().to_string(), "{warning}");
    // The warning lists topics in first-frame order. A topic can contain ", ".
    let expected: Vec<_> = recorded_foreign.iter().map(String::as_str).collect();
    assert_eq!(
        topics,
        expected.join(", "),
        "the warning must name every foreign topic with a recorded frame: {warning}"
    );

    let executed = executed_steps(&resim_err);
    assert!(
        executed > 0,
        "the resim must actually re-execute the capture's suffix, got {executed} step(s):\n\
         {resim_err}"
    );
}

/// **ARM 2: `--no-rings`, on BOTH surfaces.**
///
/// There is no "capture that says declined": with no
/// rings nothing captured could be re-executed, and there is no
/// frames-only exception, so the run takes NO captures rather than un-resimmable
/// ones. What an operator gets is asserted on both surfaces instead:
///
/// 1. `cerulion flashback` reports that NOTHING answered, and writes no bag.
/// 2. A `bag record --run` attach to that same run carries the run's own
///    DECLINED statement, and `bag play --resim` refuses the bag it makes.
///
/// (2) is what makes this more than a restatement of
/// `flashback_argv_e2e_test::no_rings_declines_both_the_rings_and_the_window_recorder`:
/// that arm reads the run's `run.json` off the filesystem, this one follows the
/// same statement into a BAG and then into the replay verb's exit code.
#[test]
#[serial]
fn no_rings_takes_no_capture_and_its_attach_bag_is_refused_by_resim() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let root = tmp.path();
    let prefix = unique_prefix("plainnr");
    build_workspace(root, &prefix);
    let home = root.join("home");
    let flashbacks = root.join("flashbacks");
    std::fs::create_dir_all(&home).unwrap();
    std::fs::create_dir_all(&flashbacks).unwrap();

    let (mut run, stderr_path) = spawn_run(root, &home, &flashbacks, &["--no-rings"], &[]);
    // Wait for the point where the decision under test has actually been TAKEN.
    wait_for_log_line(&mut run.0, &stderr_path, FLASHBACK_DECISION);
    let log = strip_ansi(&read_file(&stderr_path));
    assert!(
        log.contains(r#"window="declined_no_rings""#),
        "`--no-rings` must reach its window-recorder decision and NAME that flag as the \
         cause:\n{log}"
    );

    // (1) The operator's own verb, against a run that is holding no window.
    let mut flash = ChildGuard::single_process(
        Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["flashback", "--note", "no-rings probe"])
            .current_dir(root)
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
    let flash_all = format!(
        "{}\n{}",
        read_file(&root.join("flash.stdout")),
        read_file(&root.join("flash.stderr"))
    );
    assert_ne!(
        flash_status.code(),
        Some(0),
        "a verb that printed 'asked' and exited 0 while nothing was holding a window would be \
         lying about the artifact it implies: {flash_status:?}\n{flash_all}"
    );
    assert!(
        strip_ansi(&flash_all).contains("no serving graph on this machine answered"),
        "…and it must SAY nothing answered, rather than failing opaquely:\n{flash_all}"
    );
    assert!(
        mcaps(&flashbacks).is_empty(),
        "the project rule admits no frames-only capture, so a `--no-rings` run writes NONE: {:?}",
        mcaps(&flashbacks)
    );

    // (2) The SAME run, followed into a bag: a mid-run attach carries the run's
    // own DECLINED statement, and the replay verb refuses what it made.
    let out = root.join("attach.mcap");
    let attach_log = record_the_run(root, &home, &out, 3);
    let bag_manifest = attach_run_manifest(&out);
    let trace = bag_manifest["trace"]
        .as_str()
        .unwrap_or_else(|| panic!("a `--run` attach bag states its trace: {bag_manifest}"));
    assert!(
        trace.contains("DECLINED scheduler-trace rings at launch"),
        "the run DECLINED rings, and that is a different fact from a run that wanted them and \
         could not have them, or one that predates them. Collapsing it into the legacy \
         'gave no reason' arm tells the reader nothing they can act on: {trace}\n\
         attach log:\n{attach_log}"
    );
    // …and it is not the LEGACY arm wearing a different sentence: that one is
    // what an empty ring list would be silently collapsed into, and it names
    // three causes none of which is this one.
    assert!(
        !trace.contains("gave no reason"),
        "a run that stated its choice must not be reported as one that said nothing: {trace}"
    );
    // By design an absence explanation names the CAUSE, never another verb's
    // flag. The reader of this bag is holding an artifact, not a command line.
    assert!(
        !trace.contains("--no-rings"),
        "the bag's statement names the cause, not the flag: {trace}"
    );

    let (code, resim_err) = resim(root, &out, &[], "resim_nr");
    assert_eq!(
        code,
        Some(2),
        "a bag with no scheduler trace is NOT replay-grade, and `bag play --resim` must refuse \
         it (exit 2) rather than re-execute nothing and report success:\n{resim_err}"
    );
    // …and it must refuse it for the RIGHT reason. Exit 2 is also what a corrupt
    // bag, a schema drift and a bag/graph mismatch get, so the code alone is
    // satisfied by refusals that say nothing about the trace — and a co-tenant
    // topic in the bag produces exactly one of those (see DISCOVERY_OFF).
    //
    // The refusal names the CHANNEL rather than a missing rank manifest, because
    // a run that declared no rings still gets a scheduler-trace channel — it is
    // simply empty, which is a more precise thing to be told than "an
    // attachment is missing".
    assert!(
        resim_err.contains("scheduler_trace"),
        "the refusal must name the MISSING SCHEDULER TRACE — a bare exit 2 is also what a \
         corrupt or mismatched bag gets, and this bag is neither:\n{resim_err}"
    );

    stop_run(&mut run, &stderr_path);
}

/// **ARM 3 — the OTHER consumer of the same rings.**
///
/// A capture proves the STANDING recorder can read a plain run's trace rings.
/// This proves a recorder that arrives LATER can too, which is the half
/// `run.json`'s ring declaration exists for: the standing recorder is handed its
/// ring names on the command line and never reads the manifest, so a declaration
/// that is wrong (or absent) is invisible to arm 1.
///
/// The oracle is the bag's own `__cerulion/run.json` — `TRACE_FROM_ATTACH`, the
/// verdict that says rings were found AND opened — plus the trace manifest the
/// replay gate reads, plus the coverage manifest's own `attached_late` marker
/// (an attach records from where it attached, and a bag that did not say so
/// would imply a coverage it does not have).
///
/// It then follows the same bag into `bag play --resim`, which must REFUSE it on
/// anchor coverage. That half rests on two facts read off the bag rather than on
/// when the attach happened to land — the trace begins above step 0, and the
/// attach declined the state plane — and the run is driven so that both hold by
/// construction. The note in the body says what that replaced and why.
#[test]
#[serial]
fn a_bag_record_run_attach_to_a_plain_run_carries_its_trace() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let root = tmp.path();
    let prefix = unique_prefix("plainatt");
    build_workspace(root, &prefix);
    let home = root.join("home");
    let flashbacks = root.join("flashbacks");
    std::fs::create_dir_all(&home).unwrap();
    std::fs::create_dir_all(&flashbacks).unwrap();

    // The DEFAULT execution mode, stated (see `DEFAULT_MODE_ENV`): this arm's
    // subject is the LATE consumer of the run's trace rings, not the
    // coordination contract, so it runs the mode a plain run resolves to.
    let (mut run, stderr_path) = spawn_run(root, &home, &flashbacks, &[], DEFAULT_MODE_ENV);
    wait_for_log_line(&mut run.0, &stderr_path, WINDOW_HELD);
    // THE MID-RUN RENDEZVOUS. `WINDOW_HELD` is the SUPERVISOR's landmark and says
    // nothing about the worker, so without this the recorder can open the trace
    // ring before a single boundary has been pushed and the bag begins at step 0
    // — a from-start recording wearing a mid-run attach's name. See
    // `await_the_worker_has_stepped`.
    await_the_worker_has_stepped(&format!("/{prefix}/ticker/cmd"));

    let out = root.join("attach.mcap");
    let attach_log = record_the_run(root, &home, &out, 4);
    stop_run(&mut run, &stderr_path);

    let manifest = attach_run_manifest(&out);
    assert_eq!(
        manifest["attached_mid_run"],
        serde_json::json!(true),
        "an attach records from where it attached, and the bag says so: {manifest}"
    );
    let trace = manifest["trace"]
        .as_str()
        .unwrap_or_else(|| panic!("a `--run` attach bag states its trace: {manifest}"));
    assert!(
        trace.contains("from the attach point"),
        "THE PLAIN-RUN PROPERTY for the late consumer: a plain run DECLARES rings and a mid-run \
         recorder OPENS them. Before this, a plain run's manifest declared none and this read \
         the legacy 'declares no trace rings' arm: {trace}\nattach log:\n{attach_log}"
    );

    let reader = cerulion_bag::BagReader::open(&out).expect("open the attach bag");
    assert!(
        reader
            .attachment("__cerulion/trace_manifest_rank0.json")
            .expect("read attachments")
            .is_some(),
        "the rings it opened produced a rank-0 trace manifest — the attachment `bag play \
         --resim`'s own gate refuses a bag without"
    );

    // COVERAGE: the recorder states what it tapped and that it began mid-run.
    let coverage: serde_json::Value = serde_json::from_slice(
        &reader
            .attachment("__cerulion/record_coverage.json")
            .expect("read attachments")
            .expect("a `--run` attach bag carries its coverage manifest")
            .data,
    )
    .expect("the coverage manifest is valid JSON");
    let tapped = coverage["tapped"]
        .as_object()
        .unwrap_or_else(|| panic!("coverage lists what was tapped: {coverage}"));
    let ticker = format!("/{prefix}/ticker/cmd");
    let entry = tapped.get(&ticker).unwrap_or_else(|| {
        panic!("the run DECLARES `ticker/cmd`, so a `--run` attach taps it: {coverage}")
    });
    assert_eq!(
        entry["source"],
        serde_json::json!("declared"),
        "`--run` records the topics the RUN DECLARES — that is what makes the flag mean \
         'record this run' rather than 'record whatever is live here': {coverage}"
    );
    assert!(
        tapped
            .values()
            .all(|t| t["attached_late"] == serde_json::json!(true)),
        "every channel of a mid-run attach is marked `attached_late` — a data-only tap requests \
         no back-fill, so coverage genuinely begins at the attach instant and nothing implies \
         otherwise: {coverage}"
    );
    // The same property, stated in the durable artifact as well as in the `trace`
    // sentence above: the run DECLARED rings and this recorder counted them.
    assert_eq!(
        coverage["rings_declared"],
        serde_json::json!(2),
        "a 1-group multi-process run declares ONE worker ring plus the departure ring, and a \
         mid-run attach reads both out of `run.json`: {coverage}"
    );

    // …and the frames it did capture are the ones these fixtures produce.
    assert_frames_match_the_fixture_oracle(
        &out,
        &prefix,
        "the attach bag",
        stamp_rule_for(DEFAULT_MODE_GATING),
    );

    // The declined-plane refusal — THE CONSEQUENCE, measured rather than
    // assumed.
    //
    // This run has a standing Flashback recorder (the always-on plane makes that the
    // DEFAULT shape), so the attach above DECLINED state-ring discovery: those
    // rings admit exactly one consumer and the standing recorder is it. The
    // question the refusal leaves open is what that costs the bag, and the answer is not
    // derivable from the refusal — the bag still carries its scheduler TRACE
    // (asserted above) and its FRAMES, so a reader could reasonably expect a
    // resim to work.
    //
    // It does not. MEASURED: exit 2, refused on ANCHOR COVERAGE — a mid-run
    // resume needs every executed node's state at one step, and a declined
    // sweep records none. The exit code alone is not the pin: 2 is also what a
    // corrupt bag, a schema drift and a bag/graph mismatch get, so the arm names
    // the reason as well.
    //
    // The distinction from its `--no-rings` sibling is the point. That bag is
    // refused for a MISSING TRACE (`scheduler_trace`); this one has a trace and
    // is refused for missing ANCHORS. Two different declined-plane bags, two
    // different refusals, and asserting only the code would let either message
    // drift into the other's.
    //
    // # What is TIMING-SHAPED here, and what pins it
    //
    // The `Some(2)` below must not rest on a wall nobody has written down. An
    // arm that attached as soon as the SUPERVISOR said it was holding a window and
    // simply hoped the WORKER had already stepped would race it: `bag record --run` opens
    // the run's trace ring at its LIVE cursor, so a worker that has pushed
    // nothing yet yields a recording that begins at STEP 0. At step 0
    // `plan_restore` answers `FromStart` (the constructor's state IS the state),
    // the bag is replay-grade with no anchors at all, and the resim re-executes
    // it and exits 0 — correctly, about a bag that is not the one this arm is
    // about. MEASURED on an idle desk, the whole margin is THREE STEPS; on a
    // loaded machine it goes to zero and the arm reports a product failure
    // (`left: Some(0)  right: Some(2)`, 81 steps re-executed).
    //
    // Nothing below is loosened. The shape is
    // established by CONSTRUCTION — `await_the_worker_has_stepped` above orders
    // the worker's steps before the recorder's ring attach, on the run's own
    // data plane rather than on a clock — and the two facts the refusal actually
    // rests on are READ OFF THE BAG instead of assumed:
    //
    //   * its trace begins ABOVE step 0, so a resume needs an anchor at all;
    //   * the attach DECLINED the state plane, so it recorded none.
    //
    // Both are load-independent, and a run that failed to produce either fails
    // on its own precondition naming which — never by inverting the verdict
    // below into a claim about the product.
    let first_boundary = first_rank0_boundary_step(&out).unwrap_or_else(|| {
        panic!(
            "PRECONDITION: this bag carries a rank-0 trace manifest (asserted above), so its \
             trace must carry a rank-0 STEP_BOUNDARY to resume from. A bag with none is the \
             `--no-rings` sibling's shape, not this one's"
        )
    });
    assert!(
        first_boundary > 0,
        "PRECONDITION: a MID-RUN attach records from where it attached, so its trace begins \
         ABOVE step 0 — which is what makes an anchor necessary at all. A trace beginning at \
         step 0 is a from-start recording, which `plan_restore` answers `FromStart` for and \
         `--resim` then accepts; that is a different bag and the refusal below would not be \
         about it. `await_the_worker_has_stepped` exists to make this impossible, so reaching \
         it means the worker pushed no boundary despite publishing \
         {WORKER_STEPPED_FRAMES} frame(s)"
    );
    // …and THE DECLINE ITSELF, which is why the bag carries no anchors.
    //
    // Timing matters for this claim: if the attach raced the worker's
    // first step, a sweeping attach would find no complete anchor either (the
    // cadence is 15 s and the run lives seconds), so deleting the refusal would
    // leave the arm green. The manifest states the
    // decision directly, and a real `graph run` + a real attach is the only
    // place that statement can be checked end to end: the three state-plane
    // arms in `cerulion_cli_engine/tests/bag_record_run_attach_test.rs` drive
    // HAND-WRITTEN manifests, and arm 5 below pins only the RUN's half of the
    // exchange.
    //
    // The two assertions are BOTH here because they fail apart, and that was
    // MEASURED rather than reasoned: the verdict string is
    // rendered from the reading taken ABOVE the branch that acts on it, so
    // `if false` leaves it saying `refused` while the recorder sweeps. It is the
    // ATTACHMENT that moves, and that is what this assertion is designed to catch.
    assert_eq!(
        manifest[cerulion_cli_engine::bag_cmd::STATE_RINGS_KEY].as_str(),
        Some(cerulion_cli_engine::bag_cmd::STATE_RINGS_REFUSED_STANDING),
        "PRECONDITION, and the decline pin: by design this plain run has a standing window \
         recorder holding its per-rank node-state rings, so the attach must DECLINE them and \
         say so in the bag. An attach that swept instead would record anchors whose presence \
         depends on where the 15 s cadence fell — which is exactly the timing-shaped verdict \
         this arm does not have: {manifest}"
    );
    // …and it must really have declined, not merely said so. A verdict string is
    // rendered from the reading taken BEFORE the branch that acts on it, so a
    // build that kept the words and dropped the refusal would satisfy the
    // assertion above while sweeping. `state_coverage.json` is written exactly
    // when the recorder was configured for checkpoints, so its ABSENCE is the
    // behavioural half — the same oracle, over a real run, that
    // `bag_record_run_attach_test`'s `a_standing_recorder_…` reads off
    // `BagdSummary::state_coverage`.
    assert!(
        reader
            .attachment(cerulion_bagd::STATE_COVERAGE_ATTACHMENT)
            .expect("read attachments")
            .is_none(),
        "a DECLINED attach sweeps no state rings, so it writes no \
         `{}` — its presence would mean the sweep ran anyway, and the refusal below would then \
         be about whichever anchors the 15 s cadence happened to land in this run's few seconds",
        cerulion_bagd::STATE_COVERAGE_ATTACHMENT
    );
    let (resim_code, resim_err) = resim(root, &out, &[], "d4attach");
    assert_eq!(
        resim_code,
        Some(2),
        "a mid-run attach that declined the state plane carries no anchors, so it is not \
         replay-grade and `bag play --resim` must refuse it rather than re-execute from a \
         state it does not have (this bag's trace begins at step {first_boundary}, so a \
         complete anchor at step {} was required):\n{resim_err}",
        first_boundary - 1
    );
    assert!(
        resim_err.contains("no anchor recorded") && resim_err.contains("resumes mid-run"),
        "…and refuse it for the ANCHOR reason, not the trace one: this bag HAS a scheduler \
         trace (asserted above), which is exactly what makes a bare exit 2 ambiguous \
         here:\n{resim_err}"
    );
    assert!(
        !resim_err.contains("scheduler_trace"),
        "…and must NOT report the missing-trace refusal its `--no-rings` sibling gets — the \
         two bags fail for different reasons and an operator acting on the wrong one \
         re-records a run that was already carrying what they were told it lacked:\n{resim_err}"
    );
}

/// **ARM 4 — NO-INERT-SHIPPING: rings are not gated on the kill switch.**
///
/// `CERULION_FLASHBACK=off` turns off the capture plane — the arm word, the
/// per-rank state rings, and the standing window recorder. It must NOT turn off
/// the scheduler-trace rings, or `cerulion bag record --run` would silently lose
/// the trace on every switched-off run: the two planes are orthogonal, and a
/// robot that turned the black box off to save memory has not asked to make a
/// deliberate recording unreplayable.
///
/// This arm is the ONLY one that fails the change it exists for — adding
/// `&& !flashback_switched_off()` to the ring-stamping predicate. Arms 1 and 3
/// both run with the plane ON, so both stay green under it.
#[test]
#[serial]
fn a_flashback_switched_off_run_still_stamps_rings_for_a_later_attach() {
    let tmp = tempfile::tempdir().expect("tempdir");
    let root = tmp.path();
    let prefix = unique_prefix("plainoff");
    build_workspace(root, &prefix);
    let home = root.join("home");
    let flashbacks = root.join("flashbacks");
    std::fs::create_dir_all(&home).unwrap();
    std::fs::create_dir_all(&flashbacks).unwrap();

    let (mut run, stderr_path) = spawn_run(
        root,
        &home,
        &flashbacks,
        &[],
        &[("CERULION_FLASHBACK", "off")],
    );
    wait_for_log_line(&mut run.0, &stderr_path, FLASHBACK_DECISION);
    // The PRECONDITION, asserted rather than assumed: this arm is only about a
    // switched-off plane if the plane really is off. A build that ignored the
    // kill switch would satisfy every assertion below while testing arm 3 again.
    let log = strip_ansi(&read_file(&stderr_path));
    assert!(
        log.contains(r#"window="switched_off""#),
        "the kill switch must really have taken the window recorder off, or this arm is arm 3 \
         in disguise:\n{log}"
    );

    let out = root.join("attach.mcap");
    let attach_log = record_the_run(root, &home, &out, 4);
    stop_run(&mut run, &stderr_path);

    let manifest = attach_run_manifest(&out);
    let trace = manifest["trace"]
        .as_str()
        .unwrap_or_else(|| panic!("a `--run` attach bag states its trace: {manifest}"));
    assert!(
        trace.contains("from the attach point"),
        "trace rings are NOT gated on `CERULION_FLASHBACK`. Gating them there loses the \
         scheduler trace on every switched-off run's deliberate recording: {trace}\n\
         attach log:\n{attach_log}"
    );

    // The BEHAVIOURAL half: STEP BOUNDARIES really are in the bag. A verdict
    // alone is satisfied by rings that were declared and opened and yielded
    // nothing, and a bare record count by a trace of FIREs with no boundary —
    // which is `ResimGap::NoBoundary`, i.e. still not re-executable. The
    // boundary is the record carrying the step's gating-clock value, and it is
    // what a resume re-advances to.
    let reader = cerulion_bag::BagReader::open(&out).expect("open the attach bag");
    let trace_records = reader
        .scheduler_trace()
        .expect("the bag's scheduler-trace channel decodes");
    let boundaries = trace_records
        .iter()
        .filter(|r| r.record_type == cerulion_core::trace_ring::RECORD_TYPE_STEP_BOUNDARY)
        .count();
    assert!(
        boundaries > 0,
        "the rings must have YIELDED step boundaries, not merely been opened — a resume derives \
         its step from a boundary, so a trace without one is `ResimGap::NoBoundary`. The bag \
         carries {} trace record(s) in total.",
        trace_records.len()
    );
}

/// The `run.json` of the ONE run this test's `CERULION_HOME` holds.
///
/// Read while the run is LIVE, deliberately: `RunDescriptor::drop` removes the
/// directory on a clean exit, so a manifest read after `stop_run` is a manifest
/// read from a directory that no longer exists.
fn live_run_manifest(home: &Path) -> serde_json::Value {
    // `CERULION_HOME` is taken as the config ROOT itself, so the runs live
    // directly under it — NOT under a `.cerulion` component, which is only
    // appended when the env is unset and the home directory is used.
    let runs = home.join("runs");
    let mut dirs: Vec<PathBuf> = std::fs::read_dir(&runs)
        .unwrap_or_else(|e| panic!("read {}: {e}", runs.display()))
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_dir())
        .collect();
    dirs.sort();
    assert_eq!(
        dirs.len(),
        1,
        "this arm's HOME holds exactly one run: {dirs:?}"
    );
    let path = dirs[0].join("run.json");
    let bytes = std::fs::read(&path).unwrap_or_else(|e| panic!("read {}: {e}", path.display()));
    serde_json::from_slice(&bytes).unwrap_or_else(|e| panic!("{} is JSON: {e}", path.display()))
}

/// [`live_run_manifest`], once it carries `key`.
///
/// A run logs its window-recorder decision and then amends `run.json` with it,
/// so a read right after the log line can land before the amendment. Each
/// amendment is an atomic rename, so this re-reads the manifest until `key` is
/// there or [`READY_DEADLINE`] passes, and returns the last read either way:
/// the caller's assertion names a manifest that never gained the key.
fn live_run_manifest_with(home: &Path, key: &str) -> serde_json::Value {
    let start = Instant::now();
    loop {
        let manifest = live_run_manifest(home);
        if manifest.get(key).is_some() || start.elapsed() >= READY_DEADLINE {
            return manifest;
        }
        std::thread::sleep(Duration::from_millis(50));
    }
}

/// **The declined-plane refusal, arm 5 — the RUN's half:** a real `graph run` writes its
/// window-recorder decision into `run.json`, so a later attach can read it.
///
/// The attach's half is pinned over hand-written manifests in
/// `cerulion_cli_engine/tests/bag_record_run_attach_test.rs`, where every state
/// is reachable without spawning a graph to produce it. What CANNOT be pinned
/// there is that a real run produces the state those arms assume — and the
/// failure mode is silent in exactly the way that matters: a build that never
/// wrote the key leaves every attach on the UNKNOWN arm, which by design
/// PROCEEDS, so the refusal would ship inert with the attach suite green.
///
/// Both shapes in ONE body, because the discriminator is the pair: a run that
/// starts a standing recorder against a run whose kill switch stops one. Either
/// assertion alone is satisfied by a writer that hardcodes its answer.
#[test]
#[serial]
fn a_run_writes_its_window_recorder_decision_into_run_json() {
    // (a) The DEFAULT shape: it gets a standing window recorder by design, and
    //     that recorder holds the run's capture-plane tag — so it IS a
    //     state-ring consumer and the manifest must say so.
    let tmp = tempfile::tempdir().expect("tempdir");
    let root = tmp.path();
    let prefix = unique_prefix("d4write");
    build_workspace(root, &prefix);
    let home = root.join("home");
    let flashbacks = root.join("flashbacks");
    std::fs::create_dir_all(&home).unwrap();
    std::fs::create_dir_all(&flashbacks).unwrap();

    let (mut run, stderr_path) = spawn_run(root, &home, &flashbacks, &[], &[]);
    wait_for_log_line(&mut run.0, &stderr_path, FLASHBACK_DECISION);
    // The PRECONDITION: this arm is only about a standing recorder if one was
    // really started. A spawn that best-effort failed takes the `not_started`
    // arm, whose manifest value is a `none:` — correct, and not what this half
    // is asserting.
    let log = strip_ansi(&read_file(&stderr_path));
    assert!(
        log.contains(r#"window="own_recorder""#),
        "this arm needs a run that really started its window recorder:\n{log}"
    );
    let manifest = live_run_manifest_with(&home, "state_ring_consumer");
    let standing = manifest["state_ring_consumer"].as_str().unwrap_or_else(|| {
        panic!(
            "a run must record its window-recorder decision where a later attach can read it \
             — a log line is not readable by another process: {manifest}"
        )
    });
    assert_eq!(
        standing, "standing",
        "a run holding a standing recorder must say STANDING, or every attach lands on the \
         UNKNOWN arm and the refusal ships inert"
    );
    stop_run(&mut run, &stderr_path);

    // (b) The kill switch: no recorder is started, so nothing is draining the
    //     state rings and an attach must be free to sweep them. A `none:` with
    //     the CAUSE, never a flag, by design.
    let tmp_off = tempfile::tempdir().expect("tempdir");
    let root_off = tmp_off.path();
    let prefix_off = unique_prefix("d4writeoff");
    build_workspace(root_off, &prefix_off);
    let home_off = root_off.join("home");
    let flashbacks_off = root_off.join("flashbacks");
    std::fs::create_dir_all(&home_off).unwrap();
    std::fs::create_dir_all(&flashbacks_off).unwrap();

    let (mut run_off, stderr_off) = spawn_run(
        root_off,
        &home_off,
        &flashbacks_off,
        &[],
        &[("CERULION_FLASHBACK", "off")],
    );
    wait_for_log_line(&mut run_off.0, &stderr_off, FLASHBACK_DECISION);
    let log_off = strip_ansi(&read_file(&stderr_off));
    assert!(
        log_off.contains(r#"window="switched_off""#),
        "this half needs the kill switch to have really taken the recorder off:\n{log_off}"
    );
    let manifest_off = live_run_manifest_with(&home_off, "state_ring_consumer");
    let none = manifest_off["state_ring_consumer"]
        .as_str()
        .unwrap_or_else(|| panic!("the switched-off run states its decision too: {manifest_off}"));
    assert!(
        none.starts_with("none: "),
        "a run with no standing consumer must say so positively — an absent key is UNKNOWN, \
         which is a different (and weaker) answer: {none}"
    );
    assert!(
        none.contains("switched off"),
        "…and name the CAUSE, so an operator reading a bag months later knows why: {none}"
    );
    assert!(
        !none.contains("--no-rings") && !none.contains("--record"),
        "project rule: an absence names the cause, never another verb's flag: {none}"
    );
    stop_run(&mut run_off, &stderr_off);
}

/// The PERTURBED twin of `ticker`: the same `#[cerulion_node(period_ms = 50)]`
/// shape and port, publishing `cmd.x = 1000.0` where the original publishes
/// `0.0`, the CI stand-in for "rebuild the node with a changed constant".
const PERTURBED_FIXTURE: &str = "test_node_macro_period_perturbed_cdylib";

/// How many run+capture attempts arm 1 and arms 6 to 8 make to obtain a capture
/// their oracle can judge, before failing loudly.
///
/// THREE preconditions are the machine's rather than the candidate's, and each
/// is retried here rather than weakened (arm 1 retries the third only):
///
/// * LOSS-FREE. A window tap that overflowed on a busy machine drops frames the
///   re-execution then reproduces, which `--verify` reports as a divergence.
/// * MID-RUN. The capture must begin past step 0, or `plan_restore` answers
///   `FromStart` and the arm never reaches the mid-run resume it exists to pin.
///   A capture this early embeds the run's step-0 checkpoint and its trace is
///   trimmed to the step after it, so its first rank-0 boundary is step 1; one
///   that begins at step 0 selected no checkpoint at all.
/// * FRAMES HELD. The window recorder starts after the run is released and
///   nothing waits for it, so its taps can attach after the ticker frames the
///   capture's first resumed step reads. The capture judge then refuses the
///   capture with its frames-begin-late reason ([`frames_begin_late`]). Any
///   other refusal fails the arm.
///
/// A fresh attempt, never a weaker oracle (the `--record` siblings do the same).
const CLEAN_CAPTURE_ATTEMPTS: usize = 5;

/// The fixed parts of the capture judge's frames-begin-late reason, one per
/// resume shape (from a checkpoint, and from the run's first step).
const FRAMES_BEGIN_LATE_CAUSES: [&str; 2] = [
    "a frame the capture never held: its frames on that topic start later than the checkpoint \
     this capture resumes from, because the recorder's taps attached after it, as in a capture \
     taken in the first seconds of a run, or because the window let them go.",
    "a frame the capture never held: its frames on that topic start later than the run's first \
     step, because the recorder's taps attached after it, as in a capture taken in the first \
     seconds of a run, or because the window let them go.",
];

/// `Some(reason)` when the capture judge refused this capture because its frames
/// on this run's ticker topic begin after the step its trace resumes at: the
/// window recorder's startup race. `None` for a resimmable capture and for every
/// other refusal, including the same gate's "a frame its window lost" form,
/// which the caller's `resimmable: true` assertion then names.
fn frames_begin_late(manifest: &serde_json::Value, prefix: &str) -> Option<String> {
    if manifest["anchor"]["resimmable"] != serde_json::json!(false) {
        return None;
    }
    let reason = manifest["anchor"]["resimmable_reason"].as_str()?;
    let lead = format!("this capture's frames on '/{prefix}/ticker/cmd' from writer ");
    (reason.starts_with(&lead) && FRAMES_BEGIN_LATE_CAUSES.iter().any(|c| reason.contains(c)))
        .then(|| reason.to_string())
}

/// How many ticker frames arms 6 to 8 wait out before taking their capture.
///
/// [`WORKER_STEPPED_FRAMES`] proves the worker is PAST its first step, which is
/// all arm 3's attach needs. These arms need the run FURTHER along, so the
/// window holds many steps for the resume to re-execute. It trims nothing: ~2 s
/// is far inside a 30 s window, and the capture's first rank-0 boundary is step
/// 1 because it embeds the run's step-0 checkpoint. A CONDITION rather than a
/// sleep, for the usual reason and in the usual direction: a fixed span loses
/// on a starved runner, which sleeps it out having executed almost nothing and
/// inverts the arm's precondition. The fixture's period is 50 ms, so this is
/// ~2 s of a healthy run.
const FREE_RUN_MID_RUN_FRAMES: usize = 40;

/// The PER-TAP rule the recorder stamps a row's `loss_counting_basis` with,
/// restated over the three coverage-manifest fields it reads.
///
/// A tap proves its prefix only when the recorder armed BEFORE the producers,
/// the caller NAMED the topic, and the tap did not attach late; anything else
/// took a contiguous head as its baseline and cannot see what it missed. The
/// always-on window recorder is spawned with an empty `--topics-json`, so
/// every tap it opens is `discovered` and this can only answer
/// `prefix_invisible` there.
fn tap_basis_token(
    armed_before_producers: bool,
    source: TapSource,
    attached_late: bool,
) -> &'static str {
    if armed_before_producers && source == TapSource::Declared && !attached_late {
        "prefix_proven"
    } else {
        "prefix_invisible"
    }
}

/// The DOCUMENT floor: the weaker of every tap's own basis, and
/// `prefix_invisible` outright unless the recorder armed ahead of the
/// producers.
///
/// The `armed_before_producers` term is not redundant with the walk: a run
/// with NO taps makes the walk vacuously true, and a recorder holding nothing
/// must report the guarantee it was given rather than manufacture one.
fn floor_basis_token(coverage: &RecordCoverage) -> &'static str {
    let every_tap_proves = coverage.tapped.values().all(|tap| {
        tap_basis_token(
            coverage.armed_before_producers,
            tap.source,
            tap.attached_late,
        ) == "prefix_proven"
    });
    if coverage.armed_before_producers && every_tap_proves {
        "prefix_proven"
    } else {
        "prefix_invisible"
    }
}

/// A coverage manifest carrying nothing but the terms [`floor_basis_token`]
/// reads, so the floor rule can be driven at shapes no fixture produces.
fn coverage_with(armed_before_producers: bool, taps: &[(TapSource, bool)]) -> RecordCoverage {
    RecordCoverage {
        armed_before_producers,
        tapped: taps
            .iter()
            .enumerate()
            .map(|(i, (source, attached_late))| {
                (
                    format!("/t{i}"),
                    TappedTopic {
                        source: *source,
                        frames_recorded: 0,
                        attached_late: *attached_late,
                        prefix_lost: None,
                        schema_source: None,
                    },
                )
            })
            .collect(),
        ..RecordCoverage::default()
    }
}

/// The PER-TAP token, pinned over the full 2x2x2 of the fields it reads.
///
/// [`tap_basis_token`] is PURE and the arm above drives it only at the shape
/// this fixture can produce, where every tap is `discovered` and the answer is
/// `prefix_invisible` whatever the rule says. So a token collapsed to its else
/// arm, or one that dropped any single conjunct, passes the capture gate in
/// full. The oracle is the HAND table the recording crate states beside its own
/// `tap_loss_counting_basis`, copied rather than re-derived: exactly one shape
/// proves a prefix, and flipping any one term off it loses the proof.
#[test]
#[serial]
fn a_taps_basis_token_is_proven_only_where_all_three_coverage_terms_hold() {
    for (armed, source, late, want) in [
        (true, TapSource::Declared, false, "prefix_proven"),
        // DISCOVERED on an armed recorder: the producer was already running
        // when the tap opened, which is what this whole plane reads.
        (true, TapSource::Discovered, false, "prefix_invisible"),
        // Named, but attached mid-run: coverage begins at the attach.
        (true, TapSource::Declared, true, "prefix_invisible"),
        (true, TapSource::Discovered, true, "prefix_invisible"),
        // With no arm-ordering guarantee at all, nothing is proven.
        (false, TapSource::Declared, false, "prefix_invisible"),
        (false, TapSource::Discovered, false, "prefix_invisible"),
        (false, TapSource::Declared, true, "prefix_invisible"),
        (false, TapSource::Discovered, true, "prefix_invisible"),
    ] {
        assert_eq!(
            tap_basis_token(armed, source, late),
            want,
            "the per-tap rule reads armed before producers {armed}, source {source:?}, \
             attached late {late}"
        );
    }
}

/// The DOCUMENT floor, pinned over its rows AND over the EMPTY tap set.
///
/// Same reason as the arm above: on this fixture the floor is
/// `prefix_invisible` by construction, so a collapsed [`floor_basis_token`]
/// reads green through the capture gate. Both of its terms are driven here, and
/// the weaker row is placed at each end of the walk so a rule that stopped at
/// the first row cannot pass both.
#[test]
#[serial]
fn the_document_floor_token_is_the_weakest_row_and_the_arming_term_gates_it() {
    let proving = (TapSource::Declared, false);
    let discovered = (TapSource::Discovered, false);
    let late = (TapSource::Declared, true);
    // Armed, and every row proves its own head: the one proving shape.
    assert_eq!(
        floor_basis_token(&coverage_with(true, &[proving, proving])),
        "prefix_proven"
    );
    // ONE row short of it takes the whole document with it, at either end.
    assert_eq!(
        floor_basis_token(&coverage_with(true, &[proving, discovered])),
        "prefix_invisible"
    );
    assert_eq!(
        floor_basis_token(&coverage_with(true, &[discovered, proving])),
        "prefix_invisible"
    );
    assert_eq!(
        floor_basis_token(&coverage_with(true, &[proving, late])),
        "prefix_invisible"
    );
    // The arming term gates: no row is more covered than the guarantee.
    assert_eq!(
        floor_basis_token(&coverage_with(false, &[proving, proving])),
        "prefix_invisible"
    );
    // NO TAPS: the walk is vacuously true, so the arming term is what answers,
    // and dropping it would have an EMPTY unarmed document claim a proof.
    assert_eq!(
        floor_basis_token(&coverage_with(true, &[])),
        "prefix_proven"
    );
    assert_eq!(
        floor_basis_token(&coverage_with(false, &[])),
        "prefix_invisible"
    );
}

/// Every RECORDER LOSS the capture's own health document
/// (`CAPTURE_RECORDER_HEALTH_ATTACHMENT`, the run-cumulative document, so an
/// UPPER bound on what this window lost) reports for this run's two graph
/// topics, as the sentences the retry gate prints. An EMPTY vector is the
/// loss-free claim; `None` means the attachment is absent, which on a
/// finalized capture is a harness failure rather than health.
///
/// # `frames_lost` alone is not a loss-free claim
///
/// It counts one producer, tap-queue overflow against an established
/// sequence baseline. The SAME document states two more, and both are
/// run-level rather than per-topic, which is the same upper-bound direction
/// the per-topic counts already carry:
///
///  * `dropped_unwritten` frames left their tap's queue and never reached the
///    bag at all (a writer that is GONE, a latched write error, or the
///    force-drop test seam; a FULL hand-off channel defers the batch and
///    retries it rather than dropping it), so no per-topic counter can see
///    them;
///  * a `prefix_invisible` loss-counting basis says a contiguous prefix was
///    dropped before a tap's FIRST drain and TAKEN AS the baseline, so a zero
///    `frames_lost` beneath it means "nothing was counted", not "nothing was
///    lost".
///
/// # The basis is ASSERTED, not gated, and its token is DERIVED
///
/// The always-on window recorder is spawned with an EMPTY `--topics-json`, so
/// every tap it opens carries `source: discovered`, and a tap proves its
/// prefix only when the recorder armed ahead of the producers AND the caller
/// NAMED the topic AND the tap did not attach late. So `prefix_invisible` is
/// what this plane reads by CONSTRUCTION rather than by luck, on any machine
/// and at any speed. Retrying on it would therefore refuse every capture this
/// fixture can produce, which is why it is asserted here rather than added to
/// the retry gate: it is a permanent property of the recorder this arm uses,
/// not an attempt that went badly.
///
/// The expected token is DERIVED from the capture's own coverage manifest by
/// [`tap_basis_token`] and [`floor_basis_token`], the rules the recorder
/// stamps the document with, so the oracle follows the run rather than a
/// constant typed beside it and it fails when the two documents a capture
/// carries DISAGREE.
///
/// WHICH term carries the pin is worth stating exactly, because the two
/// documents do not read the same inputs. A capture's manifest stamps
/// `armed_before_producers: false` unconditionally (`build_capture_coverage`:
/// a rolling window begins at its own floor, so it makes no head claim on any
/// topic), while the health document derives its token from the recorder's
/// REAL arming flag. That term is therefore a constant on the manifest side
/// and carries nothing.
///
/// What holds the two sides together is the term that IS a function of this
/// recording, and it is enough on its own: every tap's `source` is
/// `discovered`, because the window recorder is spawned with an empty
/// `--topics-json`, and a discovered tap answers `prefix_invisible` whatever
/// the arming flag says. So both documents reach `prefix_invisible` from the
/// same structural fact about the tap set rather than from one constant
/// meeting another.
///
/// The limit that leaves, stated rather than papered over: a recorder that
/// one day both armed ahead of its producers AND named these topics would
/// state `prefix_proven` in its health document while a capture's manifest
/// still stamped `false`, and this assert would RED. That is the loud
/// direction, and it is the one to take while a capture's manifest carries no
/// arming guarantee to read.
///
/// What the arm can still claim under that basis comes from its own shape:
/// the comparison begins at the capture's ANCHOR, not at the topic's first
/// frame, so a contiguous prefix dropped before the first drain sits outside
/// the compared suffix by construction. What the gate below cannot rule out
/// is a prefix loss INSIDE that suffix, and no counter in this document can:
/// the coverage manifest's per-topic `prefix_lost` would, and a Flashback
/// capture carries this health document and no coverage manifest.
///
/// Sequence GAPS stay admitted for the same reason: the rolling window trims
/// this capture's head, so its first recorded frame is ordinarily not the
/// topic's first.
///
/// # The SIBLING terms, read or accounted for
///
/// Read and CHARGED beside `frames_lost`: `gap_detection_disabled_reason`,
/// which makes `frames_lost` 0 by construction and is the one field that
/// reports both the declared and the runtime disable (so it covers
/// `multi_publisher` and `sequence_anomaly` as well), and
/// `baseline_resets_after_first`, a mid-stream re-arm that swallows a wire gap
/// with no counter moving at all.
///
/// Read and NOT charged: `staging_full_passes` rides the `frames_lost`
/// sentence as context rather than standing as its own reason, because on a
/// tap whose detector is armed it says the drain stopped and the topic's queue
/// then held the wait, and whatever that queue did not hold is already counted
/// as `frames_lost`; charging it alone would refuse a capture that lost
/// nothing. The per-row `loss_counting_basis` is read and asserted EQUAL to
/// the token that row's own coverage record implies, for the reason the
/// document floor is.
///
/// Not loss terms, so not read: `gap_events` counts the gaps whose sizes
/// `frames_lost` already sums; `defer_count` counts batches RETAINED and
/// retried, which is the opposite of a drop; `classify_calls` reports whether
/// classification spanned the frames, which is the disabled-detector question
/// already charged above; `first_seq` and `last_seq` describe the sequence
/// GAPS this arm admits by design.
fn capture_loss_indicators(bag: &Path, prefix: &str) -> Option<Vec<String>> {
    let reader = cerulion_bag::BagReader::open(bag).expect("open the capture");
    let att = reader
        .attachment(CAPTURE_RECORDER_HEALTH_ATTACHMENT)
        .expect("read attachments")?;
    let raw = String::from_utf8_lossy(&att.data).into_owned();
    let v: serde_json::Value = serde_json::from_str(&raw).unwrap_or_else(|e| {
        panic!("the capture's recorder health is not valid JSON ({e}):\n{raw}")
    });
    let topics = v["topics"].as_object().unwrap_or_else(|| {
        panic!(
            "the capture's recorder health carries no `topics` object; the per-topic \
             frames_lost term cannot be read, so this guard would report health it never \
             looked for:\n{raw}"
        )
    });
    // The capture's OWN coverage manifest, which carries the three fields the
    // recorder derives every `loss_counting_basis` from. The expected tokens
    // below come off it rather than out of a literal, so the oracle states the
    // coverage this run HAD.
    let coverage_att = reader
        .attachment(RECORD_COVERAGE_ATTACHMENT)
        .expect("read attachments")
        .unwrap_or_else(|| {
            panic!(
                "this capture carries `{CAPTURE_RECORDER_HEALTH_ATTACHMENT}` and no \
                 `{RECORD_COVERAGE_ATTACHMENT}`, so the loss-counting basis its health states \
                 cannot be checked against the coverage the recorder actually had"
            )
        });
    let coverage: RecordCoverage = serde_json::from_slice(&coverage_att.data)
        .unwrap_or_else(|e| panic!("the capture's coverage manifest must parse: {e}"));
    // The two topics this arm is SCOPED to, named once: the per-topic reads
    // below walk them. The run-level count further down is charged whatever
    // else the document accounts for, for the reason stated at its own read.
    let graph_topics: Vec<String> = ["ticker/cmd", "relay/cmd"]
        .iter()
        .map(|suffix| format!("/{prefix}/{suffix}"))
        .collect();
    let mut reported = Vec::new();
    for topic in &graph_topics {
        // PRESENT, not merely non-lossy. A topic the health document
        // does not carry contributes nothing to the gate this feeds, so a
        // recorder that tapped ONE of the two graph topics would read
        // as a loss-free capture of both. The gate's whole job is to
        // refuse a capture the re-execution will out-produce.
        let health = topics.get(topic).unwrap_or_else(|| {
            panic!(
                "the capture's recorder health carries no entry for `{topic}`, so the \
                 loss gate would pass it by DEFAULT. It accounts for {:?}:\n{raw}",
                topics.keys().collect::<Vec<_>>()
            )
        });
        let lost = health["frames_lost"]
            .as_u64()
            .unwrap_or_else(|| panic!("`{topic}` carries no readable `frames_lost`: {health}"));
        // The recorder OMITS these at their healthy default, so an ABSENT key
        // is that default and only a present unreadable one is a malformed
        // document.
        let staging_full = match &health["staging_full_passes"] {
            serde_json::Value::Null => 0,
            n => n.as_u64().unwrap_or_else(|| {
                panic!("`{topic}` carries an unreadable `staging_full_passes`: {health}")
            }),
        };
        if lost > 0 {
            reported.push(format!(
                "`{topic}` lost {lost} frame(s) to tap-queue overflow, with {staging_full} \
                 drain pass(es) stopped on a full staging arena"
            ));
        }
        // A DISABLED gap detector makes the zero above say nothing at all
        // about this topic, so it is a loss indicator in its own right.
        if let serde_json::Value::String(why) = &health["gap_detection_disabled_reason"] {
            reported.push(format!(
                "`{topic}` has gap detection DISABLED ({why}), so its `frames_lost` is 0 by \
                 construction and what it lost is unmeasured"
            ));
        }
        // The silent-loss tripwire. No production path re-arms a baseline
        // mid-stream today, so this reads 0 on every capture this fixture can
        // produce; it costs one field read and it fires if one ever appears.
        let resets = match &health["baseline_resets_after_first"] {
            serde_json::Value::Null => 0,
            n => n.as_u64().unwrap_or_else(|| {
                panic!("`{topic}` carries an unreadable `baseline_resets_after_first`: {health}")
            }),
        };
        if resets > 0 {
            reported.push(format!(
                "`{topic}` re-armed its gap baseline {resets} time(s) after its first frame, \
                 which swallows a wire gap with no counter moving"
            ));
        }
        // …and what THIS row's numbers can see, read per row rather than
        // inferred from the document floor below.
        let basis = health["loss_counting_basis"].as_str().unwrap_or_else(|| {
            panic!(
                "`{topic}` states no `loss_counting_basis`, so its counts carry no scope: {health}"
            )
        });
        let tap = coverage.tapped.get(topic).unwrap_or_else(|| {
            panic!("the capture's coverage manifest carries no entry for `{topic}`")
        });
        let expected = tap_basis_token(
            coverage.armed_before_producers,
            tap.source,
            tap.attached_late,
        );
        assert_eq!(
            basis, expected,
            "`{topic}` states the loss-counting basis `{basis}`, and its own coverage record \
             (armed before producers {}, source {:?}, attached late {}) implies `{expected}`. \
             A disjunction over both known tokens cannot fail on a well formed document; what \
             the scope of this row's counts IS, is what the two documents agree on: {health}",
            coverage.armed_before_producers, tap.source, tap.attached_late
        );
    }
    // Run-level, and the SUM over every tap the recorder holds. CHARGED
    // whatever else the document accounts for, because a nonzero count here
    // implicates this arm's own two topics as well: the counter has ONE
    // increment site and it charges every tap in the drained batch, and all
    // three ways to reach it are writer-wide rather than per topic (a writer
    // that is gone, a latched write error, or the force-drop test seam). So
    // "a co-tenant dropped and these two did not" is not a shape the recorder
    // can produce, and exempting on the mere PRESENCE of a co-tenant row would
    // retire the charge on the ordinary case this file documents elsewhere as
    // ordinary. On the one shape that reaches a finalized bag the capture is
    // untrustworthy for these two topics too, so refusing it is the answer.
    let unwritten = v["dropped_unwritten"].as_u64().unwrap_or_else(|| {
        panic!("the capture's recorder health carries no readable `dropped_unwritten`:\n{raw}")
    });
    if unwritten > 0 {
        reported.push(format!(
            "{unwritten} frame(s) were drained from a tap and never written to the bag"
        ));
    }
    // The basis is the SCOPE of every count above, so the gate states it
    // rather than retries on it (see this function's own doc). The expected
    // token is DERIVED from the capture's coverage manifest by the same floor
    // rule the recorder applies, so the oracle moves with the run instead of
    // pinning a literal beside it, and the two documents one capture carries
    // are held to agreeing.
    let expected_floor = floor_basis_token(&coverage);
    assert_eq!(
        v["loss_counting_basis"],
        serde_json::json!(expected_floor),
        "this capture's coverage manifest implies a `{expected_floor}` floor (armed before \
         producers {}, over {} tapped topic(s)), and its health document states otherwise. \
         The floor is what this gate may say a zero `frames_lost` MEANS, so a document that \
         disagrees with the coverage it was written beside leaves that claim resting on \
         nothing:\n{raw}",
        coverage.armed_before_producers,
        coverage.tapped.len()
    );
    Some(reported)
}

/// **ARMS 6 to 8: THE ONE-RANK LOOP (the mid-run resume), under each execution mode.**
///
/// The SAME plain 1-group run as arm 1, executed under `env` (arm 6: the
/// explicit `CERULION_EXECUTION_MODE=free_run` spelling; arm 7: the variable
/// REMOVED, the default; arm 8: the `lockstep` opt-out). What a free-run
/// capture then is: `coordination: free_run`, ONE worker rank, a recording
/// that begins MID-RUN (the capture embeds the run's step-0 checkpoint, so its
/// trace begins at step 1), and a complete anchor at `S`: exactly the
/// one-worker-rank bag `resolve_resume` admits by rank count
/// (`FreeRunResumeUnsupported`) while the capture's own manifest claimed
/// `resimmable: true`. For one worker rank the three assumptions that refusal
/// named hold trivially, so the bag takes the ordinary resume, the same one a
/// lockstep capture (arm 8) takes.
///
/// The claims, in the order the sibling arms settled on: the run's `run.json`
/// reads the `gating` label the mode implies (`want_gating`); the recorded
/// frames match the fixture HAND ORACLE, under the frame-stamp rule that label
/// implies (see [`stamp_rule_for`], so the `lockstep` arm is judged under the
/// STRICT rule); the capture stamps the coordination the mode implies
/// (`want_coordination`) AND is genuinely mid-run (a
/// from-start capture would pass the rest of this arm without exercising the
/// resume) AND claims `resimmable: true`; then `bag play --resim all --verify`
/// exits 0 TWICE with byte-identical `--report` JSON whose `resume` block matches
/// the saved checkpoint and the first recorded boundary. The same capture
/// re-executed against the perturbed ticker exits 1 with a
/// `FRAME-CONTENT DIVERGENCE` naming the ticker's topic.
///
/// The gate is the claim leg 3 adds. The fixture's relay consumes the ticker's
/// topic and both nodes sit in ONE process group, so a free-run capture carries a
/// graph-produced edge inside one rank and the read gate is armed on it: the
/// relay drains a ticker frame at the step the recording drained it, whatever
/// this host's timing offers. `read_log_enforcement.status` is asserted to be
/// `enforced` with `frames_admitted > 0` on the two free-run arms and `lockstep`
/// on the opt-out arm, because a binary that never armed the gate reaches every
/// other assertion in this arm identically. Leg 4 asserts the boundary from the
/// other side: a changed constant is `FRAME-CONTENT DIVERGENCE` and NOT
/// `EDGE-READ DIVERGENCE`, so a data divergence can never be reported as a
/// schedule one.
///
/// `--verify` IS driven here, unlike arm 1, and arm 1's reason for not driving
/// it does not apply: that arm's capture may begin at step 0 with a lossy head,
/// so the re-execution produces frames the window dropped; this arm's capture
/// RESUMES from its anchor, so the comparison begins where the recording does.
/// What can still break it is a tap overflow INSIDE the window on a loaded
/// machine, which is why the capture is gated on the recorder's own loss count
/// and retried rather than the oracle loosened (see `CLEAN_CAPTURE_ATTEMPTS`).
///
/// TWO negative controls, both RUN: at the base tree the same arm exits 2 at leg 3 with
/// the refusal naming the free-run stamp and the mid-run first boundary; at
/// the admission WITHOUT the worker's clock fix (the free-run rank still on
/// the `RealClock` "live arm"), it exits 2 at leg 3 with check 3 naming the
/// first admitted ticker frame as matching no boundary target, the kept
/// capture behind that verdict carried ticker frames at target+42..84 us and
/// relay frames at target+154..222 us on every step, and its worker log said
/// `build_path=FreeRunLive`. This arm is therefore the real-binary oracle for
/// BOTH halves of the change: the engine's admission and the worker's clock.
///
/// Prerequisite beyond the file's: `cargo build -p test_node_macro_period_perturbed_cdylib`.
fn one_rank_capture_resims_and_verifies_under(
    stem: &str,
    env: &[(&str, &str)],
    want_coordination: &str,
    want_gating: &str,
    want_enforcement: &str,
) {
    let mut last_retry = String::new();
    let mut frames_not_held = 0usize;
    for attempt in 1..=CLEAN_CAPTURE_ATTEMPTS {
        let tmp = tempfile::tempdir().expect("tempdir");
        let root = tmp.path();
        let prefix = unique_prefix(stem);
        build_workspace(root, &prefix);
        let home = root.join("home");
        let flashbacks = root.join("flashbacks");
        std::fs::create_dir_all(&home).unwrap();
        std::fs::create_dir_all(&flashbacks).unwrap();

        // ------------------------------------------------------------ leg 1
        // The run, under this arm's execution-mode environment.
        let (mut run, stderr_path) = spawn_run(root, &home, &flashbacks, &[], env);
        wait_for_log_line(&mut run.0, &stderr_path, WINDOW_HELD);
        // THE MID-RUN RENDEZVOUS (arm 3's, deepened): a capture whose trace
        // begins at step 0 needs no anchor and would not exercise the
        // admission, so this waits on the CONDITION that the run is well past
        // its first step rather than sleeping out a span that a loaded machine
        // would spend doing nothing.
        await_the_worker_has_published(&format!("/{prefix}/ticker/cmd"), FREE_RUN_MID_RUN_FRAMES);
        // run.json's `gating` label is not a second evaluation of the
        // predicate the worker keys its clock discipline on. The descriptor
        // is rendered BEFORE dispatch, when no ring exists and the only fact
        // available is whether rings were asked for, so that first write
        // carries the INTENT; the supervisor classifies again the moment its
        // trace plane is decided, off the ring tags it really stamped into
        // the worker plans, and RE-STAMPS the field (`restamp_run_gating`).
        // That second read is the same plan field each rank resolves its own
        // build path from, so the label and every rank's clock discipline
        // come off ONE fact. A plain free-run run therefore reads
        // `recorded_wall`, never `wall`, the read-only RealClock arm that is
        // now `--no-rings` only, and a lockstep run reads `quantum`; a plane
        // the `/dev/shm` free-space gate refused stamps no tags, every rank
        // takes the ring-less shape, and the label truthfully reads `wall`.
        // Read after the mid-run rendezvous above, so the re-stamp has
        // landed, and while the run is LIVE (`live_run_manifest`: the
        // directory goes on exit). This is the one place the supervisor's
        // call site is observable, so it is what kills a call site that hands
        // the classifier `--record`, and what kills a default that resolved
        // the wrong mode.
        let run_json = live_run_manifest(&home);
        assert_eq!(
            run_json["gating"],
            serde_json::json!(want_gating),
            "run.json must name the gating clock the execution mode implies (env={env:?}): \
             {run_json}"
        );

        // ------------------------------------------------------------ leg 2
        // CAPTURE, through the operator's own verb.
        let mut flash = ChildGuard::single_process(
            Command::new(env!("CARGO_BIN_EXE_cerulion"))
                .args(["flashback", "--note", "one-rank free-run probe"])
                .current_dir(root)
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
        assert!(
            flash_status.success(),
            "a `graph run` holds a rolling window under either execution mode, so `cerulion \
             flashback` must capture: {flash_status:?}\nstdout:\n{}\nstderr:\n{}\nrun log:\n{}",
            read_file(&root.join("flash.stdout")),
            read_file(&root.join("flash.stderr")),
            read_file(&stderr_path)
        );
        let captures = mcaps(&flashbacks);
        assert_eq!(
            captures.len(),
            1,
            "exactly one capture in this run's own directory, got {captures:?}"
        );
        let capture = captures[0].clone();
        stop_run(&mut run, &stderr_path);

        // ----------------------------------------------- the loss-free gate
        let loss = capture_loss_indicators(&capture, &prefix).unwrap_or_else(|| {
            panic!("a finalized capture carries `{CAPTURE_RECORDER_HEALTH_ATTACHMENT}`")
        });
        if !loss.is_empty() {
            last_retry = format!(
                "attempt {attempt}: the recorder does not report a LOSS-FREE capture of this \
                 run's topics ({}), so the re-execution could reproduce frames the capture \
                 does not hold",
                loss.join("; ")
            );
            eprintln!("{last_retry}");
            continue;
        }

        // ------------------------------------------- the oracle, then the CLAIM
        let foreign = assert_the_capture_accounts_for_every_topic_it_holds(&capture, &prefix);
        // The helper asserts each graph topic carries frames, so a total here
        // would restate what it already refused to return without.
        assert_frames_match_the_fixture_oracle(
            &capture,
            &prefix,
            &format!("the {want_coordination} capture"),
            stamp_rule_for(want_gating),
        );

        let reader = cerulion_bag::BagReader::open(&capture).expect("open the capture");
        let recorder: serde_json::Value = serde_json::from_slice(
            &reader
                .attachment("__cerulion/recorder.json")
                .expect("read the recorder identity")
                .expect("a capture carries the recorder identity")
                .data,
        )
        .expect("the recorder identity is valid JSON");
        assert_eq!(
            recorder["coordination"],
            serde_json::json!(want_coordination),
            "the capture must stamp the coordination the execution mode implies (env={env:?}); \
             a wrong stamp means the resolver chose the other mode: {recorder}"
        );
        // …and the TRACE FORMAT, which decides the gate's rule. A replay reads
        // this key once and arms every stage under the rule it implies: from 7
        // the recorder wrote a record at every gated consult, so a consult the
        // plan holds no position for is a schedule divergence; below 7 it is a
        // counted number. From 8 every read also names the writer and sequence
        // of each frame it served, so `--verify` feeds each read its recorded
        // frames; below 8 the replay is labelled best effort. From 9 a read
        // that popped several frames names each of them. A capture that
        // lost or mis-stamped the key would therefore replay this whole fixture
        // under the counted rule and still reach exit 0 with `status:
        // enforced`, which is why the stamp is asserted here rather than
        // inferred from the verdict. The pin is the engine's own constant, the
        // newest format this build writes and reads.
        assert_eq!(
            recorder["trace_format"],
            serde_json::json!(cerulion_cli_engine::replay_engine::SUPPORTED_TRACE_FORMAT),
            "the capture must stamp the format this build writes, or the gate below runs \
             under a rule this capture does not describe: {recorder}"
        );
        let first = first_rank0_boundary_step(&capture)
            .expect("a capture with a trace carries a rank-0 STEP_BOUNDARY");
        if first == 0 {
            // No checkpoint was selected, so the capture begins FROM START and
            // would not exercise the admission. A capture this early embeds
            // the run's step-0 checkpoint whenever one was taken and its trace
            // then begins at step 1, so this is rare; it is retried like the
            // loss gate above, because nothing about the code under test made
            // it come out that way.
            last_retry = format!(
                "attempt {attempt}: the capture's first rank-0 STEP_BOUNDARY is step 0, so it \
                 begins FROM START and `plan_restore` would answer `FromStart`; the mid-run \
                 resume under test is never reached"
            );
            eprintln!("{last_retry}");
            continue;
        }
        let manifest: serde_json::Value = serde_json::from_slice(
            &reader
                .attachment("__cerulion/flashback.json")
                .expect("read the capture manifest")
                .expect("a capture carries its own manifest")
                .data,
        )
        .expect("the capture manifest is valid JSON");
        if let Some(reason) = frames_begin_late(&manifest, &prefix) {
            frames_not_held += 1;
            last_retry = format!(
                "attempt {attempt}: the capture judge refused the capture with the \
                 frames-begin-late reason, the window recorder's startup race: {reason}"
            );
            eprintln!("{last_retry}");
            continue;
        }
        assert_eq!(
            manifest["anchor"]["resimmable"],
            serde_json::json!(true),
            "the capture judge's claim, which the resim below must honour: {manifest}"
        );
        let mut checkpoints = saved_checkpoint::read(&reader, &manifest);
        assert_eq!(checkpoints.len(), 1, "the capture has one saved worker");
        let saved = checkpoints
            .remove(&0)
            .expect("rank 0 has a saved checkpoint");
        eprintln!(
            "one-rank capture: {frames_not_held} capture(s) discarded as frames-not-held before \
             an accepted one"
        );
        drop(reader);

        // ------------------------------------------------------------ leg 3
        // RESIM with the VERDICT, twice: exit 0 and ONE report.
        let report_a = root.join("resim_a.json");
        let report_b = root.join("resim_b.json");
        let (code, resim_err) = resim(
            root,
            &capture,
            &["--verify", "--report", report_a.to_str().unwrap()],
            "resim_a",
        );
        assert_eq!(
            code,
            Some(0),
            "THE RESUME: a one-rank capture beginning mid-run (first rank-0 boundary \
             {first}, coordination {want_coordination}) must resume and verify byte-exact. \
             Exit 2 naming `coordination: free_run` is the refusal of every free-run mid-run \
             bag itself; exit 1 is a frame the re-execution produced that the capture does \
             not hold (foreign topics: {foreign:?}).\nstderr:\n{resim_err}"
        );
        assert!(
            executed_steps(&resim_err) > 0,
            "the resim must actually re-execute the capture's suffix:\n{resim_err}"
        );
        let (code_b, resim_err_b) = resim(
            root,
            &capture,
            &["--verify", "--report", report_b.to_str().unwrap()],
            "resim_b",
        );
        assert_eq!(
            code_b,
            Some(0),
            "the second resim of the same capture:\n{resim_err_b}"
        );
        let report_json = read_file(&report_a);
        assert_eq!(
            report_json,
            read_file(&report_b),
            "two resims of one capture must produce ONE report"
        );
        let report: serde_json::Value =
            serde_json::from_str(&report_json).expect("the report is valid JSON");
        assert_eq!(report["passed"], serde_json::json!(true), "{report}");
        // `passed` is a claim about the comparisons that RAN. A report that
        // compared nothing passes too, so exit 0 says nothing until this does.
        //
        // EXACTLY the fixture's two graph outputs, not "at least one": the
        // graph publishes `ticker/cmd` and `relay/cmd` on every step, so a
        // verify that silently left one of them out would still report a
        // positive count and still pass. The perturbed leg below only
        // exercises the ticker, so nothing else in this arm would notice a
        // relay comparison that never happened.
        assert_eq!(
            report["topics_checked"],
            serde_json::json!(2),
            "the verify must have COMPARED both graph topics; `passed` over a partial \
             comparison is the tautology this arm exists to avoid: {report}"
        );
        assert_eq!(
            report["coordination"]["mode"],
            serde_json::json!(want_coordination),
            "the contract applied is the one the capture stamped: {report}"
        );
        // THE GATE, stated positively. The fixture's relay consumes the ticker's
        // topic and both nodes sit in one process group, so a FREE-RUN capture
        // carries a graph-produced edge inside one rank and the read gate is armed
        // on it: the relay's drain of a ticker frame happens at the step the
        // recording drained it, not at whichever step this host's timing offers.
        // That is what makes legs 3 and 4 deterministic rather than lucky, so the
        // arm asserts the arming rather than inferring it from its own exit 0,
        // which a binary that never armed the gate reaches identically.
        assert_eq!(
            report["read_log_enforcement"]["status"],
            serde_json::json!(want_enforcement),
            "the enforcement the coordination implies: {report}"
        );
        if want_enforcement == "enforced" {
            let admitted = report["read_log_enforcement"]["frames_admitted"]
                .as_u64()
                .expect("an enforced replay reports the frames its gates admitted");
            assert!(
                admitted > 0,
                "an armed gate that admitted NOTHING gated nothing: {report}"
            );
            // …and no consult over-ran its plan. The count is serialized only
            // when nonzero, and on a bag stamped 7 or later (asserted above) it is
            // structurally zero: the rule that counts it is the one a format 1
            // to 6 recording selects, and under this capture's rule the same
            // consult would be the exit-6 divergence instead. So the absence is
            // the witness that the gate ran under the capture's own format.
            assert!(
                report["read_log_enforcement"]
                    .get("unplanned_consults")
                    .is_none(),
                "a format 7 capture's gate reports no over-run count: {report}"
            );
        }
        assert_eq!(
            report["resume"]["first_replay_step"],
            serde_json::json!(first),
            "the resume begins at the capture's first recorded boundary: {report}"
        );
        let mut reported: saved_checkpoint::Checkpoint =
            serde_json::from_value(report["resume"].clone())
                .expect("the resume reports a checkpoint");
        reported.nodes.sort_unstable();
        assert_eq!(reported, saved, "rank 0 must restore its saved checkpoint");

        // ------------------------------------------------------------ leg 4
        // The ANTI-TAUTOLOGY: the same capture against a candidate whose ONE
        // constant changed is a data violation naming the ticker's topic.
        std::fs::copy(
            fixture_cdylib(PERTURBED_FIXTURE),
            root.join("target/debug").join(dylib_file("ticker")),
        )
        .expect("overwrite the ticker cdylib with the perturbed twin");
        let (code_p, resim_err_p) = resim(root, &capture, &["--verify"], "resim_perturbed");
        let resim_err_p = strip_ansi(&resim_err_p);
        assert_eq!(
            code_p,
            Some(1),
            "the SAME capture against a perturbed candidate must exit 1 (a data violation, \
             never 2 and never 6):\n{resim_err_p}"
        );
        let ticker_topic = format!("/{prefix}/ticker/cmd");
        assert!(
            resim_err_p.contains("FRAME-CONTENT DIVERGENCE") && resim_err_p.contains(&ticker_topic),
            "the verdict names the data-divergence class and the ticker's topic:\n{resim_err_p}"
        );
        // The exit-1 against exit-6 boundary: a changed CONSTANT is a data
        // divergence, and the read gate holds the relay's drain at the recorded
        // step whatever the ticker publishes, so no edge read moved. A candidate
        // that reported this as a schedule divergence would take exit 6 and blame
        // the wrong half of the recording.
        assert!(
            !resim_err_p.contains("EDGE-READ DIVERGENCE"),
            "a data divergence must never be reported as a schedule one:\n{resim_err_p}"
        );
        return;
    }
    panic!(
        "could not obtain a LOSS-FREE, MID-RUN capture whose frames the capture holds in \
         {CLEAN_CAPTURE_ATTEMPTS} attempts ({frames_not_held} refused as frames-not-held); \
         REFUSING to weaken the `--verify` exit-0 oracle. Last: {last_retry}"
    );
}

/// Arm 6: the explicit `free_run` spelling.
#[test]
#[serial]
fn a_free_run_one_rank_capture_resims_and_verifies_byte_exact_and_catches_a_changed_constant() {
    one_rank_capture_resims_and_verifies_under(
        "plainfr",
        &[("CERULION_EXECUTION_MODE", "free_run")],
        "free_run",
        "recorded_wall",
        "enforced",
    );
}

/// Arm 7: the DEFAULT. Nothing exported, and the loop must read exactly as
/// arm 6 does: free-run is the default for a multi-process run, so the stamp
/// is `free_run` and the label `recorded_wall`. A default that resolved
/// lockstep fails at the label, before any capture is taken.
#[test]
#[serial]
fn a_default_one_rank_capture_free_runs_and_resims_and_verifies_byte_exact() {
    one_rank_capture_resims_and_verifies_under(
        "plaindef",
        &[],
        "free_run",
        "recorded_wall",
        "enforced",
    );
}

/// Arm 8: the `lockstep` OPT-OUT, arm 7's positive control. The same loop
/// reads the other answer at both witnesses (`lockstep`, `quantum`), and the
/// mid-run resume is the ordinary lockstep one.
#[test]
#[serial]
fn a_lockstep_opt_out_one_rank_capture_stamps_lockstep_and_resims_and_verifies_byte_exact() {
    one_rank_capture_resims_and_verifies_under(
        "plainls",
        &[("CERULION_EXECUTION_MODE", "lockstep")],
        "lockstep",
        "quantum",
        "lockstep",
    );
}

// ===========================================================================
// Checkpoint window heads (arms 9 and 10)
// ===========================================================================

/// How far back the window-head runs hold their rolling window, in ms. Each
/// run is older than this when its first capture is taken, so no capture holds
/// the run's first reads or their writer annotations.
const WINDOW_HEAD_WINDOW_MS: u64 = 3_000;
/// Arm 9's anchor cadence, in ms.
const WINDOW_HEAD_CADENCE_MS: u64 = 1_000;
/// Arm 10's short anchor cadence, in ms: five ticker periods, so a capture's
/// trace holds a window head every five steps.
const WINDOW_HEAD_SHORT_CADENCE_MS: u64 = 250;
/// Arm 9's cadence in ticker steps, one step per period.
const WINDOW_HEAD_CADENCE_STEPS: u64 = WINDOW_HEAD_CADENCE_MS * NS_PER_MS / FIXTURE_PERIOD_NS;
/// Ticker frames each run publishes before its first capture, one per period:
/// the run is then the window plus two of arm 9's cadences old.
const WINDOW_HEAD_RUN_FRAMES: usize =
    ((WINDOW_HEAD_WINDOW_MS + 2 * WINDOW_HEAD_CADENCE_MS) * NS_PER_MS / FIXTURE_PERIOD_NS) as usize;
/// The fewest window heads arm 10 measures at [`WINDOW_HEAD_SHORT_CADENCE_MS`],
/// summed over the captures it takes off one run and over their stages.
const WINDOW_HEAD_FLOOR: usize = 10;
/// The most captures arm 10 takes off one run to reach its floor.
///
/// One capture holds few window heads whatever its window and cadence. It
/// closes the post window (`DEFAULT_FLASHBACK_POST_WINDOW_MS`, 15 s) after its
/// trigger and resumes from the oldest checkpoint the recorder's anchor
/// retention still holds then. Once a checkpoint has been measured that
/// retention's byte ceiling is `FLASHBACK_ANCHOR_GENERATIONS_TARGET` (3) times
/// the largest one, and it evicts the oldest whole checkpoint even while a
/// capture wants it, so a capture whose window and post window span more than
/// three cadences resumes from one of its last three. Its trace begins at the
/// window head after that checkpoint and holds one head per later checkpoint,
/// the newest one's possibly past the trace's end. So each capture holds at
/// least one head and at most three, and the floor is reached within as many
/// captures as the floor.
const WINDOW_HEAD_MAX_CAPTURES: usize = WINDOW_HEAD_FLOOR;

/// A capture of a one-rank free-run `graph run` whose rolling window is shorter
/// than the run's age, and the workspace it was taken in.
struct WindowHeadCapture {
    /// The workspace's tempdir, removed with the capture.
    _tmp: tempfile::TempDir,
    root: PathBuf,
    capture: PathBuf,
    prefix: String,
    /// The capture's first rank-0 STEP_BOUNDARY record.
    first: TraceRingRecord,
    /// The capture's `__cerulion/flashback.json`.
    manifest: serde_json::Value,
}

/// A one-rank free-run `graph run` whose rolling window is shorter than its
/// age, held for window-head captures, and the workspace it runs in.
struct WindowHeadRun {
    /// The workspace's tempdir, removed with the run's captures.
    tmp: tempfile::TempDir,
    root: PathBuf,
    home: PathBuf,
    flashbacks: PathBuf,
    prefix: String,
    run: RunGuard,
    stderr_path: PathBuf,
    /// Every capture in the run's directory, the ones a gate set aside
    /// included, so each new capture is told apart from them.
    seen: Vec<PathBuf>,
}

/// A capture off a [`WindowHeadRun`] that passed the gates arms 6 to 8 retry on.
struct WindowHeadTaken {
    capture: PathBuf,
    /// The capture's first rank-0 STEP_BOUNDARY record.
    first: TraceRingRecord,
    /// The capture's `__cerulion/flashback.json`.
    manifest: serde_json::Value,
}

/// The capture's `__cerulion/recorder.json`.
fn capture_recorder_json(bag: &Path) -> serde_json::Value {
    let reader = cerulion_bag::BagReader::open(bag).expect("open the capture");
    let att = reader
        .attachment("__cerulion/recorder.json")
        .expect("read the recorder identity")
        .expect("a capture carries the recorder identity");
    serde_json::from_slice(&att.data).expect("the recorder identity is valid JSON")
}

/// Run the plain graph under free run with the rolling window shortened to
/// [`WINDOW_HEAD_WINDOW_MS`] and a checkpoint every `cadence_ms`, and wait until
/// it has published [`WINDOW_HEAD_RUN_FRAMES`] ticker frames.
fn start_window_head_run(stem: &str, cadence_ms: u64) -> WindowHeadRun {
    let window = WINDOW_HEAD_WINDOW_MS.to_string();
    let cadence = cadence_ms.to_string();
    let env = [
        ("CERULION_EXECUTION_MODE", "free_run"),
        ("CERULION_FLASHBACK_WINDOW_MS", window.as_str()),
        ("CERULION_FLASHBACK_CADENCE_MS", cadence.as_str()),
    ];
    let tmp = tempfile::tempdir().expect("tempdir");
    let root = tmp.path().to_path_buf();
    let prefix = unique_prefix(stem);
    build_workspace(&root, &prefix);
    let home = root.join("home");
    let flashbacks = root.join("flashbacks");
    std::fs::create_dir_all(&home).unwrap();
    std::fs::create_dir_all(&flashbacks).unwrap();
    let (mut run, stderr_path) = spawn_run(&root, &home, &flashbacks, &[], &env);
    wait_for_log_line(&mut run.0, &stderr_path, WINDOW_HELD);
    await_the_worker_has_published(&format!("/{prefix}/ticker/cmd"), WINDOW_HEAD_RUN_FRAMES);
    WindowHeadRun {
        tmp,
        root,
        home,
        flashbacks,
        prefix,
        run,
        stderr_path,
        seen: Vec::new(),
    }
}

/// Capture `wh`'s run through `cerulion flashback`, its output files numbered
/// `n`, and judge the capture on the gates arms 6 to 8 retry on: `Err` names
/// the gate that set it aside (a capture the recorder does not report
/// loss-free, one that begins at step 0, the frames-begin-late refusal).
fn take_window_head_capture(wh: &mut WindowHeadRun, n: usize) -> Result<WindowHeadTaken, String> {
    let out = wh.root.join(format!("flash{n}.stdout"));
    let err = wh.root.join(format!("flash{n}.stderr"));
    let mut flash = ChildGuard::single_process(
        Command::new(env!("CARGO_BIN_EXE_cerulion"))
            .args(["flashback", "--note", "window-head probe"])
            .current_dir(&wh.root)
            .env_remove("CARGO_TARGET_DIR")
            .env("CERULION_NETWORK", "off")
            .env("CERULION_HOME", &wh.home)
            .env("CERULION_FLASHBACK_DIR", &wh.flashbacks)
            .stdout(Stdio::from(std::fs::File::create(&out).unwrap()))
            .stderr(Stdio::from(std::fs::File::create(&err).unwrap()))
            .spawn()
            .expect("spawn cerulion flashback"),
    );
    let flash_status = flash
        .wait_bounded(CAPTURE_COMPLETES)
        .unwrap_or_else(|| panic!("`cerulion flashback` never returned"));
    assert!(
        flash_status.success(),
        "`cerulion flashback` must capture: {flash_status:?}\nstdout:\n{}\nstderr:\n{}\n\
         run log:\n{}",
        read_file(&out),
        read_file(&err),
        read_file(&wh.stderr_path)
    );
    let fresh: Vec<PathBuf> = mcaps(&wh.flashbacks)
        .into_iter()
        .filter(|p| !wh.seen.contains(p))
        .collect();
    assert_eq!(
        fresh.len(),
        1,
        "exactly one new capture in this run's own directory, got {fresh:?} beside {:?}",
        wh.seen
    );
    let capture = fresh[0].clone();
    wh.seen.push(capture.clone());

    let loss = capture_loss_indicators(&capture, &wh.prefix).unwrap_or_else(|| {
        panic!("a finalized capture carries `{CAPTURE_RECORDER_HEALTH_ATTACHMENT}`")
    });
    if !loss.is_empty() {
        return Err(format!(
            "the recorder does not report a loss-free capture ({})",
            loss.join("; ")
        ));
    }
    let first = first_rank0_boundary(&capture)
        .expect("a capture with a trace carries a rank-0 STEP_BOUNDARY");
    if first.step == 0 {
        return Err(
            "the capture's first rank-0 STEP_BOUNDARY is step 0, so it begins from start \
             and holds the run's first reads"
                .to_string(),
        );
    }
    let reader = cerulion_bag::BagReader::open(&capture).expect("open the capture");
    let manifest: serde_json::Value = serde_json::from_slice(
        &reader
            .attachment("__cerulion/flashback.json")
            .expect("read the capture manifest")
            .expect("a capture carries its own manifest")
            .data,
    )
    .expect("the capture manifest is valid JSON");
    drop(reader);
    if let Some(reason) = frames_begin_late(&manifest, &wh.prefix) {
        return Err(format!("frames-begin-late refusal: {reason}"));
    }
    assert_eq!(
        manifest["anchor"]["resimmable"],
        serde_json::json!(true),
        "the capture judge's claim, which the resim must honour: {manifest}"
    );
    Ok(WindowHeadTaken {
        capture,
        first,
        manifest,
    })
}

/// [`start_window_head_run`] and one [`take_window_head_capture`], the run
/// stopped once the capture is written. A capture a gate sets aside is taken
/// again off a fresh run, and refused after [`CLEAN_CAPTURE_ATTEMPTS`].
fn window_head_capture(stem: &str, cadence_ms: u64) -> WindowHeadCapture {
    let mut last_retry = String::new();
    for attempt in 1..=CLEAN_CAPTURE_ATTEMPTS {
        let mut wh = start_window_head_run(stem, cadence_ms);
        let taken = take_window_head_capture(&mut wh, 1);
        stop_run(&mut wh.run, &wh.stderr_path);
        match taken {
            Ok(taken) => {
                return WindowHeadCapture {
                    _tmp: wh.tmp,
                    root: wh.root,
                    capture: taken.capture,
                    prefix: wh.prefix,
                    first: taken.first,
                    manifest: taken.manifest,
                };
            }
            Err(reason) => {
                last_retry = format!("attempt {attempt}: {reason}");
                eprintln!("{last_retry}");
            }
        }
    }
    panic!(
        "could not obtain a loss-free mid-run capture in {CLEAN_CAPTURE_ATTEMPTS} attempts; \
         refusing to weaken the window-head oracle. Last: {last_retry}"
    );
}

/// Arm 9: a one-rank free-run capture whose rolling window starts after the
/// run's first reads. The window is [`WINDOW_HEAD_WINDOW_MS`] and the run is
/// older than that at the trigger, so the capture holds no read that opened a
/// writer run at the run's start. The capture resumes from the oldest
/// checkpoint the recorder still holds when it closes (see
/// [`WINDOW_HEAD_MAX_CAPTURES`]) and begins at the step after it, the head of
/// that checkpoint's window, whose rank-0 boundary carries bit 0, and every
/// read site named its writer again at its first read in that window. So
/// `--verify` feeds every read by read identity (the
/// report's `read_identity` is `fed`), passes over both graph topics and exits
/// 0, twice with one report; the perturbed ticker is a data divergence naming
/// its topic, exit 1.
#[test]
#[serial]
fn a_one_rank_capture_whose_window_starts_after_the_first_reads_verifies_by_read_identity() {
    let wh = window_head_capture("plainwh", WINDOW_HEAD_CADENCE_MS);
    let recorder = capture_recorder_json(&wh.capture);
    assert_eq!(
        recorder["coordination"],
        serde_json::json!("free_run"),
        "{recorder}"
    );
    assert_eq!(
        recorder["trace_format"],
        serde_json::json!(13),
        "the capture stamps trace format 13, whose recorder names the writer at every \
         checkpoint window (format 11 on): {recorder}"
    );
    assert_eq!(
        wh.first.global_level & STEP_BOUNDARY_FLAG_RUNS_REOPENED,
        STEP_BOUNDARY_FLAG_RUNS_REOPENED,
        "the capture begins at a checkpoint window head, so its first rank-0 boundary \
         carries bit 0: {:?}",
        wh.first
    );

    let report_a = wh.root.join("resim_a.json");
    let report_b = wh.root.join("resim_b.json");
    let (code, resim_err) = resim(
        &wh.root,
        &wh.capture,
        &["--verify", "--report", report_a.to_str().unwrap()],
        "resim_a",
    );
    assert_eq!(
        code,
        Some(0),
        "a capture that begins at a window head verifies by read identity (first rank-0 \
         boundary {}). Exit 2 naming `read_identity_absent` is a read that continues a \
         writer run the capture does not hold.\nstderr:\n{resim_err}",
        wh.first.step
    );
    assert!(
        executed_steps(&resim_err) > 0,
        "the resim must re-execute the capture's suffix:\n{resim_err}"
    );
    let (code_b, resim_err_b) = resim(
        &wh.root,
        &wh.capture,
        &["--verify", "--report", report_b.to_str().unwrap()],
        "resim_b",
    );
    assert_eq!(code_b, Some(0), "the second resim:\n{resim_err_b}");
    let report_json = read_file(&report_a);
    assert_eq!(
        report_json,
        read_file(&report_b),
        "two resims of one capture must produce ONE report"
    );
    let report: serde_json::Value =
        serde_json::from_str(&report_json).expect("the report is valid JSON");
    assert_eq!(report["passed"], serde_json::json!(true), "{report}");
    assert_eq!(
        report["topics_checked"],
        serde_json::json!(2),
        "both graph topics compared: {report}"
    );
    let identity = &report["read_identity"];
    assert_eq!(identity["mode"], serde_json::json!("fed"), "{report}");
    let reads = identity["reads"].as_u64().expect("fed reads are counted");
    let frames = identity["frames"].as_u64().expect("fed frames are counted");
    assert!(
        reads > 0 && frames >= reads,
        "the relay's reads were fed their recorded frames: {identity}"
    );
    assert_eq!(
        report["resume"]["first_replay_step"],
        serde_json::json!(wh.first.step),
        "the resume begins at the capture's first boundary: {report}"
    );
    // The shortened window took effect: the capture states the span it held.
    assert_eq!(
        wh.manifest["window_span_ms"],
        serde_json::json!(WINDOW_HEAD_WINDOW_MS),
        "the capture holds the shortened window: {}",
        wh.manifest
    );
    // The window is shorter than the post window, so the capture's deadline
    // clamps to its floor, the window's start, and the anchor is the OLDEST
    // checkpoint at or after that floor that the recorder still holds when the
    // capture closes: a few cadences before the close, which is the post window
    // after the trigger (see `WINDOW_HEAD_MAX_CAPTURES`). The bound checked is
    // one cadence into the run, so the capture resumes mid-run.
    let anchor = report["resume"]["anchor_step"]
        .as_u64()
        .expect("a resumed report names its anchor step");
    assert!(
        anchor >= WINDOW_HEAD_CADENCE_STEPS,
        "the capture anchors at least one cadence ({WINDOW_HEAD_CADENCE_STEPS} steps) into \
         the run, so its window holds none of the run's first reads: anchor step {anchor}"
    );

    std::fs::copy(
        fixture_cdylib(PERTURBED_FIXTURE),
        wh.root.join("target/debug").join(dylib_file("ticker")),
    )
    .expect("overwrite the ticker cdylib with the perturbed twin");
    let (code_p, resim_err_p) = resim(&wh.root, &wh.capture, &["--verify"], "resim_perturbed");
    let resim_err_p = strip_ansi(&resim_err_p);
    assert_eq!(
        code_p,
        Some(1),
        "the perturbed candidate is a data violation:\n{resim_err_p}"
    );
    let ticker_topic = format!("/{}/ticker/cmd", wh.prefix);
    assert!(
        resim_err_p.contains("FRAME-CONTENT DIVERGENCE") && resim_err_p.contains(&ticker_topic),
        "the verdict names the data-divergence class and the ticker's topic:\n{resim_err_p}"
    );
}

/// Arm 10: the window-head count. Captures off one run at arm 9's cadence and
/// at [`WINDOW_HEAD_SHORT_CADENCE_MS`], and for each, every read stage's records
/// at the step each window's reopened runs open at (`window_head_occupancy`)
/// against the rim its rank manifest states. One capture holds few window
/// heads (see [`WINDOW_HEAD_MAX_CAPTURES`]), so the short cadence takes
/// captures off its run until their heads reach [`WINDOW_HEAD_FLOOR`], and arm
/// 9's cadence takes one. It is a measurement of this graph, not a check of
/// the two per-window limits: each stage here reads about one frame a step,
/// far below its rim, so neither a writer switch dropped at the rim nor a
/// batch pushed past it can happen on it. The `cerulion_core` tests
/// `a_reopen_window_holds_both_openings_inside_the_writer_run_reserve`,
/// `a_writer_switch_in_a_reopen_window_is_refused_as_one_pair` and
/// `a_batch_at_a_reopen_window_stages_no_frames_when_only_the_openings_push_it_past_the_rim`
/// pin those limits. What the arm asserts: every capture begins at a window
/// head and measures at least that head's window, the short cadence reaches its
/// floor within [`WINDOW_HEAD_MAX_CAPTURES`] captures, no stage staged an
/// overflow marker in a window's opening step or filled its rim there, and a
/// `--verify` of every capture exits 0 with neither `read_log_record_dropped`
/// nor `read_identity_batch_unattributed`. Each stage of each capture prints
/// one `WINDOW_HEADS` line, prefixed with the arm's `cadence_ms`, its floor and
/// the capture's number, with its rim, its fullest opening step, the windows
/// measured and the overflow markers in them (`truncated=`).
#[test]
#[serial]
fn the_window_heads_of_the_plain_run_graph_stay_clear_of_its_stage_rims() {
    for (stem, cadence_ms, floor) in [
        ("plainwhb", WINDOW_HEAD_CADENCE_MS, 1),
        ("plainwhs", WINDOW_HEAD_SHORT_CADENCE_MS, WINDOW_HEAD_FLOOR),
    ] {
        let mut wh = start_window_head_run(stem, cadence_ms);
        let mut captures = Vec::new();
        let mut heads = 0usize;
        let mut set_aside = 0usize;
        while heads < floor && captures.len() < WINDOW_HEAD_MAX_CAPTURES {
            let n = captures.len() + set_aside + 1;
            let taken = match take_window_head_capture(&mut wh, n) {
                Ok(taken) => taken,
                Err(reason) => {
                    set_aside += 1;
                    eprintln!("cadence {cadence_ms} ms, capture {n}: {reason}");
                    assert!(
                        set_aside < CLEAN_CAPTURE_ATTEMPTS,
                        "cadence {cadence_ms} ms: {set_aside} captures set aside, the last at \
                         capture {n}: {reason}; refusing to weaken the window-head oracle"
                    );
                    continue;
                }
            };
            assert_eq!(
                taken.first.global_level & STEP_BOUNDARY_FLAG_RUNS_REOPENED,
                STEP_BOUNDARY_FLAG_RUNS_REOPENED,
                "cadence {cadence_ms} ms, capture {n}: a capture begins at a window head, so \
                 its first rank-0 boundary carries bit 0: {:?}",
                taken.first
            );
            let stages = window_head_occupancy(&taken.capture);
            for stage in &stages {
                println!(
                    "cadence_ms={cadence_ms} floor={floor} capture={n} {}",
                    stage.line()
                );
            }
            let measured: usize = stages.iter().map(|s| s.windows).sum();
            assert!(
                measured >= 1,
                "cadence {cadence_ms} ms, capture {n}: the capture begins at a window head, so \
                 it measures at least that head's window: {stages:?}"
            );
            heads += measured;
            captures.push((n, taken.capture, stages));
        }
        stop_run(&mut wh.run, &wh.stderr_path);
        assert!(
            heads >= floor,
            "cadence {cadence_ms} ms: {heads} window head(s) over {} capture(s), fewer than \
             {floor}",
            captures.len()
        );
        for (n, capture, stages) in &captures {
            for stage in stages {
                assert_eq!(
                    stage.truncated, 0,
                    "cadence {cadence_ms} ms, capture {n}: a window dropped records at its rim \
                     where it opened: {stage:?}"
                );
                assert!(
                    stage.max_occupancy < stage.rim as usize,
                    "cadence {cadence_ms} ms, capture {n}: a window filled its stage to the rim \
                     where it opened: {stage:?}"
                );
            }
            let (code, resim_err) = resim(
                &wh.root,
                capture,
                &["--verify"],
                &format!("resim_heads_{n}"),
            );
            for cause in [
                "read_log_record_dropped",
                "read_identity_batch_unattributed",
            ] {
                assert!(
                    !resim_err.contains(cause),
                    "cadence {cadence_ms} ms, capture {n}: the verify refused with \
                     {cause}:\n{resim_err}"
                );
            }
            assert_eq!(
                code,
                Some(0),
                "cadence {cadence_ms} ms, capture {n}: the capture verifies:\n{resim_err}"
            );
        }
    }
}
