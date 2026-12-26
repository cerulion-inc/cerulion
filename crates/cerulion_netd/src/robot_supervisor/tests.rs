// SPDX-License-Identifier: AGPL-3.0-only
use super::*;
use crate::fresh_executable::install_script;

#[test]
fn parent_stop_budget_tracks_the_remote_daemons_deadline() {
    for value in [
        None,
        Some(""),
        Some(" "),
        Some("0"),
        Some("1"),
        Some("+1"),
        Some("30000"),
        Some(" invalid "),
        Some("18446744073709551616"),
    ] {
        assert_eq!(
            resolve_remoted_stop_grace(value),
            cerulion_remoted::shutdown::resolve_hard_exit(value)
                .saturating_add(Duration::from_millis(500))
        );
    }
}

/// The shortest of up to three runs of `take`; the first one under `limit` ends it.
/// A machine that pauses for seconds makes one run late. A slow product makes all late.
fn fastest(limit: Duration, mut take: impl FnMut() -> Duration) -> Duration {
    let mut best = take();
    for _ in 1..3 {
        if best < limit {
            break;
        }
        best = best.min(take());
    }
    best
}

#[test]
fn remote_owner_waits_for_sigterm_cleanup_and_escalates_only_after_its_deadline() {
    use std::os::unix::process::CommandExt;
    let dir = tempfile::tempdir().unwrap();
    let marker = dir.path().join("stopped");
    let ready = dir.path().join("ready");
    let prompt = Duration::from_secs(3);
    let stopped_in = fastest(prompt, || {
        let _ = std::fs::remove_file(&marker);
        let _ = std::fs::remove_file(&ready);
        let child = Command::new("sh").arg("-c").arg("trap 'printf stopped > \"$1\"; exit 0' TERM; printf ready > \"$2\"; while :; do sleep 0.1; done").arg("stop-fixture").arg(&marker).arg(&ready).process_group(0).spawn().unwrap();
        // The child exits at the signal, so only a late signal spends this grace.
        let owner = OwnedRemoted(OwnedChild(child), Duration::from_secs(30));
        let deadline = Instant::now() + Duration::from_secs(30);
        while !ready.exists() {
            assert!(Instant::now() < deadline);
            std::thread::sleep(POLL_INTERVAL);
        }
        let stopping = Instant::now();
        drop(owner);
        assert_eq!(std::fs::read(&marker).unwrap(), b"stopped");
        stopping.elapsed()
    });
    assert!(stopped_in < prompt, "the signal was late: {stopped_in:?}");
    std::fs::remove_file(&ready).unwrap();
    let child = Command::new("sh")
        .arg("-c")
        .arg("trap '' TERM; printf ready > \"$1\"; exec sleep 30")
        .arg("stop-fixture")
        .arg(&ready)
        .process_group(0)
        .spawn()
        .unwrap();
    let pid = child.id();
    let owner = OwnedRemoted(OwnedChild(child), Duration::from_millis(100));
    let deadline = Instant::now() + Duration::from_secs(30);
    while !ready.exists() {
        assert!(Instant::now() < deadline);
        std::thread::sleep(POLL_INTERVAL);
    }
    let stopping = Instant::now();
    drop(owner);
    assert!(stopping.elapsed() >= Duration::from_millis(100));
    assert!(!Command::new("kill")
        .args(["-0", &pid.to_string()])
        .stderr(Stdio::null())
        .status()
        .unwrap()
        .success());
}

#[test]
#[tracing_test::traced_test]
fn signal_errors_stay_inside_the_stop_deadline_and_invalid_ids_never_signal_groups() {
    for pid in [0, u32::MAX] {
        assert_eq!(
            send_sigterm(pid).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
    }
    for kind in [io::ErrorKind::PermissionDenied, io::ErrorKind::NotFound] {
        let mut child = OwnedChild(Command::new("sleep").arg("30").spawn().unwrap());
        let pid = child.0.id();
        let started = Instant::now();
        stop_remoted(&mut child, Duration::from_millis(100), |signalled| {
            assert_eq!(signalled, pid);
            Err(io::Error::from(kind))
        });
        assert!(started.elapsed() >= Duration::from_millis(100));
        assert!(child.0.try_wait().unwrap().is_none());
        drop(child);
        assert!(!Command::new("kill")
            .args(["-0", &pid.to_string()])
            .stderr(Stdio::null())
            .status()
            .unwrap()
            .success());
    }
    assert!(logs_contain("could not signal the owned remote server"));
    assert!(logs_contain("exceeded its graceful stop deadline"));
}

#[test]
fn registration_worker_stderr_is_carried_in_the_reported_failure() {
    let mut command = Command::new("sh");
    command.args(["-c", "printf '%s\\n' 'the robot state directory must be owner-only; run `chmod 700 /state`' >&2; exit 1"]);
    let error = run_json::<Prepared>(
        command,
        "account registration",
        Instant::now() + Duration::from_secs(5),
        &AtomicBool::new(true),
    )
    .err()
    .expect("the worker must fail");
    assert!(
        error.ends_with(": the robot state directory must be owner-only; run `chmod 700 /state`"),
        "{error}"
    );
    assert!(!error.contains("see the child error above"));
    assert!(!error.contains('\n'));
}

#[test]
fn sibling_resolution_uses_the_executable_then_its_symlink_target() {
    let current = Path::new("/launcher/cerulion-netd");
    let canonical = Path::new("/release/cerulion-netd");
    assert_eq!(
        resolve_sibling("cerulion", current, Some(canonical), |path| path
            == Path::new("/release/cerulion"))
        .unwrap(),
        PathBuf::from("/release/cerulion")
    );
    assert_eq!(
        resolve_sibling("cerulion-remoted", current, Some(canonical), |_| true).unwrap(),
        PathBuf::from("/launcher/cerulion-remoted")
    );
    let missing = resolve_sibling("cerulion", current, Some(canonical), |_| false).unwrap_err();
    assert!(missing.contains("/launcher/cerulion"));
    assert!(missing.contains("/release/cerulion"));
}

fn prepared() -> Prepared {
    Prepared {
        version: 1,
        registration_bundle: PathBuf::from("/state/robot-registration.json"),
        robot_id: "11".repeat(32),
        endpoint_id: "22".repeat(32),
        owner_account: "33".repeat(32),
    }
}

#[test]
fn machine_results_require_supported_identity_fields_and_a_contained_bundle() {
    assert!(validate_prepared(&prepared(), Path::new("/state")).is_ok());
    for change in 0..6 {
        let mut result = prepared();
        match change {
            0 => result.version = 2,
            1 => result.endpoint_id = "zz".repeat(32),
            2 => result.robot_id.pop().map(|_| ()).unwrap(),
            3 => result.owner_account = "AA".repeat(32),
            4 => result.registration_bundle = PathBuf::from("/other/registration.json"),
            _ => result.registration_bundle = PathBuf::from("/state/../other/registration.json"),
        }
        assert!(
            validate_prepared(&result, Path::new("/state")).is_err(),
            "case {change}"
        );
    }
}

#[test]
fn cancellation_before_spawn_does_not_execute_a_child() {
    let running = AtomicBool::new(false);
    let error = run_json::<Prepared>(
        Command::new("a-command-that-does-not-exist"),
        "registration",
        Instant::now() + Duration::from_secs(1),
        &running,
    )
    .err()
    .unwrap();
    assert!(error.contains("cancelled"));
    assert!(!error.contains("No such file"));
}

// A real leaf process exercises kill/reap and pipe EOF. It emits no fabricated
// registration result; this proves lifecycle handling, not robot provisioning.
fn sleeping_child(pid_file: &Path) -> Command {
    let mut command = Command::new("/bin/sh");
    command
        .arg("-c")
        .arg(r#"printf '%s\n' "$$" > "$1"; exec /bin/sleep 60"#)
        .arg("supervisor-test")
        .arg(pid_file);
    command
}

fn assert_process_reaped(pid_file: &Path) {
    let pid = std::fs::read_to_string(pid_file).expect("child published its actual PID");
    let pid: u32 = pid.trim().parse().expect("numeric child PID");
    assert!(
        !Command::new("/bin/kill")
            .arg("-0")
            .arg(pid.to_string())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .unwrap()
            .success(),
        "owned child {pid} survived supervisor cleanup"
    );
}

#[test]
fn cancelling_a_running_child_kills_and_reaps_it_without_waiting_for_deadline() {
    let limit = Duration::from_secs(5);
    let took = fastest(limit, || {
        let temp = tempfile::tempdir().unwrap();
        let pid_file = temp.path().join("child.pid");
        let running = Arc::new(AtomicBool::new(true));
        let observed = Arc::clone(&running);
        let marker = pid_file.clone();
        let cancel = std::thread::spawn(move || {
            let deadline = Instant::now() + Duration::from_secs(30);
            let has_pid = || {
                std::fs::read_to_string(&marker)
                    .ok()
                    .is_some_and(|text| text.trim().parse::<u32>().is_ok())
            };
            while !has_pid() && Instant::now() < deadline {
                std::thread::sleep(Duration::from_millis(10));
            }
            let started = has_pid();
            observed.store(false, Ordering::SeqCst);
            started
        });
        let start = Instant::now();
        let result = run_json::<Prepared>(
            sleeping_child(&pid_file),
            "worker",
            start + Duration::from_secs(60),
            &running,
        );
        assert!(
            cancel.join().unwrap(),
            "cancellation must occur after actual spawn"
        );
        assert!(result.err().unwrap().contains("cancelled"));
        let took = start.elapsed();
        assert_process_reaped(&pid_file);
        took
    });
    assert!(
        took < limit,
        "the cancelled child was reaped after {took:?}"
    );
}

#[test]
fn a_running_child_past_the_deadline_is_killed_and_reaped() {
    let limit = Duration::from_secs(5);
    let took = fastest(limit, || {
        let temp = tempfile::tempdir().unwrap();
        let pid_file = temp.path().join("child.pid");
        let start = Instant::now();
        let result = run_json::<Prepared>(
            sleeping_child(&pid_file),
            "worker",
            start + Duration::from_secs(2),
            &AtomicBool::new(true),
        );
        let took = start.elapsed();
        assert!(result.err().unwrap().contains("deadline"));
        assert_process_reaped(&pid_file);
        took
    });
    assert!(took < limit, "the 2 s deadline was enforced after {took:?}");
}

#[test]
fn retry_delays_double_from_five_seconds_to_a_five_minute_cap_then_stop() {
    let secs: Vec<u64> = (1..=31)
        .map(|attempt| retry_delay(attempt).map_or(0, |d| d.as_secs()))
        .collect();
    let mut expected = vec![5, 10, 20, 40, 80, 160];
    expected.extend(std::iter::repeat_n(300, 23));
    expected.extend([0, 0]);
    assert_eq!(secs, expected);
}

#[test]
fn a_cleared_running_flag_ends_the_retry_wait_early() {
    let running = AtomicBool::new(false);
    let started = Instant::now();
    assert!(!wait_while_running(&running, Duration::from_secs(60)));
    assert!(started.elapsed() < Duration::from_secs(5));
    let running = AtomicBool::new(true);
    assert!(wait_while_running(&running, Duration::from_millis(1)));
}

#[test]
fn a_failure_after_a_healthy_run_counts_as_the_first_attempt() {
    assert_eq!(counted_attempt(29, Duration::from_secs(599)), 29);
    assert_eq!(counted_attempt(29, Duration::from_secs(600)), 1);
    assert_eq!(counted_attempt(3, Duration::from_secs(86_400)), 1);
    assert_eq!(counted_attempt(1, Duration::ZERO), 1);
}

#[test]
fn epoch_sync_delays_double_from_five_seconds_to_a_five_minute_cap_without_stopping() {
    let secs: Vec<u64> = [1, 2, 3, 4, 5, 6, 7, 100]
        .iter()
        .map(|failures| epoch_sync_delay(*failures, DEFAULT_EPOCH_SYNC_PERIOD).as_secs())
        .collect();
    assert_eq!(secs, vec![5, 10, 20, 40, 80, 160, 300, 300]);
    // Never longer than a shorter configured period.
    let short: Vec<u64> = [1, 3, 4, 100]
        .iter()
        .map(|failures| epoch_sync_delay(*failures, Duration::from_secs(30)).as_secs())
        .collect();
    assert_eq!(short, vec![5, 20, 30, 30]);
}

#[test]
fn the_epoch_sync_period_is_read_from_the_environment() {
    let prior = std::env::var_os(EPOCH_SYNC_PERIOD_ENV);
    std::env::set_var(EPOCH_SYNC_PERIOD_ENV, "75");
    let configured = epoch_sync_period_from_env();
    match prior {
        Some(value) => std::env::set_var(EPOCH_SYNC_PERIOD_ENV, value),
        None => std::env::remove_var(EPOCH_SYNC_PERIOD_ENV),
    }
    assert_eq!(configured, Duration::from_secs(75));
}

/// A scripted worker that, like the real one, keeps running through netd's
/// stop signal, records its arguments and exits with `code`.
fn fake_worker(dir: &Path, code: i32) -> (PathBuf, PathBuf) {
    let log = dir.join("runs.log");
    let script = dir.join("cerulion");
    install_script(
        &script,
        &format!(
            "#!/bin/sh\ntrap '' TERM\necho \"$@\" >> '{}'\nexit {code}\n",
            log.display()
        ),
    );
    (script, log)
}

fn runs(log: &Path) -> usize {
    std::fs::read_to_string(log).map_or(0, |text| text.lines().count())
}

/// Poll at `now` until the running worker has been reaped.
fn settle(sync: &mut EpochSync, now: Instant) {
    let until = Instant::now() + Duration::from_secs(10);
    while sync.child.is_some() && Instant::now() < until {
        std::thread::sleep(Duration::from_millis(10));
        sync.poll(now);
    }
    assert!(sync.child.is_none(), "the worker finished");
}

#[test]
fn epoch_sync_fetches_at_start_then_each_period_and_early_on_request() {
    let dir = tempfile::tempdir().unwrap();
    let (cli, log) = fake_worker(dir.path(), 0);
    let root = dir.path().join("state");
    std::fs::create_dir_all(root.join("remoted")).unwrap();
    let t0 = Instant::now();
    let mut sync = EpochSync::new(
        cli,
        root.clone(),
        DEFAULT_EPOCH_SYNC_PERIOD,
        DEFAULT_EPOCH_SYNC_STOP_GRACE,
        t0,
    );
    sync.poll(t0);
    settle(&mut sync, t0);
    assert_eq!(runs(&log), 1);
    assert_eq!(
        std::fs::read_to_string(&log).unwrap().trim(),
        format!("robot-sync-epoch --state-root {}", root.display())
    );
    // Nothing more until the period, unless remoted asks.
    sync.poll(t0 + Duration::from_secs(60));
    assert!(sync.child.is_none());
    let request = root.join("remoted").join("epoch.request");
    std::fs::write(&request, b"").unwrap();
    // Within the early-fetch gap of the last start: deferred to the gap's end.
    sync.poll(t0 + Duration::from_secs(2));
    assert!(!request.exists(), "the request is consumed");
    assert!(sync.child.is_none());
    sync.poll(t0 + Duration::from_secs(5));
    settle(&mut sync, t0 + Duration::from_secs(5));
    assert_eq!(runs(&log), 2);
    let t1 = t0 + Duration::from_secs(5);
    sync.poll(t1 + DEFAULT_EPOCH_SYNC_PERIOD - Duration::from_secs(1));
    assert!(sync.child.is_none());
    sync.poll(t1 + DEFAULT_EPOCH_SYNC_PERIOD);
    settle(&mut sync, t1 + DEFAULT_EPOCH_SYNC_PERIOD);
    assert_eq!(runs(&log), 3);
}

#[test]
fn a_failing_epoch_sync_backs_off_and_keeps_trying() {
    let dir = tempfile::tempdir().unwrap();
    let (cli, log) = fake_worker(dir.path(), 1);
    let root = dir.path().join("state");
    std::fs::create_dir_all(root.join("remoted")).unwrap();
    let t0 = Instant::now();
    let mut sync = EpochSync::new(
        cli,
        root.clone(),
        DEFAULT_EPOCH_SYNC_PERIOD,
        DEFAULT_EPOCH_SYNC_STOP_GRACE,
        t0,
    );
    sync.poll(t0);
    settle(&mut sync, t0);
    assert_eq!(sync.failures, 1);
    // A request does not cut a backoff short.
    std::fs::write(root.join("remoted").join("epoch.request"), b"").unwrap();
    sync.poll(t0 + Duration::from_secs(4));
    assert!(sync.child.is_none());
    sync.poll(t0 + Duration::from_secs(5));
    settle(&mut sync, t0 + Duration::from_secs(5));
    assert_eq!(runs(&log), 2);
    assert_eq!(sync.failures, 2);
    assert_eq!(
        sync.next,
        t0 + Duration::from_secs(5) + Duration::from_secs(10)
    );
}

#[test]
fn an_overdue_epoch_sync_worker_is_killed_and_counts_as_a_failure() {
    let dir = tempfile::tempdir().unwrap();
    let script = dir.path().join("cerulion");
    install_script(&script, "#!/bin/sh\nexec sleep 30\n");
    let root = dir.path().join("state");
    let t0 = Instant::now();
    let mut sync = EpochSync::new(
        script,
        root,
        DEFAULT_EPOCH_SYNC_PERIOD,
        DEFAULT_EPOCH_SYNC_STOP_GRACE,
        t0,
    );
    sync.poll(t0);
    assert!(sync.child.is_some());
    sync.poll(t0 + EPOCH_SYNC_DEADLINE);
    assert!(
        sync.child.is_none(),
        "the overdue worker was killed and reaped"
    );
    assert_eq!(sync.failures, 1);
}

#[test]
fn a_stop_signals_the_running_revocation_sync_and_returns_once_it_exits() {
    let dir = tempfile::tempdir().unwrap();
    let script = dir.path().join("cerulion");
    let log = dir.path().join("signals.log");
    // A worker that records the stop signal, ends its own wait and exits.
    install_script(
        &script,
        &format!(
            "#!/bin/sh\ntrap 'echo stopping >> \"{log}\"; kill $wait_for; exit 0' TERM\n\
             sleep 30 &\nwait_for=$!\necho ready >> \"{log}\"\nwait $wait_for\n",
            log = log.display()
        ),
    );
    let t0 = Instant::now();
    let mut sync = EpochSync::new(
        script,
        dir.path().join("state"),
        DEFAULT_EPOCH_SYNC_PERIOD,
        MAX_EPOCH_SYNC_STOP_GRACE,
        t0,
    );
    sync.poll(t0);
    assert!(sync.child.is_some());
    wait_until("the scripted worker set its trap", || {
        std::fs::read_to_string(&log).is_ok_and(|text| text.contains("ready"))
    });
    let stopping = Instant::now();
    sync.stop();
    assert_eq!(
        std::fs::read_to_string(&log).unwrap(),
        "ready\nstopping\n",
        "the worker was told the stop began"
    );
    assert!(
        stopping.elapsed() < MAX_EPOCH_SYNC_STOP_GRACE / 2,
        "the stop returned when the worker exited, not at the end of its grace"
    );
    assert!(sync.child.is_none());
}

#[test]
fn the_stop_signal_goes_out_once_and_the_grace_runs_from_it() {
    let dir = tempfile::tempdir().unwrap();
    let script = dir.path().join("cerulion");
    let log = dir.path().join("signals.log");
    // A worker that counts the stop signals it gets and keeps running.
    install_script(
        &script,
        &format!(
            "#!/bin/sh\ntrap 'echo term >> \"{log}\"' TERM\necho ready >> \"{log}\"\n\
             while :; do sleep 1; done\n",
            log = log.display()
        ),
    );
    let grace = Duration::from_secs(6);
    let t0 = Instant::now();
    let mut sync = EpochSync::new(
        script,
        dir.path().join("state"),
        DEFAULT_EPOCH_SYNC_PERIOD,
        grace,
        t0,
    );
    sync.poll(t0);
    wait_until("the scripted worker set its trap", || {
        std::fs::read_to_string(&log).is_ok_and(|text| text.contains("ready"))
    });
    let signalled = Instant::now();
    sync.signal_stop();
    std::thread::sleep(Duration::from_secs(3));
    // A second signal step sends nothing more.
    sync.signal_stop();
    sync.stop();
    let waited = signalled.elapsed();
    assert!(sync.child.is_none(), "the worker was stopped and reaped");
    assert_eq!(
        std::fs::read_to_string(&log).unwrap(),
        "ready\nterm\n",
        "one stop signal"
    );
    // The grace ran from the signal, not from `stop`: about 6 s, never 9 s.
    assert!(waited >= grace, "{waited:?}");
    assert!(waited < grace + Duration::from_secs(2), "{waited:?}");
}

#[test]
fn the_server_loop_runs_the_revocation_sync_while_the_server_lives() {
    let dir = tempfile::tempdir().unwrap();
    let (cli, log) = fake_worker(dir.path(), 0);
    let root = dir.path().join("state");
    std::fs::create_dir_all(root.join("remoted")).unwrap();
    let mut server = OwnedChild(Command::new("sleep").arg("30").spawn().unwrap());
    let mut sync = Some(EpochSync::new(
        cli,
        root,
        DEFAULT_EPOCH_SYNC_PERIOD,
        DEFAULT_EPOCH_SYNC_STOP_GRACE,
        Instant::now(),
    ));
    let running = Arc::new(AtomicBool::new(true));
    let stopper = Arc::clone(&running);
    let watched = log.clone();
    let stop = std::thread::spawn(move || {
        let until = Instant::now() + Duration::from_secs(10);
        while runs(&watched) == 0 && Instant::now() < until {
            std::thread::sleep(Duration::from_millis(20));
        }
        stopper.store(false, Ordering::SeqCst);
    });
    let mirror = RecordingMirror::new(false, dir.path().join("outbound.sock"));
    let result = supervise_server(
        &mut server,
        &mut sync,
        &running,
        "eid",
        &mirror.socket,
        &mirror,
        &|_| Ok(false),
    );
    stop.join().unwrap();
    assert!(result.is_ok(), "{result:?}");
    assert_eq!(runs(&log), 1, "the loop started the revocation sync");
}

#[test]
fn the_epoch_sync_period_comes_from_its_setting_within_bounds() {
    let secs = |v: Option<&str>| resolve_epoch_sync_period(v).as_secs();
    assert_eq!(secs(None), 300);
    assert_eq!(secs(Some("")), 300);
    assert_eq!(secs(Some(" 120 ")), 120);
    assert_eq!(secs(Some("30")), 30);
    assert_eq!(secs(Some("86400")), 86_400);
    for bad in ["29", "86401", "0", "-5", "5m", "abc"] {
        assert_eq!(secs(Some(bad)), 300, "{bad}");
    }
}

#[test]
fn the_configured_epoch_sync_period_is_honoured() {
    let dir = tempfile::tempdir().unwrap();
    let (cli, log) = fake_worker(dir.path(), 0);
    let root = dir.path().join("state");
    std::fs::create_dir_all(root.join("remoted")).unwrap();
    let t0 = Instant::now();
    let period = Duration::from_secs(45);
    let mut sync = EpochSync::new(cli, root, period, DEFAULT_EPOCH_SYNC_STOP_GRACE, t0);
    sync.poll(t0);
    settle(&mut sync, t0);
    assert_eq!(runs(&log), 1);
    sync.poll(t0 + Duration::from_secs(44));
    assert!(sync.child.is_none());
    sync.poll(t0 + period);
    settle(&mut sync, t0 + period);
    assert_eq!(runs(&log), 2);
}

/// A scripted worker that, like the real one, keeps running through netd's
/// stop signal: it marks `started` in `dir` once it ignores the signal, works
/// for `secs` and then records its arguments.
fn slow_worker(dir: &Path, secs: u32) -> (PathBuf, PathBuf) {
    let log = dir.join("runs.log");
    let script = dir.join("cerulion");
    install_script(
        &script,
        &format!(
            "#!/bin/sh\ntrap '' TERM\n: > '{}'\nsleep {secs}\necho \"$@\" >> '{}'\nexit 0\n",
            dir.join("started").display(),
            log.display()
        ),
    );
    (script, log)
}

/// Wait, for at most ten seconds, until `ready`; `what` names it on failure.
fn wait_until(what: &str, ready: impl Fn() -> bool) {
    let until = Instant::now() + Duration::from_secs(10);
    while !ready() && Instant::now() < until {
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(ready(), "{what}");
}

#[test]
fn the_epoch_sync_stop_grace_comes_from_its_setting_within_bounds() {
    let secs = |v: Option<&str>| resolve_epoch_sync_stop_grace(v).as_secs();
    let default = cerulion_discovery::robot_state::ACCOUNT_HTTP_TIMEOUT.as_secs()
        + EPOCH_SYNC_STOP_MARGIN.as_secs();
    assert_eq!(DEFAULT_EPOCH_SYNC_STOP_GRACE.as_secs(), default);
    assert_eq!(secs(None), default);
    assert_eq!(secs(Some("")), default);
    assert_eq!(secs(Some(" 60 ")), 60);
    assert_eq!(secs(Some("5")), 5);
    assert_eq!(secs(Some("120")), 120);
    for bad in ["4", "121", "0", "-5", "5s", "abc"] {
        assert_eq!(secs(Some(bad)), default, "{bad}");
    }
}

#[test]
fn stop_waits_for_a_fetch_still_running_after_five_seconds() {
    let dir = tempfile::tempdir().unwrap();
    let (cli, log) = slow_worker(dir.path(), 6);
    let root = dir.path().join("state");
    std::fs::create_dir_all(root.join("remoted")).unwrap();
    let t0 = Instant::now();
    let mut sync = EpochSync::new(
        cli,
        root,
        DEFAULT_EPOCH_SYNC_PERIOD,
        DEFAULT_EPOCH_SYNC_STOP_GRACE,
        t0,
    );
    sync.poll(t0);
    assert!(sync.child.is_some());
    wait_until("the scripted worker started", || {
        dir.path().join("started").exists()
    });
    let started = Instant::now();
    sync.stop();
    let waited = started.elapsed();
    assert_eq!(runs(&log), 1, "the fetch finished instead of being killed");
    assert!(waited < DEFAULT_EPOCH_SYNC_STOP_GRACE, "{waited:?}");
}

fn pgid_of(pid: u32) -> String {
    let out = Command::new("ps")
        .args(["-o", "pgid=", "-p", &pid.to_string()])
        .output()
        .unwrap();
    String::from_utf8(out.stdout).unwrap().trim().to_owned()
}

#[test]
fn the_fetch_worker_runs_in_its_own_process_group() {
    let dir = tempfile::tempdir().unwrap();
    let (cli, _log) = slow_worker(dir.path(), 3);
    let root = dir.path().join("state");
    std::fs::create_dir_all(root.join("remoted")).unwrap();
    let t0 = Instant::now();
    let mut sync = EpochSync::new(
        cli,
        root,
        DEFAULT_EPOCH_SYNC_PERIOD,
        DEFAULT_EPOCH_SYNC_STOP_GRACE,
        t0,
    );
    sync.poll(t0);
    let pid = sync.child.as_ref().unwrap().0 .0.id();
    let worker_group = pgid_of(pid);
    assert_eq!(
        worker_group,
        pid.to_string(),
        "the worker leads its own group"
    );
    assert_ne!(worker_group, pgid_of(std::process::id()));
    sync.stop();
}

#[test]
fn stop_returns_once_the_worker_exits_and_at_once_with_none_running() {
    let grace = DEFAULT_EPOCH_SYNC_STOP_GRACE;
    let dir = tempfile::tempdir().unwrap();
    let (cli, log) = fake_worker(dir.path(), 0);
    let root = dir.path().join("state");
    std::fs::create_dir_all(root.join("remoted")).unwrap();
    let t0 = Instant::now();
    // Every try stops a sync of its own, so a slow first stop cannot hide behind a
    // second one that has nothing left to do.
    let sync = || {
        EpochSync::new(
            cli.clone(),
            root.clone(),
            DEFAULT_EPOCH_SYNC_PERIOD,
            grace,
            t0,
        )
    };
    let stop = |mut sync: EpochSync| {
        let started = Instant::now();
        sync.stop();
        started.elapsed()
    };
    let idle = fastest(grace / 10, || stop(sync()));
    assert!(idle < grace / 10, "idle stop {idle:?}");
    let mut fetches = 0;
    let busy = fastest(grace / 10, || {
        let mut sync = sync();
        sync.poll(t0);
        assert!(sync.child.is_some());
        fetches += 1;
        wait_until("the scripted worker ran", || runs(&log) == fetches);
        stop(sync)
    });
    assert!(busy < grace / 10, "stop {busy:?}");
    assert_eq!(runs(&log), fetches);
}

struct RecordingMirror {
    holds_readers: AtomicBool,
    socket: PathBuf,
    fail_when_unready: bool,
    begin_calls: std::sync::atomic::AtomicUsize,
    ready_calls: std::sync::atomic::AtomicUsize,
    end_calls: std::sync::atomic::AtomicUsize,
    socket_ready_at_serving_ready: AtomicBool,
    ready_tx: std::sync::Mutex<Option<mpsc::Sender<Instant>>>,
}

impl RecordingMirror {
    fn new(holds_readers: bool, socket: PathBuf) -> Self {
        Self {
            holds_readers: AtomicBool::new(holds_readers),
            socket,
            fail_when_unready: false,
            begin_calls: std::sync::atomic::AtomicUsize::new(0),
            ready_calls: std::sync::atomic::AtomicUsize::new(0),
            end_calls: std::sync::atomic::AtomicUsize::new(0),
            socket_ready_at_serving_ready: AtomicBool::new(false),
            ready_tx: std::sync::Mutex::new(None),
        }
    }

    fn with_ready_channel(
        holds_readers: bool,
        socket: PathBuf,
        fail_when_unready: bool,
    ) -> (Self, mpsc::Receiver<Instant>) {
        let (tx, rx) = mpsc::channel();
        let mut mirror = Self::new(holds_readers, socket);
        mirror.fail_when_unready = fail_when_unready;
        mirror.ready_tx = std::sync::Mutex::new(Some(tx));
        (mirror, rx)
    }
}

impl crate::mirror::MirrorPlane for RecordingMirror {
    fn begin_serving(&self) -> Result<(), String> {
        self.begin_calls.fetch_add(1, Ordering::SeqCst);
        Ok(())
    }

    fn serving_ready(&self) -> Result<(), String> {
        let ready = outbound_socket_ready(&self.socket);
        self.socket_ready_at_serving_ready
            .store(ready, Ordering::SeqCst);
        self.ready_calls.fetch_add(1, Ordering::SeqCst);
        if let Some(tx) = self.ready_tx.lock().unwrap().as_ref() {
            let _ = tx.send(Instant::now());
        }
        if self.fail_when_unready && !ready {
            Err("outbound shared operation deadline expired".into())
        } else {
            Ok(())
        }
    }

    fn holds_outbound_readers(&self) -> bool {
        self.holds_readers.load(Ordering::SeqCst)
    }

    fn end_serving(&self) {
        self.end_calls.fetch_add(1, Ordering::SeqCst);
    }

    fn ensure_mirror(
        &self,
        _key: &crate::registry::TopicKey,
        _schema_hash: u64,
    ) -> Result<(), crate::mirror::MirrorError> {
        Ok(())
    }

    fn release_mirror(&self, _key: &crate::registry::TopicKey) -> crate::mirror::MirrorRelease {
        crate::mirror::MirrorRelease::Retired
    }
}

/// Bind a Unix stream socket path without calling `listen()`, then drop it.
/// Unlike `UnixListener::bind`, the socket never enters the listening state, so
/// a concurrent `fork()` in another parallel test thread cannot keep the stale
/// inode accepting connections between bind and drop.
fn create_stale_socket(path: &Path) {
    let stale = socket2::Socket::new(socket2::Domain::UNIX, socket2::Type::STREAM, None).unwrap();
    stale.bind(&socket2::SockAddr::unix(path).unwrap()).unwrap();
    drop(stale);
    assert!(path.exists());
    assert!(
        std::os::unix::net::UnixStream::connect(path).is_err(),
        "stale socket inode must refuse connections"
    );
}

fn test_provisioned() -> Provisioned {
    Provisioned {
        version: 1,
        robot_id: "0".repeat(64),
        endpoint_id: "0".repeat(64),
        owner_account: "0".repeat(64),
    }
}

#[test]
fn serve_waits_for_live_outbound_socket_before_calling_serving_ready() {
    let dir = tempfile::tempdir_in("/tmp").unwrap();
    let root = dir.path().join("state");
    let socket = outbound_socket_path(&root);
    std::fs::create_dir_all(socket.parent().unwrap()).unwrap();
    create_stale_socket(&socket);

    let remoted = dir.path().join("cerulion-remoted");
    install_script(&remoted, "#!/bin/sh\nexec sleep 30\n");

    let (mirror, ready_rx) = RecordingMirror::with_ready_channel(true, socket.clone(), false);
    let mirror = Arc::new(mirror);
    let held = Arc::new(AtomicBool::new(false));
    let running = Arc::new(AtomicBool::new(true));
    let ownership = EndpointOwnership {
        mirror: mirror.clone(),
        held: held.clone(),
        stop_grace: Duration::from_secs(5),
    };
    let provisioned = test_provisioned();

    let (started_tx, started_rx) = mpsc::channel();
    let first_refresh_ready_calls = Arc::new(std::sync::atomic::AtomicUsize::new(usize::MAX));
    let worker_root = root.clone();
    let worker_remoted = remoted.clone();
    let worker_running = running.clone();
    let worker_mirror = mirror.clone();
    let worker_first_refresh = first_refresh_ready_calls.clone();
    let handle = std::thread::spawn(move || {
        serve(
            &worker_root,
            &worker_remoted,
            None,
            provisioned,
            &worker_running,
            &ownership,
            move |_| {
                if worker_first_refresh
                    .compare_exchange(
                        usize::MAX,
                        worker_mirror.ready_calls.load(Ordering::SeqCst),
                        Ordering::SeqCst,
                        Ordering::SeqCst,
                    )
                    .is_ok()
                {
                    let _ = started_tx.send(());
                }
                Ok(false)
            },
        )
    });

    started_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("supervise_server reached its first loop pass");
    assert_eq!(
        first_refresh_ready_calls.load(Ordering::SeqCst),
        0,
        "serving_ready must wait until outbound.sock accepts connections"
    );
    assert_eq!(
        mirror.ready_calls.load(Ordering::SeqCst),
        0,
        "serving_ready must still wait while only the stale socket exists"
    );

    std::fs::remove_file(&socket).unwrap();
    let _listener = std::os::unix::net::UnixListener::bind(&socket).unwrap();
    ready_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("serving_ready ran once outbound.sock bound");
    assert!(
        mirror.socket_ready_at_serving_ready.load(Ordering::SeqCst),
        "outbound.sock must already admit connections when serving_ready is called"
    );

    running.store(false, Ordering::SeqCst);
    assert!(handle.join().unwrap().is_ok());
    assert_eq!(mirror.begin_calls.load(Ordering::SeqCst), 1);
    assert_eq!(mirror.ready_calls.load(Ordering::SeqCst), 1);
    assert_eq!(mirror.end_calls.load(Ordering::SeqCst), 1);
    assert!(!held.load(Ordering::Acquire));
}

#[test]
#[tracing_test::traced_test]
fn serve_warns_and_runs_serving_ready_when_outbound_socket_never_binds() {
    assert_eq!(OUTBOUND_READY_TIMEOUT, Duration::from_secs(5));

    let dir = tempfile::tempdir_in("/tmp").unwrap();
    let root = dir.path().join("state");
    let socket = outbound_socket_path(&root);
    std::fs::create_dir_all(socket.parent().unwrap()).unwrap();
    create_stale_socket(&socket);

    let remoted = dir.path().join("cerulion-remoted");
    install_script(&remoted, "#!/bin/sh\nexec sleep 30\n");

    let (mirror, ready_rx) = RecordingMirror::with_ready_channel(true, socket, true);
    let mirror = Arc::new(mirror);
    let held = Arc::new(AtomicBool::new(false));
    let running = Arc::new(AtomicBool::new(true));
    let ownership = EndpointOwnership {
        mirror: mirror.clone(),
        held: held.clone(),
        stop_grace: Duration::from_secs(5),
    };
    let provisioned = test_provisioned();

    let stop_running = running.clone();
    let stopper = std::thread::spawn(move || {
        let ready_at = ready_rx
            .recv_timeout(Duration::from_secs(30))
            .expect("serving_ready must run once the 5 s outbound ready deadline elapses");
        stop_running.store(false, Ordering::SeqCst);
        ready_at
    });

    let first_refresh_ready_calls = std::sync::atomic::AtomicUsize::new(usize::MAX);
    let before_serve = Instant::now();
    let result = serve(
        &root,
        &remoted,
        None,
        provisioned,
        &running,
        &ownership,
        |_| {
            let _ = first_refresh_ready_calls.compare_exchange(
                usize::MAX,
                mirror.ready_calls.load(Ordering::SeqCst),
                Ordering::SeqCst,
                Ordering::SeqCst,
            );
            Ok(false)
        },
    );
    let ready_at = stopper.join().unwrap();
    let waited = ready_at.saturating_duration_since(before_serve);

    assert!(
        result.is_ok(),
        "ops plane must remain available: {result:?}"
    );
    assert_eq!(
        first_refresh_ready_calls.load(Ordering::SeqCst),
        0,
        "serving_ready must wait for the outbound ready deadline before running"
    );
    assert!(
        waited >= OUTBOUND_READY_TIMEOUT,
        "serve() must wait the full 5 s outbound ready deadline, waited {waited:?}"
    );
    assert_eq!(mirror.begin_calls.load(Ordering::SeqCst), 1);
    assert_eq!(mirror.ready_calls.load(Ordering::SeqCst), 1);
    assert_eq!(mirror.end_calls.load(Ordering::SeqCst), 1);
    assert!(
        !mirror.socket_ready_at_serving_ready.load(Ordering::SeqCst),
        "outbound.sock never bound before the deadline"
    );
    assert!(!held.load(Ordering::Acquire));
    assert!(logs_contain("WARN"));
    assert!(logs_contain("timeout_s=5"));
    assert!(logs_contain(
        "remote outbound socket did not accept connections before deadline"
    ));
    assert!(logs_contain("remote outbound reader migration failed"));
}

#[test]
fn serve_skips_serving_ready_when_child_exits_before_outbound_socket_binds() {
    let dir = tempfile::tempdir_in("/tmp").unwrap();
    let root = dir.path().join("state");
    let socket = outbound_socket_path(&root);
    let remoted = dir.path().join("cerulion-remoted");
    install_script(&remoted, "#!/bin/sh\nexit 1\n");

    let mirror = Arc::new(RecordingMirror::new(true, socket));
    let held = Arc::new(AtomicBool::new(false));
    let running = AtomicBool::new(true);
    let ownership = EndpointOwnership {
        mirror: mirror.clone(),
        held: held.clone(),
        stop_grace: Duration::from_secs(5),
    };
    let provisioned = test_provisioned();

    let error = serve(
        &root,
        &remoted,
        None,
        provisioned,
        &running,
        &ownership,
        |_| Ok(false),
    )
    .unwrap_err();
    assert!(error.contains("robot server exited"), "{error}");
    assert_eq!(mirror.begin_calls.load(Ordering::SeqCst), 1);
    assert_eq!(mirror.ready_calls.load(Ordering::SeqCst), 0);
    assert_eq!(mirror.end_calls.load(Ordering::SeqCst), 1);
    assert!(!held.load(Ordering::Acquire));
}

#[test]
fn serve_calls_serving_ready_immediately_without_outbound_readers() {
    let dir = tempfile::tempdir_in("/tmp").unwrap();
    let root = dir.path().join("state");
    let socket = outbound_socket_path(&root);
    let remoted = dir.path().join("cerulion-remoted");
    install_script(&remoted, "#!/bin/sh\nexec sleep 30\n");

    let (mirror, ready_rx) = RecordingMirror::with_ready_channel(false, socket, false);
    let mirror = Arc::new(mirror);
    let held = Arc::new(AtomicBool::new(false));
    let running = Arc::new(AtomicBool::new(true));
    let ownership = EndpointOwnership {
        mirror: mirror.clone(),
        held: held.clone(),
        stop_grace: Duration::from_secs(5),
    };
    let provisioned = test_provisioned();

    let worker_root = root.clone();
    let worker_remoted = remoted.clone();
    let worker_running = running.clone();
    let handle = std::thread::spawn(move || {
        serve(
            &worker_root,
            &worker_remoted,
            None,
            provisioned,
            &worker_running,
            &ownership,
            |_| Ok(false),
        )
    });

    ready_rx
        .recv_timeout(Duration::from_secs(5))
        .expect("serving_ready ran without outbound socket");

    running.store(false, Ordering::SeqCst);
    assert!(handle.join().unwrap().is_ok());
    assert_eq!(mirror.begin_calls.load(Ordering::SeqCst), 1);
    assert_eq!(mirror.ready_calls.load(Ordering::SeqCst), 1);
    assert_eq!(mirror.end_calls.load(Ordering::SeqCst), 1);
    assert!(!held.load(Ordering::Acquire));
}

/// A mirror whose `serving_ready` blocks until the test releases it, so the
/// test decides how long the serving transition takes.
struct GatedMirror {
    entered: mpsc::Sender<()>,
    release: std::sync::Mutex<mpsc::Receiver<()>>,
}

impl crate::mirror::MirrorPlane for GatedMirror {
    fn serving_ready(&self) -> Result<(), String> {
        let _ = self.entered.send(());
        let _ = self.release.lock().unwrap().recv();
        Ok(())
    }

    fn ensure_mirror(
        &self,
        _key: &crate::registry::TopicKey,
        _schema_hash: u64,
    ) -> Result<(), crate::mirror::MirrorError> {
        Ok(())
    }

    fn release_mirror(&self, _key: &crate::registry::TopicKey) -> crate::mirror::MirrorRelease {
        crate::mirror::MirrorRelease::Retired
    }
}

#[test]
fn refresh_facts_continue_after_slow_serving_ready_exhausts_the_initial_window() {
    let dir = tempfile::tempdir().unwrap();
    let mut server = OwnedChild(Command::new("sleep").arg("30").spawn().unwrap());
    let window = Duration::from_millis(200);
    let interval = Duration::from_millis(10);
    let (entered_tx, entered_rx) = mpsc::channel();
    let (release_tx, release_rx) = mpsc::channel();
    let mirror = GatedMirror {
        entered: entered_tx,
        release: std::sync::Mutex::new(release_rx),
    };
    let running = Arc::new(AtomicBool::new(true));
    let refreshes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let (refreshed_tx, refreshed_rx) = mpsc::channel();

    let worker_running = Arc::clone(&running);
    let worker_refreshes = Arc::clone(&refreshes);
    let socket = dir.path().join("outbound.sock");
    let worker = std::thread::spawn(move || {
        let mut sync = None;
        supervise_server_with_timing(
            &mut server,
            &mut sync,
            &worker_running,
            "eid",
            &socket,
            &mirror,
            &|_| {
                worker_refreshes.fetch_add(1, Ordering::SeqCst);
                let _ = refreshed_tx.send(());
                Ok(false)
            },
            window,
            interval,
        )
    });

    entered_rx
        .recv_timeout(Duration::from_secs(10))
        .expect("serving_ready started");
    // Hold the serving transition past the initial refresh window. Waiting
    // longer than the window only makes the exhaustion more certain.
    std::thread::sleep(window * 3);
    assert_eq!(
        refreshes.load(Ordering::SeqCst),
        0,
        "no refresh runs while serving_ready is still in progress"
    );
    release_tx.send(()).unwrap();

    let refreshed = refreshed_rx.recv_timeout(Duration::from_secs(10));
    running.store(false, Ordering::SeqCst);
    let result = worker.join().unwrap();
    assert!(result.is_ok(), "{result:?}");
    assert!(
        refreshed.is_ok(),
        "refresh_facts must run after a slow serving_ready outlasts the initial refresh window"
    );
}
