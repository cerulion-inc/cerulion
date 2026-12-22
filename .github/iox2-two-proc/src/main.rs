use iceoryx2::prelude::*;
use std::env;
use std::fs;
use std::path::Path;
use std::process::{Command, Stdio};
use std::thread;
use std::time::{Duration, Instant};

const WANT_MAX_SUBS: usize = 32;
const WANT_MAX_PUBS: usize = 8;
const WANT_HISTORY: usize = 4;
const PAYLOAD: u64 = 0xCAFE_BABE_1234_5678;

fn wait_for_file(path: &str, timeout: Duration) -> String {
    let start = Instant::now();
    while start.elapsed() < timeout {
        if let Ok(s) = fs::read_to_string(path) {
            let t = s.trim().to_string();
            if !t.is_empty() {
                return t;
            }
        }
        thread::sleep(Duration::from_millis(20));
    }
    panic!("timed out waiting for file {path}");
}

fn role_creator(svc_name: &str, ready_file: &str, go_file: &str) {
    let node = NodeBuilder::new()
        .create::<ipc::Service>()
        .expect("creator node");
    let _service = node
        .service_builder(&ServiceName::new(svc_name).expect("svc name"))
        .publish_subscribe::<u64>()
        .max_subscribers(WANT_MAX_SUBS)
        .max_publishers(WANT_MAX_PUBS)
        .history_size(WANT_HISTORY)
        .create()
        .expect("creator create service");
    fs::write(ready_file, format!("{}", std::process::id())).expect("write ready");
    let _ = wait_for_file(go_file, Duration::from_secs(30));
}

fn role_opener(svc_name: &str, opened_file: &str, go_file: &str, done_file: &str) {
    let node = NodeBuilder::new()
        .create::<ipc::Service>()
        .expect("opener node");
    let service = node
        .service_builder(&ServiceName::new(svc_name).expect("svc name"))
        .publish_subscribe::<u64>()
        .open()
        .expect("opener open service");
    let cfg = service.static_config();
    assert_eq!(
        cfg.max_subscribers(),
        WANT_MAX_SUBS,
        "initial max_subscribers"
    );
    assert_eq!(
        cfg.max_publishers(),
        WANT_MAX_PUBS,
        "initial max_publishers"
    );
    assert_eq!(cfg.history_size(), WANT_HISTORY, "initial history_size");

    fs::write(opened_file, format!("{}", std::process::id())).expect("write opened");
    let _ = wait_for_file(go_file, Duration::from_secs(30));

    // 1. Primary check: read settings through the handle Process B already had open before A exited.
    let cfg_existing = service.static_config();
    assert_eq!(
        cfg_existing.max_subscribers(),
        WANT_MAX_SUBS,
        "existing-handle post-exit max_subscribers"
    );
    assert_eq!(
        cfg_existing.max_publishers(),
        WANT_MAX_PUBS,
        "existing-handle post-exit max_publishers"
    );
    assert_eq!(
        cfg_existing.history_size(),
        WANT_HISTORY,
        "existing-handle post-exit history_size"
    );

    // Still send and receive a sample on the existing handle.
    let publisher = service
        .publisher_builder()
        .create()
        .expect("create publisher");
    let subscriber = service
        .subscriber_builder()
        .create()
        .expect("create subscriber");
    let sample = publisher.loan_uninit().expect("loan");
    let sample = sample.write_payload(PAYLOAD);
    sample.send().expect("send");
    let recv = subscriber
        .receive()
        .expect("receive")
        .expect("expected sample");
    assert_eq!(*recv, PAYLOAD, "sample payload mismatch");

    // 2. Second, separately reported check: reopening the service by name after A exited.
    let reopen_status = match node
        .service_builder(&ServiceName::new(svc_name).expect("svc name"))
        .publish_subscribe::<u64>()
        .open()
    {
        Ok(reopened) => {
            let c2 = reopened.static_config();
            if c2.max_subscribers() == WANT_MAX_SUBS
                && c2.max_publishers() == WANT_MAX_PUBS
                && c2.history_size() == WANT_HISTORY
            {
                "reopen=OK".to_string()
            } else {
                format!(
                    "reopen=MISMATCH(subs={},pubs={},hist={})",
                    c2.max_subscribers(),
                    c2.max_publishers(),
                    c2.history_size()
                )
            }
        }
        Err(e) => format!("reopen=ERR({e:?})"),
    };

    fs::write(done_file, format!("OK {reopen_status}")).expect("write done");
}

fn run_one(exe: &Path, rev: &str, mode: &str, iter: usize) {
    let dir = format!(
        "/tmp/iox2_twoproc_{rev}_{mode}_{iter}_{}",
        std::process::id()
    );
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).expect("mkdir");
    let ready_file = format!("{dir}/ready");
    let opened_file = format!("{dir}/opened");
    let go_a = format!("{dir}/go_a");
    let go_b = format!("{dir}/go_b");
    let done_b = format!("{dir}/done_b");
    let svc_name = format!("twoproc/{rev}/{mode}/{iter}/{}", std::process::id());

    let mut child_a = Command::new(exe)
        .args(["creator", &svc_name, &ready_file, &go_a])
        .stdout(Stdio::inherit())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn A");
    let pid_a: u32 = wait_for_file(&ready_file, Duration::from_secs(15))
        .parse()
        .expect("parse pid A");

    let mut child_b = Command::new(exe)
        .args(["opener", &svc_name, &opened_file, &go_b, &done_b])
        .stdout(Stdio::inherit())
        .stderr(Stdio::inherit())
        .spawn()
        .expect("spawn B");
    let pid_b: u32 = wait_for_file(&opened_file, Duration::from_secs(15))
        .parse()
        .expect("parse pid B");

    assert_ne!(pid_a, pid_b, "A and B must be separate PIDs");
    assert_ne!(pid_a, std::process::id(), "A must differ from coordinator");
    assert_ne!(pid_b, std::process::id(), "B must differ from coordinator");

    if mode == "sigkill" {
        child_a.kill().expect("SIGKILL A");
        let _ = child_a.wait().expect("wait A after SIGKILL");
    } else {
        fs::write(&go_a, "EXIT").expect("signal A exit");
        let st = child_a.wait().expect("wait A normal exit");
        assert!(st.success(), "A normal exit failed: {st}");
    }

    fs::write(&go_b, "GO").expect("signal B go");
    let st_b = child_b.wait().expect("wait B");
    assert!(
        st_b.success(),
        "B failed in {rev} {mode} iter={iter}: {st_b}"
    );
    let done = wait_for_file(&done_b, Duration::from_secs(5));
    assert!(done.starts_with("OK "), "unexpected done: {done}");

    let _ = fs::remove_dir_all(&dir);
    println!("PASS rev={rev} mode={mode} iter={iter} pid_a={pid_a} pid_b={pid_b} {done}");
}

fn main() {
    let args: Vec<String> = env::args().collect();
    match args.get(1).map(String::as_str) {
        Some("creator") => role_creator(&args[2], &args[3], &args[4]),
        Some("opener") => role_opener(&args[2], &args[3], &args[4], &args[5]),
        Some("run") => {
            let rev = &args[2];
            let exe = env::current_exe().expect("current_exe");
            for mode in ["normal", "sigkill"] {
                for iter in 1..=5 {
                    run_one(&exe, rev, mode, iter);
                }
            }
            println!("ALL_PASS rev={rev} (5 normal + 5 sigkill)");
        }
        _ => panic!("usage: run <rev> | creator ... | opener ..."),
    }
}
