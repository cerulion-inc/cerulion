// SPDX-License-Identifier: AGPL-3.0-only
//! Cross-process C-ABI regression tests for two Nav2 deterministic replay
//! requirements (runs without ROS 2 installed):
//!
//! 1. `tf2_ros::TransformListener` internal node-name normalization
//!    (`transform_listener_impl_<hex>` in root and non-root namespaces,
//!    multiple listeners in one process, edit replay, non-hex suffix
//!    preservation, and genuine node/namespace mismatch refusal).
//! 2. `rclcpp::MultiThreadedExecutor`-style shared wait-set recording and
//!    replay (multiple concurrent worker threads serializing `rmw_wait` on one
//!    shared `rmw_wait_set_t` behind a `wait_mutex`, publishing while a
//!    sibling is in `rmw_wait` or running another callback, leftover ready
//!    take before a worker's first wait, deterministic repeated replay,
//!    divergence culprit naming, edit replay without deadlock, and continued
//!    refusal of unwaited thread-pool workers).

#![cfg(unix)]

use std::collections::VecDeque;
use std::ffi::CString;
use std::fs::{self, File};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::ptr::null_mut;
use std::sync::atomic::{AtomicBool, AtomicI64, AtomicU32, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::testing::IsolatedRoot;
use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::*;
use serde_json::Value;
use serial_test::serial;

const CASE_ENV: &str = "CER_RMW_MT_XPROC_CASE";
const HEX_TAG_ENV: &str = "CER_RMW_MT_HEX_TAG";
const MUTATE_ENV: &str = "CER_RMW_MT_MUTATE";
const MARKER_DIR_ENV: &str = "CER_RMW_MT_MARKERS";
const TRACE_ENV: &str = "CER_RMW_MT_TRACE_OUT";
const RECORD_ENV: &str = "CERULION_RMW_DELIVERY_LOG";
const REPLAY_ENV: &str = "CERULION_RMW_REPLAY";
const REPLAY_MODE_ENV: &str = "CERULION_RMW_REPLAY_MODE";

static INTERRUPTED: AtomicBool = AtomicBool::new(false);

extern "C" fn on_sigint(_: libc::c_int) {
    INTERRUPTED.store(true, Ordering::Relaxed);
}

struct ChildGuard(Child);

impl Drop for ChildGuard {
    fn drop(&mut self) {
        if self.0.try_wait().is_ok_and(|s| s.is_none()) {
            let _ = self.0.kill();
        }
        let _ = self.0.wait();
    }
}

struct Fixture {
    path: PathBuf,
    _root: IsolatedRoot,
    count: AtomicU32,
}

impl Fixture {
    fn new(tag: &str) -> Self {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        let path = std::env::temp_dir().join(format!(
            "rmw-mt-{tag}-{}-{}",
            std::process::id(),
            NEXT.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&path).unwrap();
        let root = IsolatedRoot::mint("rmt");
        fs::create_dir(path.join("config")).unwrap();
        fs::write(
            path.join("config/iceoryx2.toml"),
            format!(
                "[global]\nroot-path = {:?}\nprefix = {:?}\n",
                root.root, root.prefix
            ),
        )
        .unwrap();
        Self {
            path,
            _root: root,
            count: AtomicU32::new(0),
        }
    }

    fn spawn(&self, case: &str, extra_env: &[(&str, String)]) -> (ChildGuard, PathBuf, PathBuf) {
        let i = self.count.fetch_add(1, Ordering::Relaxed);
        let stdout_path = self.path.join(format!("child-{i}-{case}.out"));
        let stderr_path = self.path.join(format!("child-{i}-{case}.err"));
        let mut cmd = Command::new(std::env::current_exe().unwrap());
        cmd.args([
            "--exact",
            "child_mt_rmw_process",
            "--ignored",
            "--nocapture",
            "--test-threads=1",
        ])
        .current_dir(&self.path)
        .env(CASE_ENV, case)
        .env_remove(HEX_TAG_ENV)
        .env_remove(MUTATE_ENV)
        .env_remove(MARKER_DIR_ENV)
        .env_remove(TRACE_ENV)
        .env_remove(RECORD_ENV)
        .env_remove(REPLAY_ENV)
        .env_remove(REPLAY_MODE_ENV)
        .stdout(Stdio::from(File::create(&stdout_path).unwrap()))
        .stderr(Stdio::from(File::create(&stderr_path).unwrap()));
        for (k, v) in extra_env {
            cmd.env(k, v);
        }
        (ChildGuard(cmd.spawn().unwrap()), stdout_path, stderr_path)
    }

    fn wait_child(
        case: &str,
        child: &mut ChildGuard,
        stdout_path: &Path,
        stderr_path: &Path,
        expect_success: bool,
    ) -> (String, String) {
        let deadline = Instant::now() + Duration::from_secs(20);
        let status = loop {
            if let Some(status) = child.0.try_wait().unwrap() {
                break status;
            }
            assert!(
                Instant::now() < deadline,
                "{case} timed out\nstdout:\n{}\nstderr:\n{}",
                fs::read_to_string(stdout_path).unwrap_or_default(),
                fs::read_to_string(stderr_path).unwrap_or_default()
            );
            std::thread::yield_now();
        };
        let stdout = fs::read_to_string(stdout_path).unwrap_or_default();
        let stderr = fs::read_to_string(stderr_path).unwrap_or_default();
        assert_eq!(
            status.success(),
            expect_success,
            "{case}: status={status:?}, expected success={expect_success}\nstdout:\n{stdout}\nstderr:\n{stderr}"
        );
        (stdout, stderr)
    }

    fn run_expect(
        &self,
        case: &str,
        extra_env: &[(&str, String)],
        expect_success: bool,
    ) -> (String, String) {
        let (mut child, out, err) = self.spawn(case, extra_env);
        Self::wait_child(case, &mut child, &out, &err, expect_success)
    }

    fn record(&self, case: &str, extra_env: &[(&str, String)]) -> PathBuf {
        let dir = self
            .path
            .join(format!("logs-{}", self.count.load(Ordering::Relaxed)));
        let mut env = vec![(RECORD_ENV, dir.display().to_string())];
        env.extend(extra_env.iter().cloned());
        self.run_expect(case, &env, true);
        self.single_log(&dir)
    }

    fn record_with_producer(
        &self,
        case: &str,
        producer_case: &str,
        extra_env: &[(&str, String)],
    ) -> PathBuf {
        let seq = self.count.load(Ordering::Relaxed);
        let dir = self.path.join(format!("logs-{seq}"));
        let markers = self.path.join(format!("markers-{seq}"));
        fs::create_dir(&markers).unwrap();
        let marker_str = markers.display().to_string();

        let (mut prod, prod_out, prod_err) =
            self.spawn(producer_case, &[(MARKER_DIR_ENV, marker_str.clone())]);

        let mut env = vec![
            (RECORD_ENV, dir.display().to_string()),
            (MARKER_DIR_ENV, marker_str),
        ];
        env.extend(extra_env.iter().cloned());
        let (mut rec, rec_out, rec_err) = self.spawn(case, &env);

        Self::wait_child(case, &mut rec, &rec_out, &rec_err, true);
        Self::wait_child(producer_case, &mut prod, &prod_out, &prod_err, true);
        self.single_log(&dir)
    }

    fn single_log(&self, dir: &Path) -> PathBuf {
        let logs: Vec<_> = fs::read_dir(dir)
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.to_string_lossy().ends_with(".rdl.mcap"))
            .collect();
        assert_eq!(
            logs.len(),
            1,
            "expected 1 log in {}, got {logs:?}",
            dir.display()
        );
        logs.into_iter().next().unwrap()
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn append_suffix(path: &Path, suffix: &str) -> PathBuf {
    let mut s = path.as_os_str().to_os_string();
    s.push(suffix);
    PathBuf::from(s)
}

fn read_verdict(log: &Path) -> Value {
    let path = append_suffix(log, ".verdict.json");
    serde_json::from_reader(
        File::open(&path).unwrap_or_else(|e| panic!("missing verdict {}: {e}", path.display())),
    )
    .unwrap()
}

fn read_edit_report(log: &Path) -> Value {
    let path = append_suffix(log, ".edit.json");
    serde_json::from_reader(
        File::open(&path).unwrap_or_else(|e| panic!("missing edit report {}: {e}", path.display())),
    )
    .unwrap()
}

fn touch_marker(name: &str) {
    if let Ok(dir) = std::env::var(MARKER_DIR_ENV) {
        fs::write(Path::new(&dir).join(name), b"1").unwrap();
    }
}

fn wait_marker(name: &str) {
    let dir = std::env::var(MARKER_DIR_ENV).expect("marker dir env");
    let path = Path::new(&dir).join(name);
    let deadline = Instant::now() + Duration::from_secs(10);
    while !path.exists() {
        assert!(
            Instant::now() < deadline,
            "timed out waiting for marker {name}"
        );
        std::thread::yield_now();
    }
}

/// Thread-safe trace collector written to `CER_RMW_MT_TRACE_OUT` so tests can
/// assert exact literal delivered inputs and published outputs.
struct TraceLog {
    entries: Mutex<Vec<String>>,
}

impl TraceLog {
    fn new() -> Arc<Self> {
        Arc::new(Self {
            entries: Mutex::new(Vec::new()),
        })
    }

    fn push(&self, kind: &str, topic: &str, val: i64) {
        self.entries
            .lock()
            .unwrap()
            .push(format!("{kind}:{topic}:{val}"));
    }

    fn flush_env(&self) {
        if let Ok(path) = std::env::var(TRACE_ENV) {
            let lines = self.entries.lock().unwrap().join("\n");
            fs::write(path, lines).unwrap();
        }
    }
}

fn read_trace_values(path: &Path, kind: &str, topic: &str) -> Vec<i64> {
    let prefix = format!("{kind}:{topic}:");
    fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("missing trace {}: {e}", path.display()))
        .lines()
        .filter_map(|line| line.strip_prefix(&prefix))
        .map(|s| s.parse::<i64>().unwrap())
        .collect()
}

fn verdict_ready(verdict_path: &Path) -> bool {
    File::open(verdict_path)
        .ok()
        .and_then(|f| serde_json::from_reader::<_, Value>(f).ok())
        .is_some_and(|v| v["verdict"].as_str().is_some_and(|s| s != "running"))
}

/// In verify replay, drain any trailing recorded timeout waits until the
/// player writes its final verdict (no longer `"running"`).
unsafe fn drain_until_verdict(ws: *mut ffi::rmw_wait_set_t, subs: &[*mut ffi::rmw_subscription_t]) {
    let Ok(log_str) = std::env::var(REPLAY_ENV) else {
        return;
    };
    let verdict_path = append_suffix(Path::new(&log_str), ".verdict.json");
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let _ = wait_subs(ws, subs, 10);
        if verdict_ready(&verdict_path) || Instant::now() >= deadline {
            return;
        }
    }
}

fn qos() -> ffi::rmw_qos_profile_t {
    ffi::rmw_qos_profile_t {
        history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth: 16,
        reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        durability: ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE,
        deadline: ffi::rmw_time_t { sec: 0, nsec: 0 },
        lifespan: ffi::rmw_time_t { sec: 0, nsec: 0 },
        liveliness: ffi::RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
        liveliness_lease_duration: ffi::rmw_time_t { sec: 0, nsec: 0 },
        avoid_ros_namespace_conventions: false,
    }
}

fn int64_ts() -> *const ffi::rosidl_message_type_support_t {
    let member = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMember {
            name_: c"data".as_ptr(),
            type_id_: rmw_cerulion::type_bridge::ros_type::INT64,
            offset_: 0,
            ..Default::default()
        },
    ));
    let metadata = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: c"std_msgs__msg".as_ptr(),
            message_name_: c"Int64".as_ptr(),
            member_count_: 1,
            size_of_: 8,
            members_: member,
            ..Default::default()
        },
    ));
    Box::leak(Box::new(ffi::rosidl_message_type_support_t {
        typesupport_identifier: c"rosidl_typesupport_introspection_c".as_ptr(),
        data: std::ptr::from_ref(metadata).cast(),
        ..Default::default()
    }))
}

#[derive(Clone, Copy)]
struct SendPtr<T>(*mut T);
impl<T> SendPtr<T> {
    fn get(self) -> *mut T {
        self.0
    }
}
// SAFETY: test-only wrapper for passing RMW handles to worker threads in the
// same process; every RMW entity is internally mutex-guarded and lives until
// all worker threads are joined.
unsafe impl<T> Send for SendPtr<T> {}
unsafe impl<T> Sync for SendPtr<T> {}

unsafe fn init_context() -> (ffi::rmw_init_options_t, ffi::rmw_context_t) {
    let mut options: ffi::rmw_init_options_t = std::mem::zeroed();
    let mut context: ffi::rmw_context_t = std::mem::zeroed();
    assert_eq!(
        rmw_init_options_init(&mut options, std::mem::zeroed()),
        RMW_RET_OK
    );
    assert_eq!(rmw_init(&options, &mut context), RMW_RET_OK);
    (options, context)
}

unsafe fn make_node(ctx: &mut ffi::rmw_context_t, name: &str, ns: &str) -> *mut ffi::rmw_node_t {
    let c_name = CString::new(name).unwrap();
    let c_ns = CString::new(ns).unwrap();
    rmw_create_node(ctx, c_name.as_ptr(), c_ns.as_ptr())
}

unsafe fn make_sub(
    node: *const ffi::rmw_node_t,
    topic: &str,
    ts: *const ffi::rosidl_message_type_support_t,
) -> *mut ffi::rmw_subscription_t {
    let c_topic = CString::new(topic).unwrap();
    let opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
    let sub = rmw_create_subscription(node, ts, c_topic.as_ptr(), &qos(), &opts);
    assert!(!sub.is_null(), "create_subscription({topic}) failed");
    sub
}

unsafe fn make_pub(
    node: *const ffi::rmw_node_t,
    topic: &str,
    ts: *const ffi::rosidl_message_type_support_t,
) -> *mut ffi::rmw_publisher_t {
    let c_topic = CString::new(topic).unwrap();
    let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
    let pub_ = rmw_create_publisher(node, ts, c_topic.as_ptr(), &qos(), &opts);
    assert!(!pub_.is_null(), "create_publisher({topic}) failed");
    pub_
}

unsafe fn publish_i64(pub_: *const ffi::rmw_publisher_t, value: i64) {
    let msg = value;
    assert_eq!(
        rmw_publish(pub_, std::ptr::from_ref(&msg).cast(), null_mut()),
        RMW_RET_OK
    );
}

unsafe fn take_i64(sub: *const ffi::rmw_subscription_t) -> Option<i64> {
    let mut msg: i64 = 0;
    let mut taken = false;
    assert_eq!(
        rmw_take(
            sub,
            std::ptr::from_mut(&mut msg).cast(),
            &mut taken,
            null_mut(),
        ),
        RMW_RET_OK
    );
    taken.then_some(msg)
}

unsafe fn wait_subs_and_guards(
    ws: *mut ffi::rmw_wait_set_t,
    subs: &[*mut ffi::rmw_subscription_t],
    guards: &[*mut ffi::rmw_guard_condition_t],
    timeout_ms: Option<u64>,
) -> (i32, Vec<usize>, Vec<usize>) {
    let mut sub_ptrs: Vec<*mut std::ffi::c_void> = subs.iter().map(|s| (**s).data).collect();
    let mut gc_ptrs: Vec<*mut std::ffi::c_void> = guards.iter().map(|g| (**g).data).collect();
    let mut sub_arr = ffi::rmw_subscriptions_t {
        subscriber_count: sub_ptrs.len(),
        subscribers: if sub_ptrs.is_empty() {
            null_mut()
        } else {
            sub_ptrs.as_mut_ptr()
        },
    };
    let mut gc_arr = ffi::rmw_guard_conditions_t {
        guard_condition_count: gc_ptrs.len(),
        guard_conditions: if gc_ptrs.is_empty() {
            null_mut()
        } else {
            gc_ptrs.as_mut_ptr()
        },
    };
    let mut srv_arr = ffi::rmw_services_t {
        service_count: 0,
        services: null_mut(),
    };
    let mut cli_arr = ffi::rmw_clients_t {
        client_count: 0,
        clients: null_mut(),
    };
    let mut ev_arr = ffi::rmw_events_t {
        event_count: 0,
        events: null_mut(),
    };
    let timeout = timeout_ms.map(|ms| ffi::rmw_time_t {
        sec: ms / 1000,
        nsec: (ms % 1000) * 1_000_000,
    });
    let timeout_ptr = timeout
        .as_ref()
        .map_or(std::ptr::null(), std::ptr::from_ref);
    let ret = rmw_wait(
        &mut sub_arr,
        &mut gc_arr,
        &mut srv_arr,
        &mut cli_arr,
        &mut ev_arr,
        ws,
        timeout_ptr,
    );
    let ready_subs: Vec<usize> = sub_ptrs
        .iter()
        .enumerate()
        .filter_map(|(i, p)| (!p.is_null()).then_some(i))
        .collect();
    let ready_gcs: Vec<usize> = gc_ptrs
        .iter()
        .enumerate()
        .filter_map(|(i, p)| (!p.is_null()).then_some(i))
        .collect();
    (ret, ready_subs, ready_gcs)
}

unsafe fn wait_subs(
    ws: *mut ffi::rmw_wait_set_t,
    subs: &[*mut ffi::rmw_subscription_t],
    timeout_ms: u64,
) -> (i32, Vec<usize>) {
    let mut ptrs: Vec<*mut std::ffi::c_void> = subs.iter().map(|s| (**s).data).collect();
    let mut sub_arr = ffi::rmw_subscriptions_t {
        subscriber_count: ptrs.len(),
        subscribers: ptrs.as_mut_ptr(),
    };
    let mut gc_arr = ffi::rmw_guard_conditions_t {
        guard_condition_count: 0,
        guard_conditions: null_mut(),
    };
    let mut srv_arr = ffi::rmw_services_t {
        service_count: 0,
        services: null_mut(),
    };
    let mut cli_arr = ffi::rmw_clients_t {
        client_count: 0,
        clients: null_mut(),
    };
    let mut ev_arr = ffi::rmw_events_t {
        event_count: 0,
        events: null_mut(),
    };
    let timeout = ffi::rmw_time_t {
        sec: timeout_ms / 1000,
        nsec: (timeout_ms % 1000) * 1_000_000,
    };
    let ret = rmw_wait(
        &mut sub_arr,
        &mut gc_arr,
        &mut srv_arr,
        &mut cli_arr,
        &mut ev_arr,
        ws,
        &timeout,
    );
    let ready: Vec<usize> = ptrs
        .iter()
        .enumerate()
        .filter_map(|(i, p)| (!p.is_null()).then_some(i))
        .collect();
    (ret, ready)
}

/// Wait until a publisher sees `want` matched subscribers, bounded by deadline.
unsafe fn wait_matched(pub_: *const ffi::rmw_publisher_t, want: usize) {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let mut count = 0usize;
        assert_eq!(
            rmw_publisher_count_matched_subscriptions(pub_, &mut count),
            RMW_RET_OK
        );
        if count >= want {
            return;
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for {want} matched subscribers (got {count})"
        );
        std::thread::yield_now();
    }
}

#[test]
#[ignore = "spawned per child scenario"]
fn child_mt_rmw_process() {
    let Ok(case) = std::env::var(CASE_ENV) else {
        return;
    };
    // SAFETY: isolated child process executing RMW C ABI scenarios.
    unsafe {
        libc::signal(libc::SIGINT, on_sigint as *const () as libc::sighandler_t);
        match case.as_str() {
            "tf2_single" => run_tf2_single(),
            "produce_tf2_single" => produce_tf2_single(),
            "tf2_multi_ns" => run_tf2_multi_ns(),
            "produce_tf2_multi_ns" => produce_tf2_multi_ns(),
            "tf2_custom_node" => run_tf2_custom_node(),
            "tf2_ns_mismatch" => run_tf2_ns_mismatch(),
            "tf2_extra_listener" => run_tf2_extra_listener(),
            "mt_shared_ws" => run_mt_shared_ws(),
            "produce_mt_shared_ws" => produce_mt_shared_ws(),
            "mt_multi_sub_clock" => run_mt_multi_sub_clock(),
            "produce_mt_multi_sub_clock" => produce_mt_multi_sub_clock(),
            "mt_leftover_take" => run_mt_leftover_take(),
            "produce_mt_leftover" => produce_mt_leftover(),
            "mt_sibling_timer" => run_mt_sibling_timer(),
            "produce_mt_sibling_timer" => produce_mt_sibling_timer(),
            "mt_mixer" => run_mt_mixer(),
            "produce_mt_mixer" => produce_mt_mixer(),
            "mt_handoff_race" => run_mt_handoff_race(),
            "produce_mt_handoff_race" => produce_mt_handoff_race(),
            "mt_timer_sub_wipe" => run_mt_timer_sub_wipe(),
            "produce_mt_timer_sub_wipe" => produce_mt_timer_sub_wipe(),
            "mt_independent_timer" => run_mt_independent_timer(),
            "produce_mt_independent_timer" => produce_mt_independent_timer(),
            "mt_unwaited_taker" => run_mt_unwaited_taker(),
            "produce_mt_unwaited_taker" => produce_mt_unwaited_taker(),
            other => panic!("unknown child case: {other}"),
        }
    }
}

// ---------------------------------------------------------------------------
// Catch 1: tf2_ros::TransformListener node-name normalization
// ---------------------------------------------------------------------------

unsafe fn produce_tf2_single() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "tf_broadcaster", "/");
    let pub_ = make_pub(node, "/tf", ts);
    wait_matched(pub_, 1);
    for round in 1..=6i64 {
        publish_i64(pub_, round * 10);
    }
    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_tf2_single() {
    let recording = std::env::var_os(RECORD_ENV).is_some();
    let hex = std::env::var(HEX_TAG_ENV).unwrap_or_else(|_| "555556a4a180".into());
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let planner = make_node(&mut ctx, "planner_server", "/");
    assert!(!planner.is_null());
    let listener = make_node(&mut ctx, &format!("transform_listener_impl_{hex}"), "/");
    assert!(!listener.is_null(), "normalized tf2 listener must succeed");

    let tf_sub = make_sub(listener, "/tf", ts);
    let out_pub = make_pub(planner, "/out", ts);
    let ws = rmw_create_wait_set(&mut ctx, 4);
    assert!(!ws.is_null());

    let trace = TraceLog::new();
    let mut got = 0usize;
    let deadline = Instant::now() + Duration::from_secs(10);
    while got < 6 {
        let (ret, ready) = wait_subs(ws, &[tf_sub], 50);
        if ret == RMW_RET_OK && !ready.is_empty() {
            while let Some(val) = take_i64(tf_sub) {
                trace.push("take", "/tf", val);
                publish_i64(out_pub, val + 1);
                trace.push("pub", "/out", val + 1);
                got += 1;
                if got == 6 {
                    break;
                }
            }
        }
        assert!(
            Instant::now() < deadline,
            "timed out after {got}/6 messages"
        );
    }
    trace.flush_env();
    if recording {
        touch_marker("done");
    } else {
        drain_until_verdict(ws, &[tf_sub]);
    }

    assert_eq!(rmw_destroy_publisher(planner, out_pub), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(listener, tf_sub), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(listener), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(planner), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_tf2_multi_ns() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "tf_broadcaster", "/");
    let pub_ = make_pub(node, "/tf", ts);
    wait_matched(pub_, 3);
    for round in 1..=4i64 {
        publish_i64(pub_, round);
    }
    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_tf2_multi_ns() {
    let recording = std::env::var_os(RECORD_ENV).is_some();
    let edit_mode = std::env::var(REPLAY_MODE_ENV).ok().as_deref() == Some("edit");
    let tag = std::env::var(HEX_TAG_ENV).unwrap_or_else(|_| "55550000".into());
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let ctrl = make_node(&mut ctx, "controller_server", "/");
    let l0 = make_node(&mut ctx, &format!("transform_listener_impl_{tag}1001"), "/");
    let l1 = make_node(&mut ctx, &format!("transform_listener_impl_{tag}1002"), "/");
    let l_ns = make_node(
        &mut ctx,
        &format!("transform_listener_impl_{tag}2001"),
        "/global_costmap",
    );
    assert!(!ctrl.is_null() && !l0.is_null() && !l1.is_null() && !l_ns.is_null());

    let sub0 = make_sub(l0, "/tf", ts);
    let sub1 = make_sub(l1, "/tf", ts);
    let sub_ns = make_sub(l_ns, "/tf", ts);
    let pub0 = make_pub(l0, "/out_0", ts);
    let pub1 = make_pub(l1, "/out_1", ts);
    let pub_ns = make_pub(l_ns, "/out_ns", ts);
    let ws = rmw_create_wait_set(&mut ctx, 8);
    let subs = [sub0, sub1, sub_ns];
    let pubs = [pub0, pub1, pub_ns];
    let pub_names = ["/out_0", "/out_1", "/out_ns"];
    let offsets = [100i64, 200, 300];
    let mut received = [0usize; 3];
    let rounds = 4usize;
    let trace = TraceLog::new();

    let deadline = Instant::now() + Duration::from_secs(10);
    while received.iter().any(|&c| c < rounds) {
        let (ret, ready) = wait_subs(ws, &subs, 50);
        if ret == RMW_RET_OK {
            for idx in ready {
                while received[idx] < rounds {
                    let Some(v) = take_i64(subs[idx]) else {
                        break;
                    };
                    trace.push("take", pub_names[idx], v);
                    publish_i64(pubs[idx], v + offsets[idx]);
                    trace.push("pub", pub_names[idx], v + offsets[idx]);
                    received[idx] += 1;
                }
            }
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for multi-listener messages, received={received:?}"
        );
    }
    trace.flush_env();
    if recording {
        touch_marker("done");
    } else if edit_mode {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !INTERRUPTED.load(Ordering::Relaxed) && Instant::now() < deadline {
            let _ = wait_subs(ws, &subs, 20);
        }
    } else {
        drain_until_verdict(ws, &subs);
    }

    for (n, s, p) in [(l0, sub0, pub0), (l1, sub1, pub1), (l_ns, sub_ns, pub_ns)] {
        assert_eq!(rmw_destroy_subscription(n, s), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(n, p), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(n), RMW_RET_OK);
    }
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(ctrl), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_tf2_custom_node() {
    let name =
        std::env::var(HEX_TAG_ENV).unwrap_or_else(|_| "transform_listener_impl_custom".into());
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, &name, "/");
    assert!(!node.is_null(), "rmw_create_node refused");
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_tf2_ns_mismatch() {
    let ns = std::env::var(HEX_TAG_ENV).unwrap_or_else(|_| "/global_costmap".into());
    let hex = if ns == "/global_costmap" {
        "555500001111"
    } else {
        "555500002222"
    };
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, &format!("transform_listener_impl_{hex}"), &ns);
    assert!(!node.is_null(), "rmw_create_node refused");
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_tf2_extra_listener() {
    let count: usize = std::env::var(HEX_TAG_ENV)
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(1);
    let (mut opts, mut ctx) = init_context();
    let mut nodes = Vec::new();
    for i in 0..count {
        let node = make_node(
            &mut ctx,
            &format!("transform_listener_impl_55550000{:04x}", i + 1),
            "/",
        );
        assert!(!node.is_null(), "rmw_create_node refused");
        nodes.push(node);
    }
    for n in nodes {
        assert_eq!(rmw_destroy_node(n), RMW_RET_OK);
    }
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

// ---------------------------------------------------------------------------
// Catch 2: rclcpp::MultiThreadedExecutor shared wait-set replay
// ---------------------------------------------------------------------------

unsafe fn produce_mt_shared_ws() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "bt_stimulus", "/");
    let pub_a = make_pub(node, "/in_a", ts);
    let pub_b = make_pub(node, "/in_b", ts);
    wait_matched(pub_a, 1);
    wait_matched(pub_b, 1);
    wait_marker("workers_started");
    // Send pair 1 staggered so Worker A holds cbA open while Worker B enters
    // rmw_wait on the SAME wait set and runs cbB concurrently.
    publish_i64(pub_a, 10);
    wait_marker("cb_a_entered");
    publish_i64(pub_b, 100);
    wait_marker("overlap_reached");
    for round in 2..=4i64 {
        publish_i64(pub_a, round * 10);
        publish_i64(pub_b, round * 100);
    }
    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_mt_shared_ws() {
    let recording = std::env::var_os(RECORD_ENV).is_some();
    let edit_mode = std::env::var(REPLAY_MODE_ENV).ok().as_deref() == Some("edit");
    let mutate = std::env::var(MUTATE_ENV).ok().as_deref() == Some("1");
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();

    let node = make_node(&mut ctx, "bt_navigator", "/");
    assert!(!node.is_null());
    let sub_a = make_sub(node, "/in_a", ts);
    let sub_b = make_sub(node, "/in_b", ts);
    let pub_a = make_pub(node, "/out_a", ts);
    let pub_b = make_pub(node, "/out_b", ts);
    let ws = rmw_create_wait_set(&mut ctx, 8);
    assert!(!ws.is_null());

    let total_msgs = 8usize;
    let wait_mutex = Arc::new(Mutex::new(VecDeque::<usize>::new()));
    let done_count = Arc::new(AtomicUsize::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let started_marked = Arc::new(AtomicBool::new(false));
    let worker_waits = Arc::new([AtomicUsize::new(0), AtomicUsize::new(0)]);
    let overlap_state = Arc::new((Mutex::new((false, false)), Condvar::new()));
    // Model rclcpp's two MutuallyExclusive callback groups (one for /in_a, one
    // for /in_b): callbacks on /in_a and /in_b run concurrently across workers,
    // while two callbacks on the same subscription never overtake each other.
    let cb_group_locks = Arc::new([Mutex::new(()), Mutex::new(())]);

    let subs = [SendPtr(sub_a), SendPtr(sub_b)];
    let pubs = [SendPtr(pub_a), SendPtr(pub_b)];
    let ws_ptr = SendPtr(ws);
    let trace = TraceLog::new();
    let verdict_path: Arc<Option<PathBuf>> = Arc::new(
        (!recording && !edit_mode)
            .then(|| std::env::var(REPLAY_ENV).ok())
            .flatten()
            .map(|p| append_suffix(Path::new(&p), ".verdict.json")),
    );

    let mut workers = Vec::new();
    for worker_id in 0..2usize {
        let wait_mutex = Arc::clone(&wait_mutex);
        let done_count = Arc::clone(&done_count);
        let stop = Arc::clone(&stop);
        let started_marked = Arc::clone(&started_marked);
        let worker_waits = Arc::clone(&worker_waits);
        let overlap_state = Arc::clone(&overlap_state);
        let cb_group_locks = Arc::clone(&cb_group_locks);
        let trace = Arc::clone(&trace);
        let verdict_path = Arc::clone(&verdict_path);
        workers.push(std::thread::spawn(move || {
            let sub_slice = [subs[0].get(), subs[1].get()];
            let deadline = Instant::now() + Duration::from_secs(12);
            while Instant::now() < deadline {
                if stop.load(Ordering::Acquire) {
                    match verdict_path.as_ref() {
                        Some(vp) if verdict_ready(vp) => break,
                        None => break,
                        Some(_) => {}
                    }
                }
                let picked = {
                    let mut ready_q = wait_mutex.lock().unwrap();
                    if let Some(idx) = ready_q.pop_front() {
                        Some(idx)
                    } else {
                        worker_waits[worker_id].fetch_add(1, Ordering::AcqRel);
                        if recording && !started_marked.swap(true, Ordering::AcqRel) {
                            touch_marker("workers_started");
                        }
                        if recording {
                            let (lock, cv) = &*overlap_state;
                            let mut st = lock.lock().unwrap();
                            if st.0 && !st.1 {
                                st.1 = true;
                                cv.notify_all();
                            }
                        }
                        let (ret, ready) = wait_subs(ws_ptr.get(), &sub_slice, 20);
                        if ret == RMW_RET_OK {
                            for idx in ready {
                                ready_q.push_back(idx);
                            }
                        }
                        ready_q.pop_front()
                    }
                };
                let Some(idx) = picked else {
                    if edit_mode && INTERRUPTED.load(Ordering::Relaxed) {
                        break;
                    }
                    std::thread::yield_now();
                    continue;
                };
                // Outside wait_mutex: acquire this subscription's MutuallyExclusive
                // callback group, take, and execute callback. During recording,
                // use try_lock so a sibling worker that observed a duplicate
                // readiness for /in_a while cbA(10) is waiting for overlap
                // yields back into rmw_wait instead of deadlocking for 5 s.
                let _group_guard = if recording {
                    match cb_group_locks[idx].try_lock() {
                        Ok(guard) => guard,
                        Err(std::sync::TryLockError::WouldBlock) => {
                            std::thread::yield_now();
                            continue;
                        }
                        Err(std::sync::TryLockError::Poisoned(e)) => {
                            panic!("cb_group_lock poisoned: {e}");
                        }
                    }
                } else {
                    cb_group_locks[idx].lock().unwrap()
                };
                if let Some(val) = take_i64(sub_slice[idx]) {
                    trace.push("take", if idx == 0 { "/in_a" } else { "/in_b" }, val);
                    if recording && idx == 0 && val == 10 {
                        // Hold callback A open until sibling worker enters
                        // rmw_wait on the SAME wait set, then publish while
                        // sibling is in rmw_wait or running cbB.
                        {
                            let (lock, cv) = &*overlap_state;
                            let mut st = lock.lock().unwrap();
                            st.0 = true;
                            cv.notify_all();
                        }
                        touch_marker("cb_a_entered");
                        let (lock, cv) = &*overlap_state;
                        let mut st = lock.lock().unwrap();
                        let d = Instant::now() + Duration::from_secs(5);
                        while !st.1 && Instant::now() < d {
                            st = cv.wait_timeout(st, Duration::from_millis(20)).unwrap().0;
                        }
                        assert!(
                            st.1,
                            "recording overlap was never reached: sibling worker did not enter rmw_wait while cbA(10) held /in_a"
                        );
                        trace.push("overlap", "shared_ws", 1);
                        touch_marker("overlap_reached");
                    }
                    let out_val = if idx == 1 && mutate && val == 200 {
                        val + 999
                    } else {
                        val + if idx == 0 { 1 } else { 2 }
                    };
                    publish_i64(pubs[idx].get(), out_val);
                    trace.push("pub", if idx == 0 { "/out_a" } else { "/out_b" }, out_val);
                    let prev = done_count.fetch_add(1, Ordering::AcqRel);
                    if !edit_mode && prev + 1 >= total_msgs {
                        stop.store(true, Ordering::Release);
                    }
                }
            }
        }));
    }

    for w in workers {
        w.join().unwrap();
    }
    trace.flush_env();
    assert_eq!(
        done_count.load(Ordering::Acquire),
        total_msgs,
        "all {total_msgs} messages must be processed"
    );
    if recording {
        assert!(
            worker_waits[0].load(Ordering::Acquire) > 0
                && worker_waits[1].load(Ordering::Acquire) > 0,
            "anti-vacuity: BOTH workers must wait on the shared wait set: {:?}",
            worker_waits
        );
        touch_marker("done");
    } else if !edit_mode {
        drain_until_verdict(ws, &[sub_a, sub_b]);
        if let Some(vp) = verdict_path.as_ref() {
            assert!(
                verdict_ready(vp),
                "timed out waiting for replay verdict at {}",
                vp.display()
            );
        }
    }

    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_multi_sub_clock() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "multi_sub_stim", "/");
    let pub_a = make_pub(node, "/in_a", ts);
    let pub_b = make_pub(node, "/in_b", ts);
    let pub_c = make_pub(node, "/in_c", ts);
    let pub_clock = make_pub(node, "/clock", ts);
    wait_matched(pub_a, 1);
    wait_matched(pub_b, 1);
    wait_matched(pub_c, 1);
    wait_matched(pub_clock, 1);
    wait_marker("ready");
    publish_i64(pub_b, 10);
    wait_marker("w0_took_b");
    publish_i64(pub_a, 20);
    wait_marker("w1_waited_a");
    publish_i64(pub_c, 100);
    wait_marker("w0_took_c");
    publish_i64(pub_clock, 100);
    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_c), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_mt_multi_sub_clock() {
    let recording = std::env::var_os(RECORD_ENV).is_some();
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "default_group_node", "/");
    assert!(!node.is_null());
    let sub_a = make_sub(node, "/in_a", ts);
    let sub_b = make_sub(node, "/in_b", ts);
    let sub_c = make_sub(node, "/in_c", ts);
    let sub_clock = make_sub(node, "/clock", ts);
    let pub_a = make_pub(node, "/out_a", ts);
    let pub_b = make_pub(node, "/out_b", ts);
    let pub_c = make_pub(node, "/out_c", ts);
    let ws = rmw_create_wait_set(&mut ctx, 8);
    let ws_clock = rmw_create_wait_set(&mut ctx, 4);
    assert!(!ws.is_null() && !ws_clock.is_null());

    // Single default MutuallyExclusive callback group for /in_a, /in_b, /in_c.
    let cb_group_lock = Arc::new(Mutex::new(()));
    let wait_mutex = Arc::new(Mutex::new(()));
    let stage = Arc::new((Mutex::new((false, false, false)), Condvar::new()));
    let stop = Arc::new(AtomicBool::new(false));
    let trace = TraceLog::new();
    let verdict_path: Arc<Option<PathBuf>> = Arc::new(
        (!recording)
            .then(|| std::env::var(REPLAY_ENV).ok())
            .flatten()
            .map(|p| append_suffix(Path::new(&p), ".verdict.json")),
    );

    // Dedicated /clock thread on its own wait set.
    let clk_stage = Arc::clone(&stage);
    let clk_stop = Arc::clone(&stop);
    let clk_vp = Arc::clone(&verdict_path);
    let clk_sub = SendPtr(sub_clock);
    let clk_ws = SendPtr(ws_clock);
    let clk_handle = std::thread::spawn(move || {
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut got_clock = false;
        while Instant::now() < deadline {
            if got_clock && clk_stop.load(Ordering::Acquire) {
                match clk_vp.as_ref() {
                    Some(vp) if verdict_ready(vp) => break,
                    None => break,
                    Some(_) => {}
                }
            }
            let (ret, ready) = wait_subs(clk_ws.get(), &[clk_sub.get()], 20);
            if ret == RMW_RET_OK && !ready.is_empty() {
                if let Some(val) = take_i64(clk_sub.get()) {
                    assert_eq!(val, 100);
                    got_clock = true;
                    let (lock, cv) = &*clk_stage;
                    let mut st = lock.lock().unwrap();
                    st.2 = true;
                    cv.notify_all();
                }
            }
        }
        assert!(got_clock, "clock thread timed out waiting for /clock(100)");
    });

    if recording {
        touch_marker("ready");
    }

    let w1_ws = SendPtr(ws);
    let w1_subs = [SendPtr(sub_a), SendPtr(sub_b), SendPtr(sub_c)];
    let w1_cb_group = Arc::clone(&cb_group_lock);
    let w1_wait_mutex = Arc::clone(&wait_mutex);
    let w1_stage = Arc::clone(&stage);
    let w1_stop = Arc::clone(&stop);
    let w1_vp = Arc::clone(&verdict_path);
    let w1 = std::thread::spawn(move || {
        let sub_slice = [w1_subs[0].get(), w1_subs[1].get(), w1_subs[2].get()];
        if recording {
            let (lock, cv) = &*w1_stage;
            let mut st = lock.lock().unwrap();
            let d = Instant::now() + Duration::from_secs(5);
            while !st.0 && Instant::now() < d {
                st = cv.wait_timeout(st, Duration::from_millis(20)).unwrap().0;
            }
            assert!(st.0, "worker 1 timed out waiting for w0_took_b");
            drop(st);

            let wait_deadline = Instant::now() + Duration::from_secs(5);
            let mut saw_a = false;
            while Instant::now() < wait_deadline {
                let _wm = w1_wait_mutex.lock().unwrap();
                let (ret, ready) = wait_subs(w1_ws.get(), &sub_slice, 20);
                if ret == RMW_RET_OK && ready.contains(&0) {
                    saw_a = true;
                    break;
                }
            }
            assert!(
                saw_a,
                "worker 1 timed out waiting for /in_a(20) on shared wait set"
            );
            touch_marker("w1_waited_a");
            let mut st = lock.lock().unwrap();
            st.1 = true;
            cv.notify_all();
        } else {
            let (lock, cv) = &*w1_stage;
            let mut st = lock.lock().unwrap();
            let d = Instant::now() + Duration::from_secs(5);
            while !st.0 && !w1_stop.load(Ordering::Acquire) && Instant::now() < d {
                st = cv.wait_timeout(st, Duration::from_millis(20)).unwrap().0;
            }
            drop(st);

            let deadline = Instant::now() + Duration::from_secs(10);
            while Instant::now() < deadline {
                if w1_stop.load(Ordering::Acquire) {
                    if let Some(vp) = w1_vp.as_ref() {
                        if verdict_ready(vp) {
                            break;
                        }
                    } else {
                        break;
                    }
                }
                let _g = w1_cb_group.lock().unwrap();
                let _wm = w1_wait_mutex.lock().unwrap();
                let _ = wait_subs(w1_ws.get(), &sub_slice, 20);
            }
        }
    });

    // Worker 0: waits once for [B, C], takes B(10), lets Worker 1 wait for [A],
    // then under the single default callback group lock takes C(100), waits for
    // /clock(100), and takes A(20) without returning to rmw_wait.
    let sub_slice = [sub_a, sub_b, sub_c];
    {
        let wait_deadline = Instant::now() + Duration::from_secs(5);
        let mut ready_ok = false;
        while Instant::now() < wait_deadline {
            let _wm = wait_mutex.lock().unwrap();
            let (ret, ready) = wait_subs(ws, &sub_slice, 20);
            if ret == RMW_RET_OK {
                if recording {
                    if ready.contains(&1) {
                        ready_ok = true;
                        break;
                    }
                } else if !ready.is_empty() {
                    ready_ok = true;
                    break;
                }
            }
        }
        assert!(ready_ok, "worker 0 timed out on initial shared wait");
    }

    {
        let _group = cb_group_lock.lock().unwrap();
        if !recording {
            let (lock, cv) = &*stage;
            let mut st = lock.lock().unwrap();
            st.0 = true;
            cv.notify_all();
        }
        let b1 = take_i64(sub_b).expect("expected /in_b(10)");
        assert_eq!(b1, 10);
        trace.push("take", "/in_b", b1);
        publish_i64(pub_b, b1 + 1);
        trace.push("pub", "/out_b", b1 + 1);

        if recording {
            touch_marker("w0_took_b");
            let (lock, cv) = &*stage;
            {
                let mut st = lock.lock().unwrap();
                st.0 = true;
                cv.notify_all();
            }
            let mut st = lock.lock().unwrap();
            let d = Instant::now() + Duration::from_secs(5);
            while !st.1 && Instant::now() < d {
                st = cv.wait_timeout(st, Duration::from_millis(20)).unwrap().0;
            }
            assert!(st.1, "worker 0 timed out waiting for worker 1 sibling wait");
        }

        let c1 = {
            let d = Instant::now() + Duration::from_secs(5);
            let mut got = None;
            while Instant::now() < d {
                if let Some(v) = take_i64(sub_c) {
                    got = Some(v);
                    break;
                }
                std::thread::yield_now();
            }
            got.expect("expected /in_c(100)")
        };
        assert_eq!(c1, 100);
        trace.push("take", "/in_c", c1);
        publish_i64(pub_c, c1 + 1);
        trace.push("pub", "/out_c", c1 + 1);

        if recording {
            touch_marker("w0_took_c");
            let (lock, cv) = &*stage;
            let mut st = lock.lock().unwrap();
            let d = Instant::now() + Duration::from_secs(5);
            while !st.2 && Instant::now() < d {
                st = cv.wait_timeout(st, Duration::from_millis(20)).unwrap().0;
            }
            assert!(st.2, "worker 0 timed out waiting for /clock(100)");
        }

        let a2 = take_i64(sub_a).expect("expected /in_a(20)");
        assert_eq!(a2, 20);
        trace.push("take", "/in_a", a2);
        publish_i64(pub_a, a2 + 1);
        trace.push("pub", "/out_a", a2 + 1);
    }

    stop.store(true, Ordering::Release);
    if recording {
        touch_marker("done");
    } else {
        drain_until_verdict(ws, &sub_slice);
        if let Some(vp) = verdict_path.as_ref() {
            assert!(
                verdict_ready(vp),
                "timed out waiting for replay verdict at {}",
                vp.display()
            );
        }
    }
    w1.join().unwrap();
    clk_handle.join().unwrap();
    trace.flush_env();

    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_c), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_c), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_leftover() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "bt_stimulus", "/");
    let pub_a = make_pub(node, "/in_a", ts);
    let pub_b = make_pub(node, "/in_b", ts);
    wait_matched(pub_a, 1);
    wait_matched(pub_b, 1);
    publish_i64(pub_a, 11);
    publish_i64(pub_b, 22);
    touch_marker("batch1");
    wait_marker("batch2");
    publish_i64(pub_a, 33);
    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn run_mt_leftover_take() {
    let recording = std::env::var_os(RECORD_ENV).is_some();
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "bt_navigator", "/");
    let sub_a = make_sub(node, "/in_a", ts);
    let sub_b = make_sub(node, "/in_b", ts);
    let pub_a = make_pub(node, "/out_a", ts);
    let pub_b = make_pub(node, "/out_b", ts);
    let ws = rmw_create_wait_set(&mut ctx, 8);

    let trace = TraceLog::new();
    if recording {
        wait_marker("batch1");
        let (ret, ready) = wait_subs(ws, &[sub_a, sub_b], 1000);
        assert_eq!(ret, RMW_RET_OK);
        assert_eq!(ready, vec![0, 1], "both subs must be ready in one wait");
        // Worker 0 takes /in_a and publishes /out_a.
        let va = take_i64(sub_a).expect("take /in_a");
        trace.push("take", "/in_a", va);
        publish_i64(pub_a, va + 1);
        trace.push("pub", "/out_a", va + 1);
        // Worker 1 takes leftover /in_b BEFORE calling rmw_wait, publishes
        // /out_b, and THEN calls rmw_wait on the SAME shared wait set `ws`.
        let sb = SendPtr(sub_b);
        let pb = SendPtr(pub_b);
        let wsp = SendPtr(ws);
        let sa = SendPtr(sub_a);
        let t_w1 = Arc::clone(&trace);
        let w1 = std::thread::spawn(move || {
            let vb = take_i64(sb.get()).expect("leftover take /in_b");
            t_w1.push("take", "/in_b", vb);
            publish_i64(pb.get(), vb + 2);
            t_w1.push("pub", "/out_b", vb + 2);
            touch_marker("batch2");
            let deadline = Instant::now() + Duration::from_secs(5);
            loop {
                let (ret, ready) = wait_subs(wsp.get(), &[sa.get(), sb.get()], 50);
                if ret == RMW_RET_OK && ready.contains(&0) {
                    let va2 = take_i64(sa.get()).expect("take second /in_a");
                    t_w1.push("take", "/in_a", va2);
                    publish_i64(pb.get(), va2 + 3);
                    t_w1.push("pub", "/out_b", va2 + 3);
                    break;
                }
                assert!(
                    Instant::now() < deadline,
                    "timed out waiting for second /in_a"
                );
            }
        });
        w1.join().unwrap();
        trace.flush_env();
        touch_marker("done");
    } else {
        // Replay with 2 worker threads sharing `ws` behind `wait_mutex`.
        let wait_mutex = Arc::new(Mutex::new(VecDeque::<usize>::new()));
        let done = Arc::new(AtomicUsize::new(0));
        let subs = [SendPtr(sub_a), SendPtr(sub_b)];
        let pubs = [SendPtr(pub_a), SendPtr(pub_b)];
        let wsp = SendPtr(ws);
        let verdict_path = Arc::new(append_suffix(
            Path::new(&std::env::var(REPLAY_ENV).unwrap()),
            ".verdict.json",
        ));
        let mut workers = Vec::new();
        for _ in 0..2 {
            let wm = Arc::clone(&wait_mutex);
            let d = Arc::clone(&done);
            let t_w = Arc::clone(&trace);
            let vp = Arc::clone(&verdict_path);
            workers.push(std::thread::spawn(move || {
                let s = [subs[0].get(), subs[1].get()];
                let deadline = Instant::now() + Duration::from_secs(10);
                while Instant::now() < deadline {
                    if d.load(Ordering::Acquire) >= 3 && verdict_ready(&vp) {
                        break;
                    }
                    let picked = {
                        let mut q = wm.lock().unwrap();
                        if let Some(i) = q.pop_front() {
                            Some(i)
                        } else {
                            let (ret, ready) = wait_subs(wsp.get(), &s, 20);
                            if ret == RMW_RET_OK {
                                for i in ready {
                                    q.push_back(i);
                                }
                            }
                            q.pop_front()
                        }
                    };
                    if let Some(i) = picked {
                        if let Some(v) = take_i64(s[i]) {
                            t_w.push("take", if i == 0 { "/in_a" } else { "/in_b" }, v);
                            let (p, p_topic, out) = match (i, v) {
                                (0, 11) => (pubs[0].get(), "/out_a", v + 1),
                                (1, 22) => (pubs[1].get(), "/out_b", v + 2),
                                (0, 33) => (pubs[1].get(), "/out_b", v + 3),
                                other => panic!("unexpected replay take {other:?}"),
                            };
                            publish_i64(p, out);
                            t_w.push("pub", p_topic, out);
                            d.fetch_add(1, Ordering::AcqRel);
                        }
                    } else {
                        std::thread::yield_now();
                    }
                }
            }));
        }
        for w in workers {
            w.join().unwrap();
        }
        trace.flush_env();
        assert_eq!(done.load(Ordering::Acquire), 3);
        drain_until_verdict(ws, &[sub_a, sub_b]);
    }

    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_sibling_timer() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "timer_stimulus", "/");
    let pub_a = make_pub(node, "/in_a", ts);
    let pub_b = make_pub(node, "/in_b", ts);
    wait_matched(pub_a, 1);
    wait_matched(pub_b, 1);
    publish_i64(pub_a, 10);
    wait_marker("timeout_observed");
    publish_i64(pub_b, 100);
    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

/// Regression for sibling timeout preservation: while Worker 0 is busy in
/// `/in_a`'s callback, Worker 1 times out on the shared wait set and runs a
/// non-publishing timer callback that mutates internal state (`timer_bonus = 50`).
/// A subsequent `/in_b` callback publishes `100 + timer_bonus = 150` on `/out_b`.
/// Preserving the sibling timeout boundary ensures replay runs the timer check
/// and publishes `150` identically.
unsafe fn run_mt_sibling_timer() {
    let recording = std::env::var_os(RECORD_ENV).is_some();
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "bt_timer_node", "/");
    let sub_a = make_sub(node, "/in_a", ts);
    let sub_b = make_sub(node, "/in_b", ts);
    let pub_a = make_pub(node, "/out_a", ts);
    let pub_b = make_pub(node, "/out_b", ts);
    let ws = rmw_create_wait_set(&mut ctx, 8);
    let trace = TraceLog::new();

    if recording {
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let (ret, ready) = wait_subs(ws, &[sub_a, sub_b], 50);
            if ret == RMW_RET_OK && ready.contains(&0) {
                break;
            }
            assert!(Instant::now() < deadline, "timed out waiting for /in_a");
        }
        let va = take_i64(sub_a).expect("take /in_a");
        trace.push("take", "/in_a", va);
        // While Worker 0 is STILL inside /in_a's callback (before publishing /out_a
        // and before Worker 0's next wait), Worker 1 times out on the SAME shared
        // wait set and fires a non-publishing timer setting `timer_bonus = 50`.
        let timer_bonus = Arc::new(AtomicUsize::new(0));
        let bonus_w1 = Arc::clone(&timer_bonus);
        let wsp = SendPtr(ws);
        let sa = SendPtr(sub_a);
        let sb = SendPtr(sub_b);
        let w1 = std::thread::spawn(move || {
            let (ret, ready) = wait_subs(wsp.get(), &[sa.get(), sb.get()], 20);
            assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
            assert!(ready.is_empty());
            // Non-publishing timer callback: mutates internal state only.
            bonus_w1.store(50, Ordering::Release);
            touch_marker("timeout_observed");
        });
        w1.join().unwrap();
        publish_i64(pub_a, va + 1);
        trace.push("pub", "/out_a", va + 1);

        // Now receive /in_b and publish `val + timer_bonus = 150`.
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            let (ret, ready) = wait_subs(ws, &[sub_a, sub_b], 50);
            if ret == RMW_RET_OK && ready.contains(&1) {
                let vb = take_i64(sub_b).expect("take /in_b");
                trace.push("take", "/in_b", vb);
                let out = vb + timer_bonus.load(Ordering::Acquire) as i64;
                publish_i64(pub_b, out);
                trace.push("pub", "/out_b", out);
                break;
            }
            assert!(Instant::now() < deadline, "timed out waiting for /in_b");
        }
        trace.flush_env();
        touch_marker("done");
    } else {
        // Replay with a single worker on the shared wait set: when `rmw_wait`
        // returns `RMW_RET_TIMEOUT` after `/in_a` has been processed, the
        // non-publishing timer fires (`timer_bonus = 50`). If the sibling
        // timeout unit had been elided, `timer_bonus` would remain 0 and
        // `/out_b` would publish 100 instead of 150!
        let mut seen_a = false;
        let mut timer_bonus: i64 = 0;
        let mut done_b = false;
        let deadline = Instant::now() + Duration::from_secs(5);
        while !done_b {
            let (ret, ready) = wait_subs(ws, &[sub_a, sub_b], 50);
            if ret == ffi::RMW_RET_TIMEOUT && seen_a {
                timer_bonus = 50;
            } else if ret == RMW_RET_OK {
                for idx in ready {
                    if idx == 0 {
                        if let Some(va) = take_i64(sub_a) {
                            trace.push("take", "/in_a", va);
                            publish_i64(pub_a, va + 1);
                            trace.push("pub", "/out_a", va + 1);
                            seen_a = true;
                        }
                    } else if let Some(vb) = take_i64(sub_b) {
                        trace.push("take", "/in_b", vb);
                        let out = vb + timer_bonus;
                        publish_i64(pub_b, out);
                        trace.push("pub", "/out_b", out);
                        done_b = true;
                    }
                }
            }
            assert!(Instant::now() < deadline, "replay timed out");
        }
        trace.flush_env();
        drain_until_verdict(ws, &[sub_a, sub_b]);
    }

    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_mixer() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "mixer_stimulus", "/");
    let pub_clock = make_pub(node, "/clock", ts);
    let pub_a = make_pub(node, "/a", ts);
    wait_matched(pub_clock, 1);
    wait_matched(pub_a, 1);
    wait_marker("workers_started");

    // Controlled ROS-time schedule with 100 ms timer period:
    // 1. t=50 ms (timer not due) + /a(1): Worker A locks the MutuallyExclusive
    //    callback group (`cb_a_1_entered`) while /clock advances across the
    //    100 ms deadline (t=100 ms, then t=120 ms) and Worker B waits with
    //    /a omitted. Only after Worker A unlocks does Timer #1 fire at 120 ms:
    //    state = (0 + 1) * 1000 + 120 = 1120 (NOT 1100!).
    publish_i64(pub_clock, 50_000_000);
    wait_marker("clock_50");
    publish_i64(pub_a, 1);
    wait_marker("cb_a_1_entered");
    publish_i64(pub_clock, 100_000_000);
    wait_marker("sibling_omitted_at_100");
    publish_i64(pub_clock, 120_000_000);
    wait_marker("sibling_omitted_at_120");
    touch_marker("release_cb_a_1");
    wait_marker("timer_1_done");

    // 2. /a(2) -> state = 1120 + 2 = 1122; t=200 ms -> Timer #2 fires at 200 ms:
    //    state = 1122 * 1000 + 200 = 1_122_200.
    publish_i64(pub_a, 2);
    wait_marker("cb_a_2_done");
    publish_i64(pub_clock, 200_000_000);
    wait_marker("timer_2_done");

    // 3. /a(3) -> state = 1_122_200 + 3 = 1_122_203; t=300 ms -> Timer #3 fires
    //    at 300 ms: state = 1_122_203 * 1000 + 300 = 1_122_203_300.
    publish_i64(pub_a, 3);
    wait_marker("cb_a_3_done");
    publish_i64(pub_clock, 300_000_000);
    wait_marker("timer_3_done");

    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

/// Faithful C-ABI model of `mixer_cpp` running on `rclcpp::MultiThreadedExecutor(2)`:
/// - Separate `/clock` thread updating shared ROS time and triggering the
///   executor's clock-jump guard condition (just like `rclcpp::TimeSource`).
/// - Two worker threads sharing `ws_exec` behind `wait_mutex`.
/// - One `MutuallyExclusive` callback group (`can_be_taken_from`) shared by
///   `/a` and a 10 Hz ROS-time timer (`period = 100_000_000 ns`).
/// - `collect_entities` omits `/a` and `timer` when `can_be_taken_from` is
///   false, sets `timeout_ms = 0` when the timer is already due, and checks
///   the timer immediately after `rmw_wait` (exact `rcl_wait` + `rclcpp`
///   `get_next_ready_executable` behavior).
unsafe fn run_mt_mixer() {
    const TIMER_PERIOD_NS: i64 = 100_000_000;
    const TARGET_TIMERS: usize = 3;

    let recording = std::env::var_os(RECORD_ENV).is_some();
    let mutate = std::env::var(MUTATE_ENV).ok().as_deref() == Some("1");
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "mixer", "/");
    let sub_clock = make_sub(node, "/clock", ts);
    let sub_a = make_sub(node, "/a", ts);
    let pub_out = make_pub(node, "/out", ts);
    let interrupt_gc = rmw_create_guard_condition(&mut ctx);
    assert!(!interrupt_gc.is_null());
    let ws_clock = rmw_create_wait_set(&mut ctx, 4);
    let ws_exec = rmw_create_wait_set(&mut ctx, 8);
    assert!(!ws_clock.is_null() && !ws_exec.is_null());

    let ros_clock_ns = Arc::new(AtomicI64::new(0));
    let timers_done = Arc::new(AtomicUsize::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let can_be_taken_from = Arc::new(AtomicBool::new(true));
    let timer_last_call_ns = Arc::new(AtomicI64::new(0));
    let mixer_state = Arc::new(Mutex::new(0i64));
    let trace = TraceLog::new();
    let started_marked = Arc::new(AtomicBool::new(false));
    let worker_waits = Arc::new([AtomicUsize::new(0), AtomicUsize::new(0)]);
    let verdict_path: Arc<Option<PathBuf>> = Arc::new(
        (!recording)
            .then(|| std::env::var(REPLAY_ENV).ok())
            .flatten()
            .map(|p| append_suffix(Path::new(&p), ".verdict.json")),
    );

    #[derive(Default)]
    struct SharedWaitSet {
        timer_ready: bool,
        sub_a_ready: bool,
    }
    #[derive(Clone, Copy)]
    enum Exec {
        Timer,
        SubA,
    }
    let wait_mutex = Arc::new(Mutex::new(SharedWaitSet::default()));

    // Dedicated `/clock` thread (models rclcpp::TimeSource).
    let clock_thread = {
        let ws = SendPtr(ws_clock);
        let sub = SendPtr(sub_clock);
        let gc = SendPtr(interrupt_gc);
        let ros_clock_ns = Arc::clone(&ros_clock_ns);
        let stop = Arc::clone(&stop);
        let verdict_path = Arc::clone(&verdict_path);
        std::thread::spawn(move || {
            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                if stop.load(Ordering::Acquire) {
                    break;
                }
                if verdict_path.as_deref().is_some_and(verdict_ready) {
                    stop.store(true, Ordering::Release);
                    break;
                }
                let (ret, ready) = wait_subs(ws.get(), &[sub.get()], 20);
                if ret == RMW_RET_OK && !ready.is_empty() {
                    if let Some(ns) = take_i64(sub.get()) {
                        ros_clock_ns.store(ns, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gc.get());
                        if recording && ns == 50_000_000 {
                            touch_marker("clock_50");
                        }
                    }
                }
            }
        })
    };

    let mut workers = Vec::new();
    for worker_id in 0..2usize {
        let ws = SendPtr(ws_exec);
        let sa = SendPtr(sub_a);
        let po = SendPtr(pub_out);
        let gc = SendPtr(interrupt_gc);
        let ros_clock_ns = Arc::clone(&ros_clock_ns);
        let timers_done = Arc::clone(&timers_done);
        let stop = Arc::clone(&stop);
        let can_be_taken_from = Arc::clone(&can_be_taken_from);
        let timer_last_call_ns = Arc::clone(&timer_last_call_ns);
        let mixer_state = Arc::clone(&mixer_state);
        let trace = Arc::clone(&trace);
        let started_marked = Arc::clone(&started_marked);
        let worker_waits = Arc::clone(&worker_waits);
        let wait_mutex = Arc::clone(&wait_mutex);
        let verdict_path = Arc::clone(&verdict_path);
        workers.push(std::thread::spawn(move || {
            let timer_is_due =
                |now: i64, last: i64| now > 0 && now.saturating_sub(last) >= TIMER_PERIOD_NS;
            let pick_ready = |ws_state: &mut SharedWaitSet| -> Option<Exec> {
                if ws_state.timer_ready
                    && can_be_taken_from
                        .compare_exchange(true, false, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                {
                    ws_state.timer_ready = false;
                    return Some(Exec::Timer);
                }
                if ws_state.sub_a_ready
                    && can_be_taken_from
                        .compare_exchange(true, false, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                {
                    ws_state.sub_a_ready = false;
                    return Some(Exec::SubA);
                }
                None
            };

            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                if recording && timers_done.load(Ordering::Acquire) >= TARGET_TIMERS {
                    stop.store(true, Ordering::Release);
                    break;
                }
                if stop.load(Ordering::Acquire)
                    || verdict_path.as_deref().is_some_and(verdict_ready)
                {
                    stop.store(true, Ordering::Release);
                    break;
                }
                let exec = {
                    let mut ws_state = wait_mutex.lock().unwrap();
                    if stop.load(Ordering::Acquire)
                        || verdict_path.as_deref().is_some_and(verdict_ready)
                    {
                        stop.store(true, Ordering::Release);
                        break;
                    }
                    if let Some(e) = pick_ready(&mut ws_state) {
                        Some(e)
                    } else {
                        worker_waits[worker_id].fetch_add(1, Ordering::AcqRel);
                        if recording && !started_marked.swap(true, Ordering::AcqRel) {
                            touch_marker("workers_started");
                        }
                        // Exact rclcpp::collect_entities: omit locked MutuallyExclusive group.
                        let group_free = can_be_taken_from.load(Ordering::Acquire);
                        let subs: &[*mut ffi::rmw_subscription_t] =
                            if group_free { &[sa.get()] } else { &[] };
                        let gcs = [gc.get()];
                        let now_before = ros_clock_ns.load(Ordering::Acquire);
                        let last_before = timer_last_call_ns.load(Ordering::Acquire);
                        // Exact rcl_wait timeout for ROS-time timers on
                        // MultiThreadedExecutor (next_exec_timeout = -1): 0 when
                        // a timer is already due, infinite (None -> -1) otherwise.
                        let timeout_ms = if group_free && timer_is_due(now_before, last_before) {
                            Some(0)
                        } else {
                            None
                        };
                        let (ret, ready_subs, _) =
                            wait_subs_and_guards(ws.get(), subs, &gcs, timeout_ms);
                        if verdict_path.as_deref().is_some_and(verdict_ready) {
                            stop.store(true, Ordering::Release);
                            let _ = rmw_trigger_guard_condition(gc.get());
                            break;
                        }
                        let now_after = ros_clock_ns.load(Ordering::Acquire);
                        if recording && !group_free {
                            if now_after >= 100_000_000 {
                                touch_marker("sibling_omitted_at_100");
                            }
                            if now_after >= 120_000_000 {
                                touch_marker("sibling_omitted_at_120");
                            }
                        }
                        ws_state.sub_a_ready =
                            group_free && ret == RMW_RET_OK && !ready_subs.is_empty();
                        let last_after = timer_last_call_ns.load(Ordering::Acquire);
                        ws_state.timer_ready = group_free && timer_is_due(now_after, last_after);
                        pick_ready(&mut ws_state)
                    }
                };
                match exec {
                    Some(Exec::SubA) => {
                        if let Some(val) = take_i64(sa.get()) {
                            trace.push("take", "/a", val);
                            {
                                let mut s = mixer_state.lock().unwrap();
                                *s += val;
                            }
                            if recording && val == 1 {
                                touch_marker("cb_a_1_entered");
                                wait_marker("release_cb_a_1");
                            } else if recording && val == 2 {
                                touch_marker("cb_a_2_done");
                            } else if recording && val == 3 {
                                touch_marker("cb_a_3_done");
                            }
                        }
                        can_be_taken_from.store(true, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gc.get());
                    }
                    Some(Exec::Timer) => {
                        let now = ros_clock_ns.load(Ordering::Acquire);
                        let mut last = timer_last_call_ns.load(Ordering::Acquire);
                        while now.saturating_sub(last) >= TIMER_PERIOD_NS {
                            last += TIMER_PERIOD_NS;
                        }
                        timer_last_call_ns.store(last, Ordering::Release);
                        let out_val = {
                            let mut s = mixer_state.lock().unwrap();
                            let extra = if mutate { 777 } else { 0 };
                            *s = (*s) * 1000 + (now / 1_000_000) + extra;
                            *s
                        };
                        publish_i64(po.get(), out_val);
                        trace.push("pub", "/out", out_val);
                        let fired = timers_done.fetch_add(1, Ordering::AcqRel) + 1;
                        if recording {
                            touch_marker(&format!("timer_{fired}_done"));
                            if fired >= TARGET_TIMERS {
                                stop.store(true, Ordering::Release);
                            }
                        }
                        can_be_taken_from.store(true, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gc.get());
                    }
                    None => std::thread::yield_now(),
                }
            }
        }));
    }

    for w in workers {
        w.join().unwrap();
    }
    stop.store(true, Ordering::Release);
    clock_thread.join().unwrap();
    trace.flush_env();
    if recording {
        assert!(
            worker_waits[0].load(Ordering::Acquire) > 0
                && worker_waits[1].load(Ordering::Acquire) > 0,
            "anti-vacuity: both workers must call rmw_wait on shared ws_exec: {:?}",
            worker_waits
        );
        touch_marker("done");
    } else {
        drain_until_verdict(ws_exec, &[sub_a]);
    }

    assert_eq!(rmw_destroy_publisher(node, pub_out), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_guard_condition(interrupt_gc), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_exec), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_handoff_race() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "handoff_stimulus", "/");
    let pub_clock = make_pub(node, "/clock", ts);
    let pub_a = make_pub(node, "/a", ts);
    wait_matched(pub_clock, 1);
    wait_matched(pub_a, 1);
    wait_marker("workers_started");

    // 1. t=50 ms (timer not due), then /a(1): Worker 0 wakes with sub_a ready
    //    and pauses BEFORE calling rmw_take so /clock=100 ms lands between
    //    Wait(/a) and Take(/a).
    publish_i64(pub_clock, 50_000_000);
    wait_marker("clock_50");
    publish_i64(pub_a, 1);
    wait_marker("wait_a_1_returned");
    publish_i64(pub_clock, 100_000_000);
    wait_marker("clock_100");
    touch_marker("allow_take_a_1");
    wait_marker("cb_a_1_entered");
    // 2. While Worker 0 is inside cb_a (can_be_taken_from == false), /clock
    //    advances to 130 ms and Worker 1 completes an omitted sibling wait.
    publish_i64(pub_clock, 130_000_000);
    wait_marker("sibling_omitted_at_130");
    touch_marker("release_cb_a_1");
    wait_marker("timer_1_done");

    // 3. Second cycle: /a(2) then /clock=200 ms -> Timer #2 at 200 ms.
    publish_i64(pub_a, 2);
    wait_marker("cb_a_2_done");
    publish_i64(pub_clock, 200_000_000);
    wait_marker("timer_2_done");

    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

/// Regression for sibling timer theft (`outputs_before_first_event`):
/// `/clock` crosses the 100 ms timer period between `Wait(/a)` and `Take(/a)`,
/// then advances to 130 ms before Timer #1 fires. On replay, right after
/// Worker 0 finishes `/a(1)` and sets `can_be_taken_from = true` (BEFORE
/// Worker 0 re-enters `rmw_wait`), Worker 1 deterministically enters
/// `rmw_wait` with `[sub_a, timer_]` attached and `timeout = 0`.
/// Without token handoff on `MutuallyExclusive` re-attachment, Worker 1 gets
/// `Turn::YieldSibling` (`RMW_RET_TIMEOUT`), steals Timer #1 at 100 ms
/// (`1100` instead of `1130`) with `anchor == 0` (`outputs_before_first_event`),
/// and diverges.
unsafe fn run_mt_handoff_race() {
    const TIMER_PERIOD_NS: i64 = 100_000_000;
    const TARGET_TIMERS: usize = 2;

    let recording = std::env::var_os(RECORD_ENV).is_some();
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "mixer", "/");
    let sub_clock = make_sub(node, "/clock", ts);
    let sub_a = make_sub(node, "/a", ts);
    let pub_out = make_pub(node, "/out", ts);
    let interrupt_gc = rmw_create_guard_condition(&mut ctx);
    assert!(!interrupt_gc.is_null());
    let ws_clock = rmw_create_wait_set(&mut ctx, 4);
    let ws_exec = rmw_create_wait_set(&mut ctx, 8);
    assert!(!ws_clock.is_null() && !ws_exec.is_null());

    let ros_clock_ns = Arc::new(AtomicI64::new(0));
    let timers_done = Arc::new(AtomicUsize::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let can_be_taken_from = Arc::new(AtomicBool::new(true));
    let timer_last_call_ns = Arc::new(AtomicI64::new(0));
    let mixer_state = Arc::new(Mutex::new(0i64));
    let trace = TraceLog::new();
    let verdict_path: Arc<Option<PathBuf>> = Arc::new(
        (!recording)
            .then(|| std::env::var(REPLAY_ENV).ok())
            .flatten()
            .map(|p| append_suffix(Path::new(&p), ".verdict.json")),
    );

    // Deterministic replay rendezvous:
    // phase 0: Worker 0 runs /a(1), unlocks can_be_taken_from = true, sets phase = 1,
    //          and waits for phase >= 2 (AFTER Worker 1 enters rmw_wait with sub_a
    //          re-attached and handles Timer #1) before Worker 0 re-enters rmw_wait!
    let handoff_sync = Arc::new((Mutex::new(0u8), Condvar::new()));

    let clock_thread = {
        let ws = SendPtr(ws_clock);
        let sub = SendPtr(sub_clock);
        let gc = SendPtr(interrupt_gc);
        let ros_clock_ns = Arc::clone(&ros_clock_ns);
        let stop = Arc::clone(&stop);
        let verdict_path = Arc::clone(&verdict_path);
        std::thread::spawn(move || {
            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                if stop.load(Ordering::Acquire) {
                    break;
                }
                if verdict_path.as_deref().is_some_and(verdict_ready) {
                    stop.store(true, Ordering::Release);
                    break;
                }
                let (ret, ready) = wait_subs(ws.get(), &[sub.get()], 20);
                if ret == RMW_RET_OK && !ready.is_empty() {
                    if let Some(ns) = take_i64(sub.get()) {
                        ros_clock_ns.store(ns, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gc.get());
                        if recording {
                            if ns == 50_000_000 {
                                touch_marker("clock_50");
                            } else if ns == 100_000_000 {
                                touch_marker("clock_100");
                            }
                        }
                    }
                }
            }
        })
    };

    #[derive(Default)]
    struct SharedWaitSet {
        timer_ready: bool,
        sub_a_ready: bool,
    }
    #[derive(Clone, Copy)]
    enum Exec {
        Timer,
        SubA,
    }
    let wait_mutex = Arc::new(Mutex::new(SharedWaitSet::default()));
    let started_marked = Arc::new(AtomicBool::new(false));

    let mut workers = Vec::new();
    for worker_id in 0..2usize {
        let ws = SendPtr(ws_exec);
        let sa = SendPtr(sub_a);
        let po = SendPtr(pub_out);
        let gc = SendPtr(interrupt_gc);
        let ros_clock_ns = Arc::clone(&ros_clock_ns);
        let timers_done = Arc::clone(&timers_done);
        let stop = Arc::clone(&stop);
        let can_be_taken_from = Arc::clone(&can_be_taken_from);
        let timer_last_call_ns = Arc::clone(&timer_last_call_ns);
        let mixer_state = Arc::clone(&mixer_state);
        let trace = Arc::clone(&trace);
        let started_marked = Arc::clone(&started_marked);
        let wait_mutex = Arc::clone(&wait_mutex);
        let verdict_path = Arc::clone(&verdict_path);
        let handoff_sync = Arc::clone(&handoff_sync);
        workers.push(std::thread::spawn(move || {
            let timer_is_due =
                |now: i64, last: i64| now > 0 && now.saturating_sub(last) >= TIMER_PERIOD_NS;
            let pick_ready = |ws_state: &mut SharedWaitSet| -> Option<Exec> {
                if ws_state.timer_ready
                    && can_be_taken_from
                        .compare_exchange(true, false, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                {
                    ws_state.timer_ready = false;
                    return Some(Exec::Timer);
                }
                if ws_state.sub_a_ready
                    && can_be_taken_from
                        .compare_exchange(true, false, Ordering::AcqRel, Ordering::Acquire)
                        .is_ok()
                {
                    ws_state.sub_a_ready = false;
                    return Some(Exec::SubA);
                }
                None
            };

            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                if recording && timers_done.load(Ordering::Acquire) >= TARGET_TIMERS {
                    stop.store(true, Ordering::Release);
                    break;
                }
                if stop.load(Ordering::Acquire)
                    || verdict_path.as_deref().is_some_and(verdict_ready)
                {
                    stop.store(true, Ordering::Release);
                    break;
                }
                // In replay, hold Worker 1 back until Worker 0 has finished /a(1)
                // and unlocked can_be_taken_from = true, so Worker 1 enters its
                // VERY FIRST rmw_wait (anchor == 0!) with sub_a re-attached and
                // timer_ already due (100 ms) while Worker 0 still holds st.holder!
                if !recording && worker_id == 1 {
                    let (lock, cv) = &*handoff_sync;
                    let mut phase = lock.lock().unwrap();
                    while *phase < 1 && !stop.load(Ordering::Acquire) && Instant::now() < deadline {
                        phase = cv.wait_timeout(phase, Duration::from_millis(10)).unwrap().0;
                    }
                    if stop.load(Ordering::Acquire) {
                        break;
                    }
                }
                let exec = {
                    let mut ws_state = wait_mutex.lock().unwrap();
                    if stop.load(Ordering::Acquire)
                        || verdict_path.as_deref().is_some_and(verdict_ready)
                    {
                        stop.store(true, Ordering::Release);
                        break;
                    }
                    if let Some(e) = pick_ready(&mut ws_state) {
                        Some(e)
                    } else {
                        // Exact rcl_wait_set_clear before collect_entities + rmw_wait.
                        ws_state.timer_ready = false;
                        ws_state.sub_a_ready = false;
                        if recording && !started_marked.swap(true, Ordering::AcqRel) {
                            touch_marker("workers_started");
                        }
                        let group_free = can_be_taken_from.load(Ordering::Acquire);
                        let subs: &[*mut ffi::rmw_subscription_t] =
                            if group_free { &[sa.get()] } else { &[] };
                        let gcs = [gc.get()];
                        let now_before = ros_clock_ns.load(Ordering::Acquire);
                        let last_before = timer_last_call_ns.load(Ordering::Acquire);
                        let timeout_ms = if group_free && timer_is_due(now_before, last_before) {
                            Some(0)
                        } else {
                            None
                        };
                        let (ret, ready_subs, _) =
                            wait_subs_and_guards(ws.get(), subs, &gcs, timeout_ms);
                        if verdict_path.as_deref().is_some_and(verdict_ready) {
                            stop.store(true, Ordering::Release);
                            let _ = rmw_trigger_guard_condition(gc.get());
                            break;
                        }
                        let now_after = ros_clock_ns.load(Ordering::Acquire);
                        if recording && !group_free && now_after >= 130_000_000 {
                            touch_marker("sibling_omitted_at_130");
                        }
                        ws_state.sub_a_ready =
                            group_free && ret == RMW_RET_OK && !ready_subs.is_empty();
                        let last_after = timer_last_call_ns.load(Ordering::Acquire);
                        ws_state.timer_ready = group_free && timer_is_due(now_after, last_after);
                        pick_ready(&mut ws_state)
                    }
                };
                match exec {
                    Some(Exec::SubA) => {
                        if recording {
                            let s = *mixer_state.lock().unwrap();
                            if s == 0 {
                                touch_marker("wait_a_1_returned");
                                wait_marker("allow_take_a_1");
                            }
                        }
                        let taken_val = take_i64(sa.get());
                        if let Some(val) = taken_val {
                            trace.push("take", "/a", val);
                            {
                                let mut s = mixer_state.lock().unwrap();
                                *s += val;
                            }
                            if recording && val == 1 {
                                touch_marker("cb_a_1_entered");
                                wait_marker("release_cb_a_1");
                            } else if recording && val == 2 {
                                touch_marker("cb_a_2_done");
                            }
                        }
                        can_be_taken_from.store(true, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gc.get());
                        // In replay, after Worker 0 finishes /a(1) and unlocks
                        // can_be_taken_from = true, hold Worker 0 BEFORE its next
                        // rmw_wait until Worker 1 has taken over and fired Timer #1!
                        if !recording && taken_val == Some(1) {
                            let (lock, cv) = &*handoff_sync;
                            let mut phase = lock.lock().unwrap();
                            *phase = 1;
                            cv.notify_all();
                            while *phase < 2
                                && !stop.load(Ordering::Acquire)
                                && Instant::now() < deadline
                            {
                                phase =
                                    cv.wait_timeout(phase, Duration::from_millis(10)).unwrap().0;
                            }
                        }
                    }
                    Some(Exec::Timer) => {
                        let now = ros_clock_ns.load(Ordering::Acquire);
                        let mut last = timer_last_call_ns.load(Ordering::Acquire);
                        while now.saturating_sub(last) >= TIMER_PERIOD_NS {
                            last += TIMER_PERIOD_NS;
                        }
                        timer_last_call_ns.store(last, Ordering::Release);
                        let out_val = {
                            let mut s = mixer_state.lock().unwrap();
                            *s = (*s) * 1000 + (now / 1_000_000);
                            *s
                        };
                        publish_i64(po.get(), out_val);
                        trace.push("pub", "/out", out_val);
                        let fired = timers_done.fetch_add(1, Ordering::AcqRel) + 1;
                        if recording {
                            touch_marker(&format!("timer_{fired}_done"));
                            if fired >= TARGET_TIMERS {
                                stop.store(true, Ordering::Release);
                            }
                        } else if fired == 1 {
                            let (lock, cv) = &*handoff_sync;
                            let mut phase = lock.lock().unwrap();
                            *phase = 2;
                            cv.notify_all();
                        }
                        can_be_taken_from.store(true, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gc.get());
                    }
                    None => std::thread::yield_now(),
                }
            }
        }));
    }

    for w in workers {
        w.join().unwrap();
    }
    stop.store(true, Ordering::Release);
    clock_thread.join().unwrap();
    trace.flush_env();
    if recording {
        touch_marker("done");
    } else {
        drain_until_verdict(ws_exec, &[sub_a]);
    }

    assert_eq!(rmw_destroy_publisher(node, pub_out), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_guard_condition(interrupt_gc), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_exec), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_timer_sub_wipe() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "wipe_stimulus", "/");
    let pub_clock = make_pub(node, "/clock", ts);
    let pub_a = make_pub(node, "/a", ts);
    wait_matched(pub_clock, 1);
    wait_matched(pub_a, 1);
    wait_marker("ready_for_batch1");

    // Publish BOTH /clock=100 ms (timer due) AND /a(7) before Worker 0 waits,
    // so ONE recorded rmw_wait returns sub_a ready AND has timer_ due.
    publish_i64(pub_clock, 100_000_000);
    wait_marker("clock_100");
    publish_i64(pub_a, 7);
    touch_marker("batch1_sent");
    wait_marker("a_taken");

    // Second timer at 200 ms folds state after /a(7): (100 + 7) * 1000 + 200 = 107_200.
    publish_i64(pub_clock, 200_000_000);
    wait_marker("timer_2_done");

    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

/// Regression for `takes_not_replayed: 1` when one recorded `rmw_wait` has
/// BOTH a due ROS-time timer AND a ready subscription `sub_a` in the same
/// `MutuallyExclusive` callback group:
/// Worker 0 picks `timer_` first (`can_be_taken_from = false`), leaving
/// `sub_a` in `wait_set_`. On replay, while Worker 0 is inside `tick()`,
/// Worker 1 deterministically enters `get_next_executable`, sees `sub_a`
/// locked, clears `wait_set_` (exact `rcl_wait_set_clear`), and calls
/// `rmw_wait`. Splitting timer+take windows ensures `sub_a` is never left
/// sitting in `wait_set_` while `timer_` runs, so `takes_not_replayed == 0`.
unsafe fn run_mt_timer_sub_wipe() {
    const TIMER_PERIOD_NS: i64 = 100_000_000;

    let recording = std::env::var_os(RECORD_ENV).is_some();
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "mixer", "/");
    let sub_clock = make_sub(node, "/clock", ts);
    let sub_a = make_sub(node, "/a", ts);
    let pub_out = make_pub(node, "/out", ts);
    let interrupt_gc = rmw_create_guard_condition(&mut ctx);
    assert!(!interrupt_gc.is_null());
    let ws_clock = rmw_create_wait_set(&mut ctx, 4);
    let ws_exec = rmw_create_wait_set(&mut ctx, 8);
    assert!(!ws_clock.is_null() && !ws_exec.is_null());

    let ros_clock_ns = Arc::new(AtomicI64::new(0));
    let timers_done = Arc::new(AtomicUsize::new(0));
    let stop = Arc::new(AtomicBool::new(false));
    let can_be_taken_from = Arc::new(AtomicBool::new(true));
    let timer_last_call_ns = Arc::new(AtomicI64::new(0));
    let mixer_state = Arc::new(Mutex::new(0i64));
    let trace = TraceLog::new();
    let verdict_path: Arc<Option<PathBuf>> = Arc::new(
        (!recording)
            .then(|| std::env::var(REPLAY_ENV).ok())
            .flatten()
            .map(|p| append_suffix(Path::new(&p), ".verdict.json")),
    );

    let clock_thread = {
        let ws = SendPtr(ws_clock);
        let sub = SendPtr(sub_clock);
        let gc = SendPtr(interrupt_gc);
        let ros_clock_ns = Arc::clone(&ros_clock_ns);
        let stop = Arc::clone(&stop);
        let verdict_path = Arc::clone(&verdict_path);
        std::thread::spawn(move || {
            let deadline = Instant::now() + Duration::from_secs(15);
            while Instant::now() < deadline {
                if stop.load(Ordering::Acquire) {
                    break;
                }
                if verdict_path.as_deref().is_some_and(verdict_ready) {
                    stop.store(true, Ordering::Release);
                    break;
                }
                let (ret, ready) = wait_subs(ws.get(), &[sub.get()], 20);
                if ret == RMW_RET_OK && !ready.is_empty() {
                    if let Some(ns) = take_i64(sub.get()) {
                        ros_clock_ns.store(ns, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gc.get());
                        if recording && ns == 100_000_000 {
                            touch_marker("clock_100");
                        }
                    }
                }
            }
        })
    };

    if recording {
        // Warm up shared wait set with Worker 1 doing one idle wait first so
        // `ws_exec` records `Record::SharedWaitSet`.
        let wsp = SendPtr(ws_exec);
        let sap = SendPtr(sub_a);
        let gcp = SendPtr(interrupt_gc);
        let w1 = std::thread::spawn(move || {
            let _ = wait_subs_and_guards(wsp.get(), &[sap.get()], &[gcp.get()], Some(5));
        });
        w1.join().unwrap();

        touch_marker("ready_for_batch1");
        wait_marker("batch1_sent");

        // Wait until BOTH sub_a is ready AND timer is due (now == 100 ms):
        // one recorded WaitRec has timeout_ns == 0, ready == [sub_a, ...],
        // a wait output (Timer #1 -> 100), AND a matched take (/a -> 7).
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            let (ret, ready_subs, _) =
                wait_subs_and_guards(ws_exec, &[sub_a], &[interrupt_gc], Some(0));
            if ret == RMW_RET_OK && !ready_subs.is_empty() {
                break;
            }
            assert!(Instant::now() < deadline, "timed out waiting for /a(7)");
            std::thread::yield_now();
        }
        // Timer #1 runs first (rclcpp checks timers before subs): 0*1000 + 100 = 100.
        let now = ros_clock_ns.load(Ordering::Acquire);
        timer_last_call_ns.store(TIMER_PERIOD_NS, Ordering::Release);
        let out1 = {
            let mut s = mixer_state.lock().unwrap();
            *s = (*s) * 1000 + (now / 1_000_000);
            *s
        };
        publish_i64(pub_out, out1);
        trace.push("pub", "/out", out1);
        // Leftover /a(7) is taken from the same wait: state = 100 + 7 = 107.
        let va = take_i64(sub_a).expect("take /a(7)");
        trace.push("take", "/a", va);
        {
            let mut s = mixer_state.lock().unwrap();
            *s += va;
        }
        touch_marker("a_taken");

        // Wait for /clock=200 ms and fire Timer #2: 107*1000 + 200 = 107_200.
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            let _ = wait_subs_and_guards(ws_exec, &[sub_a], &[interrupt_gc], Some(20));
            let now = ros_clock_ns.load(Ordering::Acquire);
            if now >= 2 * TIMER_PERIOD_NS {
                let out2 = {
                    let mut s = mixer_state.lock().unwrap();
                    *s = (*s) * 1000 + (now / 1_000_000);
                    *s
                };
                publish_i64(pub_out, out2);
                trace.push("pub", "/out", out2);
                touch_marker("timer_2_done");
                break;
            }
            assert!(Instant::now() < deadline, "timed out waiting for 200 ms");
        }
        stop.store(true, Ordering::Release);
        clock_thread.join().unwrap();
        trace.flush_env();
        touch_marker("done");
    } else {
        // Replay with 2 workers modeling exact rclcpp::MultiThreadedExecutor
        // (timers checked first, rcl_wait_set_clear wipes any locked leftover
        // sub_a when Worker 1 enters wait_for_work while Worker 0 runs Timer #1).
        #[derive(Default)]
        struct SharedWaitSet {
            timer_ready: bool,
            sub_a_ready: bool,
        }
        #[derive(Clone, Copy)]
        enum Exec {
            Timer,
            SubA,
        }
        let wait_mutex = Arc::new(Mutex::new(SharedWaitSet::default()));
        // phase 0: Worker 1 waits until Worker 0 has picked Timer #1 (holding
        //          can_be_taken_from == false) and signals phase = 1.
        // phase 1: Worker 1 runs get_next_executable (clearing wait_set_ and
        //          calling rmw_wait), then sets phase = 2 so Worker 0 finishes Timer #1.
        let wipe_sync = Arc::new((Mutex::new(0u8), Condvar::new()));

        let mut workers = Vec::new();
        for worker_id in 0..2usize {
            let ws = SendPtr(ws_exec);
            let sa = SendPtr(sub_a);
            let po = SendPtr(pub_out);
            let gc = SendPtr(interrupt_gc);
            let ros_clock_ns = Arc::clone(&ros_clock_ns);
            let timers_done = Arc::clone(&timers_done);
            let stop = Arc::clone(&stop);
            let can_be_taken_from = Arc::clone(&can_be_taken_from);
            let timer_last_call_ns = Arc::clone(&timer_last_call_ns);
            let mixer_state = Arc::clone(&mixer_state);
            let trace = Arc::clone(&trace);
            let wait_mutex = Arc::clone(&wait_mutex);
            let verdict_path = Arc::clone(&verdict_path);
            let wipe_sync = Arc::clone(&wipe_sync);
            workers.push(std::thread::spawn(move || {
                let timer_is_due =
                    |now: i64, last: i64| now > 0 && now.saturating_sub(last) >= TIMER_PERIOD_NS;
                let pick_ready = |ws_state: &mut SharedWaitSet| -> Option<Exec> {
                    if ws_state.timer_ready
                        && can_be_taken_from
                            .compare_exchange(true, false, Ordering::AcqRel, Ordering::Acquire)
                            .is_ok()
                    {
                        ws_state.timer_ready = false;
                        return Some(Exec::Timer);
                    }
                    if ws_state.sub_a_ready
                        && can_be_taken_from
                            .compare_exchange(true, false, Ordering::AcqRel, Ordering::Acquire)
                            .is_ok()
                    {
                        ws_state.sub_a_ready = false;
                        return Some(Exec::SubA);
                    }
                    None
                };

                let deadline = Instant::now() + Duration::from_secs(15);
                while Instant::now() < deadline {
                    if stop.load(Ordering::Acquire)
                        || verdict_path.as_deref().is_some_and(verdict_ready)
                    {
                        stop.store(true, Ordering::Release);
                        break;
                    }
                    if worker_id == 1 {
                        let (lock, cv) = &*wipe_sync;
                        let mut phase = lock.lock().unwrap();
                        while *phase < 1
                            && !stop.load(Ordering::Acquire)
                            && Instant::now() < deadline
                        {
                            phase = cv.wait_timeout(phase, Duration::from_millis(10)).unwrap().0;
                        }
                        if stop.load(Ordering::Acquire) {
                            break;
                        }
                    }
                    let exec = {
                        let mut ws_state = wait_mutex.lock().unwrap();
                        if stop.load(Ordering::Acquire)
                            || verdict_path.as_deref().is_some_and(verdict_ready)
                        {
                            stop.store(true, Ordering::Release);
                            break;
                        }
                        if let Some(e) = pick_ready(&mut ws_state) {
                            Some(e)
                        } else {
                            // Exact rcl_wait_set_clear: wipes any locked leftover sub_a!
                            ws_state.timer_ready = false;
                            ws_state.sub_a_ready = false;
                            let group_free = can_be_taken_from.load(Ordering::Acquire);
                            let subs: &[*mut ffi::rmw_subscription_t] =
                                if group_free { &[sa.get()] } else { &[] };
                            let gcs = [gc.get()];
                            let now_before = ros_clock_ns.load(Ordering::Acquire);
                            let last_before = timer_last_call_ns.load(Ordering::Acquire);
                            let timeout_ms = if group_free && timer_is_due(now_before, last_before)
                            {
                                Some(0)
                            } else {
                                Some(20)
                            };
                            let (ret, ready_subs, _) =
                                wait_subs_and_guards(ws.get(), subs, &gcs, timeout_ms);
                            if worker_id == 1 {
                                let (lock, cv) = &*wipe_sync;
                                let mut phase = lock.lock().unwrap();
                                if *phase == 1 {
                                    *phase = 2;
                                    cv.notify_all();
                                }
                            }
                            if verdict_path.as_deref().is_some_and(verdict_ready) {
                                stop.store(true, Ordering::Release);
                                break;
                            }
                            let now_after = ros_clock_ns.load(Ordering::Acquire);
                            ws_state.sub_a_ready =
                                group_free && ret == RMW_RET_OK && !ready_subs.is_empty();
                            let last_after = timer_last_call_ns.load(Ordering::Acquire);
                            ws_state.timer_ready =
                                group_free && timer_is_due(now_after, last_after);
                            pick_ready(&mut ws_state)
                        }
                    };
                    match exec {
                        Some(Exec::Timer) => {
                            let fired = timers_done.fetch_add(1, Ordering::AcqRel) + 1;
                            if fired == 1 {
                                // Hold Timer #1 open (can_be_taken_from == false) while
                                // Worker 1 runs wait_for_work + rcl_wait_set_clear!
                                let (lock, cv) = &*wipe_sync;
                                let mut phase = lock.lock().unwrap();
                                *phase = 1;
                                cv.notify_all();
                                while *phase < 2
                                    && !stop.load(Ordering::Acquire)
                                    && Instant::now() < deadline
                                {
                                    phase = cv
                                        .wait_timeout(phase, Duration::from_millis(10))
                                        .unwrap()
                                        .0;
                                }
                            }
                            let now = ros_clock_ns.load(Ordering::Acquire);
                            let mut last = timer_last_call_ns.load(Ordering::Acquire);
                            while now.saturating_sub(last) >= TIMER_PERIOD_NS {
                                last += TIMER_PERIOD_NS;
                            }
                            timer_last_call_ns.store(last, Ordering::Release);
                            let out_val = {
                                let mut s = mixer_state.lock().unwrap();
                                *s = (*s) * 1000 + (now / 1_000_000);
                                *s
                            };
                            publish_i64(po.get(), out_val);
                            trace.push("pub", "/out", out_val);
                            can_be_taken_from.store(true, Ordering::Release);
                            let _ = rmw_trigger_guard_condition(gc.get());
                        }
                        Some(Exec::SubA) => {
                            if let Some(val) = take_i64(sa.get()) {
                                trace.push("take", "/a", val);
                                let mut s = mixer_state.lock().unwrap();
                                *s += val;
                            }
                            can_be_taken_from.store(true, Ordering::Release);
                            let _ = rmw_trigger_guard_condition(gc.get());
                        }
                        None => std::thread::yield_now(),
                    }
                }
            }));
        }
        for w in workers {
            w.join().unwrap();
        }
        stop.store(true, Ordering::Release);
        clock_thread.join().unwrap();
        trace.flush_env();
        drain_until_verdict(ws_exec, &[sub_a]);
    }

    assert_eq!(rmw_destroy_publisher(node, pub_out), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_guard_condition(interrupt_gc), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_exec), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_independent_timer() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "indep_timer_stimulus", "/");
    let pub_clock = make_pub(node, "/clock", ts);
    let pub_a = make_pub(node, "/in_a", ts);
    let pub_b = make_pub(node, "/in_b", ts);
    wait_matched(pub_clock, 1);
    wait_matched(pub_a, 1);
    wait_matched(pub_b, 1);
    wait_marker("workers_started");

    // /in_a(10) locks Group 1 (no timer in Group 1). While Group 1 is locked,
    // /clock ticks to 100 ms so Worker 1 wakes with /in_a omitted (`attached=[gc]`)
    // and runs an independent non-publishing ROS-time timer in Group 2 that sets
    // `timer_bonus = 50`. Once Group 1 unlocks, /in_b(100) publishes 100 + 50 = 150.
    publish_i64(pub_a, 10);
    wait_marker("group1_locked");
    publish_i64(pub_clock, 100_000_000);
    wait_marker("indep_timer_fired");
    publish_i64(pub_b, 100);
    wait_marker("done");

    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

/// Regression for independent callback-group timers: Worker 0 holds Group 1
/// (`/in_a`, NO timer in Group 1) while Worker 1 calls `rmw_wait` WITHOUT
/// `/in_a` attached (`attached = [gc]`) and fires a non-publishing ROS-time
/// timer in Group 2 (`timer_bonus = 50` at t = 100 ms). Because Group 1 has
/// no overdue timer when `/in_a` re-attaches, Worker 1's group-omitted wait
/// MUST be preserved so replay fires the Group 2 timer and publishes `150`
/// (not `100`) on `/out_b`.
unsafe fn run_mt_independent_timer() {
    let recording = std::env::var_os(RECORD_ENV).is_some();
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "indep_timer_node", "/");
    let sub_clock = make_sub(node, "/clock", ts);
    let sub_a = make_sub(node, "/in_a", ts);
    let sub_b = make_sub(node, "/in_b", ts);
    let pub_a = make_pub(node, "/out_a", ts);
    let pub_b = make_pub(node, "/out_b", ts);
    let gc = rmw_create_guard_condition(&mut ctx);
    assert!(!gc.is_null());
    let ws_clock = rmw_create_wait_set(&mut ctx, 4);
    let ws_exec = rmw_create_wait_set(&mut ctx, 8);
    assert!(!ws_clock.is_null() && !ws_exec.is_null());

    let ros_clock_ns = Arc::new(AtomicI64::new(0));
    let timer_bonus = Arc::new(AtomicI64::new(0));
    let timer_fired = Arc::new(AtomicBool::new(false));
    let stop = Arc::new(AtomicBool::new(false));
    let trace = TraceLog::new();
    let verdict_path: Arc<Option<PathBuf>> = Arc::new(
        (!recording)
            .then(|| std::env::var(REPLAY_ENV).ok())
            .flatten()
            .map(|p| append_suffix(Path::new(&p), ".verdict.json")),
    );

    let clock_thread = {
        let ws = SendPtr(ws_clock);
        let sub = SendPtr(sub_clock);
        let gcp = SendPtr(gc);
        let ros_clock_ns = Arc::clone(&ros_clock_ns);
        let stop = Arc::clone(&stop);
        let verdict_path = Arc::clone(&verdict_path);
        std::thread::spawn(move || {
            let deadline = Instant::now() + Duration::from_secs(10);
            while Instant::now() < deadline {
                if stop.load(Ordering::Acquire) {
                    break;
                }
                if verdict_path.as_deref().is_some_and(verdict_ready) {
                    stop.store(true, Ordering::Release);
                    break;
                }
                let (ret, ready) = wait_subs(ws.get(), &[sub.get()], 20);
                if ret == RMW_RET_OK && !ready.is_empty() {
                    if let Some(ns) = take_i64(sub.get()) {
                        ros_clock_ns.store(ns, Ordering::Release);
                        let _ = rmw_trigger_guard_condition(gcp.get());
                    }
                }
            }
        })
    };

    if recording {
        touch_marker("workers_started");
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            let (ret, ready_subs, _) =
                wait_subs_and_guards(ws_exec, &[sub_a, sub_b], &[gc], Some(20));
            if ret == RMW_RET_OK && ready_subs.contains(&0) {
                break;
            }
            assert!(Instant::now() < deadline, "timed out waiting for /in_a");
        }
        let va = take_i64(sub_a).expect("take /in_a");
        trace.push("take", "/in_a", va);
        // Group 1 (/in_a) is now locked by Worker 0. Spawn sibling Worker 1 on
        // the SAME shared wait set `ws_exec` with `/in_a` OMITTED (`attached = [gc]`)
        // and infinite timeout (`None` -> `-1`): when /clock ticks to 100 ms and
        // triggers `gc`, Group 2's independent non-publishing timer fires (`timer_bonus = 50`).
        let wsp = SendPtr(ws_exec);
        let gcp = SendPtr(gc);
        let ros_w1 = Arc::clone(&ros_clock_ns);
        let bonus_w1 = Arc::clone(&timer_bonus);
        let fired_w1 = Arc::clone(&timer_fired);
        let w1 = std::thread::spawn(move || {
            touch_marker("group1_locked");
            let deadline = Instant::now() + Duration::from_secs(10);
            loop {
                let (ret, _, ready_gcs) = wait_subs_and_guards(wsp.get(), &[], &[gcp.get()], None);
                if ret == RMW_RET_OK
                    && !ready_gcs.is_empty()
                    && ros_w1.load(Ordering::Acquire) >= 100_000_000
                {
                    bonus_w1.store(50, Ordering::Release);
                    fired_w1.store(true, Ordering::Release);
                    touch_marker("indep_timer_fired");
                    break;
                }
                assert!(
                    Instant::now() < deadline,
                    "timed out waiting for independent Group 2 timer wake"
                );
            }
        });
        w1.join().unwrap();
        publish_i64(pub_a, va + 1);
        trace.push("pub", "/out_a", va + 1);

        // Group 1 is now unlocked: re-attach `/in_a` and `/in_b` (with no
        // overdue timer in Group 1: positive timeout, no wait output).
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            let (ret, ready_subs, _) =
                wait_subs_and_guards(ws_exec, &[sub_a, sub_b], &[gc], Some(20));
            if ret == RMW_RET_OK && ready_subs.contains(&1) {
                let vb = take_i64(sub_b).expect("take /in_b");
                trace.push("take", "/in_b", vb);
                let out = vb + timer_bonus.load(Ordering::Acquire);
                publish_i64(pub_b, out);
                trace.push("pub", "/out_b", out);
                break;
            }
            assert!(Instant::now() < deadline, "timed out waiting for /in_b");
        }
        stop.store(true, Ordering::Release);
        clock_thread.join().unwrap();
        trace.flush_env();
        touch_marker("done");
    } else {
        // Replay on the shared wait set: when the guard wake arrives with
        // ros_clock_ns >= 100 ms, Group 2's independent non-publishing timer
        // fires and sets `timer_bonus = 50`. If Worker 1's group-omitted wait
        // had been elided, Group 2's timer would not fire before /in_b and
        // /out_b would publish 100 instead of 150!
        let mut done_b = false;
        let deadline = Instant::now() + Duration::from_secs(10);
        while !done_b {
            let (ret, ready_subs, ready_gcs) =
                wait_subs_and_guards(ws_exec, &[sub_a, sub_b], &[gc], Some(20));
            if ret == RMW_RET_OK && !ready_gcs.is_empty() && ready_subs.is_empty() {
                if ros_clock_ns.load(Ordering::Acquire) >= 100_000_000
                    && !timer_fired.swap(true, Ordering::AcqRel)
                {
                    timer_bonus.store(50, Ordering::Release);
                }
            } else if ret == RMW_RET_OK {
                for idx in ready_subs {
                    if idx == 0 {
                        if let Some(va) = take_i64(sub_a) {
                            trace.push("take", "/in_a", va);
                            publish_i64(pub_a, va + 1);
                            trace.push("pub", "/out_a", va + 1);
                        }
                    } else if let Some(vb) = take_i64(sub_b) {
                        trace.push("take", "/in_b", vb);
                        let out = vb + timer_bonus.load(Ordering::Acquire);
                        publish_i64(pub_b, out);
                        trace.push("pub", "/out_b", out);
                        done_b = true;
                    }
                }
            }
            assert!(Instant::now() < deadline, "replay timed out");
        }
        trace.flush_env();
        drain_until_verdict(ws_exec, &[sub_a, sub_b]);
        stop.store(true, Ordering::Release);
        clock_thread.join().unwrap();
    }

    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, pub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_b), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, sub_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_exec), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws_clock), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

unsafe fn produce_mt_unwaited_taker() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "pool_stimulus", "/");
    let pub_a = make_pub(node, "/in_a", ts);
    wait_matched(pub_a, 1);
    publish_i64(pub_a, 77);
    wait_marker("done");
    assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

/// Soundness control: an rclpy-style thread-pool worker that calls `rmw_take`
/// without EVER calling `rmw_wait` on any wait set must still be marked
/// NOT REPLAYABLE and refused on replay.
unsafe fn run_mt_unwaited_taker() {
    let ts = int64_ts();
    let (mut opts, mut ctx) = init_context();
    let node = make_node(&mut ctx, "py_pool_node", "/");
    assert!(!node.is_null(), "rmw_create_node refused");
    let sub_a = make_sub(node, "/in_a", ts);
    let ws = rmw_create_wait_set(&mut ctx, 4);

    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let (ret, ready) = wait_subs(ws, &[sub_a], 50);
        if ret == RMW_RET_OK && !ready.is_empty() {
            break;
        }
        assert!(Instant::now() < deadline, "timed out waiting for /in_a");
    }
    // Hand the take off to a pool thread that never waits on any wait set.
    let sa = SendPtr(sub_a);
    let worker = std::thread::spawn(move || {
        assert_eq!(take_i64(sa.get()), Some(77));
    });
    worker.join().unwrap();
    touch_marker("done");

    assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    assert_eq!(rmw_shutdown(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_context_fini(&mut ctx), RMW_RET_OK);
    assert_eq!(rmw_init_options_fini(&mut opts), RMW_RET_OK);
}

// ---------------------------------------------------------------------------
// Top-level tests
// ---------------------------------------------------------------------------

#[test]
#[serial]
fn tf2_listener_single_namespaced_and_multiple_instances_replay_identically() {
    // 1. Single listener with different ASLR hex pointer across runs.
    let f = Fixture::new("tf2-single");
    let t_rec = f.path.join("tf2-single-rec.trace");
    let t_rep = f.path.join("tf2-single-rep.trace");
    let log = f.record_with_producer(
        "tf2_single",
        "produce_tf2_single",
        &[
            (HEX_TAG_ENV, "555556a4a180".into()),
            (TRACE_ENV, t_rec.display().to_string()),
        ],
    );
    assert_eq!(
        read_trace_values(&t_rec, "take", "/tf"),
        vec![10, 20, 30, 40, 50, 60]
    );
    assert_eq!(
        read_trace_values(&t_rec, "pub", "/out"),
        vec![11, 21, 31, 41, 51, 61]
    );
    f.run_expect(
        "tf2_single",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (HEX_TAG_ENV, "5555559e19e0".into()),
            (TRACE_ENV, t_rep.display().to_string()),
        ],
        true,
    );
    let v = read_verdict(&log);
    assert_eq!(v["verdict"], "identical", "{v:#}");
    assert_eq!(v["takes_not_replayed"], 0, "{v:#}");
    assert_eq!(v["outputs_compared"], 6, "{v:#}");
    assert_eq!(
        read_trace_values(&t_rep, "take", "/tf"),
        vec![10, 20, 30, 40, 50, 60]
    );
    assert_eq!(
        read_trace_values(&t_rep, "pub", "/out"),
        vec![11, 21, 31, 41, 51, 61]
    );

    // 2. Two root-namespace listeners + one namespaced listener in one process,
    // verified in both verify mode and edit mode.
    let f2 = Fixture::new("tf2-multi");
    let t2_rep = f2.path.join("tf2-multi-rep.trace");
    let log2 = f2.record_with_producer(
        "tf2_multi_ns",
        "produce_tf2_multi_ns",
        &[(HEX_TAG_ENV, "55550000".into())],
    );
    f2.run_expect(
        "tf2_multi_ns",
        &[
            (REPLAY_ENV, log2.display().to_string()),
            (HEX_TAG_ENV, "7fffdead".into()),
            (TRACE_ENV, t2_rep.display().to_string()),
        ],
        true,
    );
    let v2 = read_verdict(&log2);
    assert_eq!(v2["verdict"], "identical", "{v2:#}");
    assert_eq!(v2["takes_not_replayed"], 0, "{v2:#}");
    assert_eq!(v2["outputs_compared"], 12, "{v2:#}");
    assert_eq!(
        read_trace_values(&t2_rep, "pub", "/out_0"),
        vec![101, 102, 103, 104]
    );
    assert_eq!(
        read_trace_values(&t2_rep, "pub", "/out_1"),
        vec![201, 202, 203, 204]
    );
    assert_eq!(
        read_trace_values(&t2_rep, "pub", "/out_ns"),
        vec![301, 302, 303, 304]
    );

    f2.run_expect(
        "tf2_multi_ns",
        &[
            (REPLAY_ENV, log2.display().to_string()),
            (REPLAY_MODE_ENV, "edit".into()),
            (HEX_TAG_ENV, "6000cafe".into()),
        ],
        true,
    );
    let edit_report = read_edit_report(&log2);
    assert_eq!(edit_report["status"], "complete", "{edit_report:#}");
    assert!(
        edit_report["deviations"].as_array().unwrap().is_empty(),
        "expected no deviations across 3 listeners: {edit_report:#}"
    );
}

#[test]
#[serial]
fn tf2_listener_non_hex_suffix_and_genuine_mismatches_are_refused() {
    // Non-hex suffix `/transform_listener_impl_custom` must NOT match a hex name.
    let f = Fixture::new("tf2-custom");
    let log = f.record(
        "tf2_custom_node",
        &[(HEX_TAG_ENV, "transform_listener_impl_custom".into())],
    );
    let (_, err) = f.run_expect(
        "tf2_custom_node",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (HEX_TAG_ENV, "transform_listener_impl_5555559e19e0".into()),
        ],
        false,
    );
    let v = read_verdict(&log);
    assert_eq!(v["verdict"], "refused", "{v:#}");
    assert_eq!(v["refused_at"], "start", "{v:#}");
    assert!(
        err.contains("/transform_listener_impl_custom")
            && err.contains("/transform_listener_impl_5555559e19e0"),
        "refusal must name both nodes: {err}"
    );

    // Namespace mismatch is still refused.
    let f_ns = Fixture::new("tf2-ns");
    let log_ns = f_ns.record(
        "tf2_ns_mismatch",
        &[(HEX_TAG_ENV, "/global_costmap".into())],
    );
    let (_, err_ns) = f_ns.run_expect(
        "tf2_ns_mismatch",
        &[
            (REPLAY_ENV, log_ns.display().to_string()),
            (HEX_TAG_ENV, "/local_costmap".into()),
        ],
        false,
    );
    let v_ns = read_verdict(&log_ns);
    assert_eq!(v_ns["verdict"], "refused", "{v_ns:#}");
    assert!(
        err_ns.contains("/local_costmap") && err_ns.contains("/global_costmap"),
        "refusal must preserve namespaces: {err_ns}"
    );

    // Extra listener beyond recording is refused.
    let f_extra = Fixture::new("tf2-extra");
    let log_extra = f_extra.record("tf2_extra_listener", &[(HEX_TAG_ENV, "1".into())]);
    f_extra.run_expect(
        "tf2_extra_listener",
        &[
            (REPLAY_ENV, log_extra.display().to_string()),
            (HEX_TAG_ENV, "2".into()),
        ],
        false,
    );
    let v_extra = read_verdict(&log_extra);
    assert_eq!(v_extra["verdict"], "refused", "{v_extra:#}");
}

#[test]
#[serial]
fn shared_wait_set_multithreaded_executor_replays_identically_detects_divergence_and_edits() {
    let f = Fixture::new("mt-shared");
    let t_rec = f.path.join("mt-shared-rec.trace");
    let log = f.record_with_producer(
        "mt_shared_ws",
        "produce_mt_shared_ws",
        &[(TRACE_ENV, t_rec.display().to_string())],
    );
    assert_eq!(
        read_trace_values(&t_rec, "overlap", "shared_ws"),
        vec![1],
        "recording overlap was never reached"
    );
    eprintln!("OVERLAP_REACHED");
    assert_eq!(
        read_trace_values(&t_rec, "take", "/in_a"),
        vec![10, 20, 30, 40]
    );
    assert_eq!(
        read_trace_values(&t_rec, "take", "/in_b"),
        vec![100, 200, 300, 400]
    );
    assert_eq!(
        read_trace_values(&t_rec, "pub", "/out_a"),
        vec![11, 21, 31, 41]
    );
    assert_eq!(
        read_trace_values(&t_rec, "pub", "/out_b"),
        vec![102, 202, 302, 402]
    );

    // Repeat deterministic verify replay twice and assert literal values.
    for run_idx in 1..=2 {
        let t_rep = f.path.join(format!("mt-shared-rep-{run_idx}.trace"));
        f.run_expect(
            "mt_shared_ws",
            &[
                (REPLAY_ENV, log.display().to_string()),
                (TRACE_ENV, t_rep.display().to_string()),
            ],
            true,
        );
        let v = read_verdict(&log);
        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");
        assert!(
            v["watchdog"].is_null(),
            "run {run_idx} unexpected watchdog: {v:#}"
        );
        assert_eq!(v["segments_divergent"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["takes_not_replayed"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_compared"], 8, "run {run_idx}: {v:#}");
        assert_eq!(
            v["units_served"], v["units_recorded"],
            "run {run_idx}: {v:#}"
        );
        assert_eq!(
            read_trace_values(&t_rep, "take", "/in_a"),
            vec![10, 20, 30, 40]
        );
        assert_eq!(
            read_trace_values(&t_rep, "take", "/in_b"),
            vec![100, 200, 300, 400]
        );
        assert_eq!(
            read_trace_values(&t_rep, "pub", "/out_a"),
            vec![11, 21, 31, 41]
        );
        assert_eq!(
            read_trace_values(&t_rep, "pub", "/out_b"),
            vec![102, 202, 302, 402]
        );
    }

    // Divergence control: mutating /out_b callback output must be caught and
    // attributed to the exact node and topic.
    let t_mut = f.path.join("mt-shared-mut.trace");
    f.run_expect(
        "mt_shared_ws",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (MUTATE_ENV, "1".into()),
            (TRACE_ENV, t_mut.display().to_string()),
        ],
        true,
    );
    let v_div = read_verdict(&log);
    assert_eq!(v_div["verdict"], "diverged", "{v_div:#}");
    assert!(
        v_div["watchdog"].is_null(),
        "mutate unexpected watchdog: {v_div:#}"
    );
    assert!(v_div["input_mismatch"].is_null(), "{v_div:#}");
    assert_eq!(v_div["culprit"]["node"], "/bt_navigator", "{v_div:#}");
    assert_eq!(v_div["culprit"]["topic"], "/out_b", "{v_div:#}");
    assert_eq!(
        read_trace_values(&t_mut, "pub", "/out_b"),
        vec![102, 1199, 302, 402]
    );

    // Edit replay on the same shared wait-set recording completes cleanly
    // without AB-BA deadlock on wait_mutex.
    let t_edit = f.path.join("mt-shared-edit.trace");
    f.run_expect(
        "mt_shared_ws",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (REPLAY_MODE_ENV, "edit".into()),
            (TRACE_ENV, t_edit.display().to_string()),
        ],
        true,
    );
    let report = read_edit_report(&log);
    assert_eq!(report["status"], "complete", "{report:#}");
    assert_eq!(
        read_trace_values(&t_edit, "pub", "/out_a"),
        vec![11, 21, 31, 41]
    );
    assert_eq!(
        read_trace_values(&t_edit, "pub", "/out_b"),
        vec![102, 202, 302, 402]
    );
}

#[test]
#[serial]
fn shared_wait_set_same_thread_multi_sub_drain_with_clock_replays_without_stall() {
    let f = Fixture::new("mt-multi-sub-clock");
    let t_rec = f.path.join("mt-multi-sub-clock-rec.trace");
    let log = f.record_with_producer(
        "mt_multi_sub_clock",
        "produce_mt_multi_sub_clock",
        &[(TRACE_ENV, t_rec.display().to_string())],
    );
    assert_eq!(read_trace_values(&t_rec, "take", "/in_a"), vec![20]);
    assert_eq!(read_trace_values(&t_rec, "take", "/in_b"), vec![10]);
    assert_eq!(read_trace_values(&t_rec, "take", "/in_c"), vec![100]);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out_a"), vec![21]);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out_b"), vec![11]);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out_c"), vec![101]);

    for run_idx in 1..=2 {
        let t_rep = f
            .path
            .join(format!("mt-multi-sub-clock-rep-{run_idx}.trace"));
        f.run_expect(
            "mt_multi_sub_clock",
            &[
                (REPLAY_ENV, log.display().to_string()),
                (TRACE_ENV, t_rep.display().to_string()),
            ],
            true,
        );
        let v = read_verdict(&log);
        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");
        assert!(
            v["watchdog"].is_null(),
            "run {run_idx} unexpected watchdog: {v:#}"
        );
        assert_eq!(v["takes_not_replayed"], 0, "run {run_idx}: {v:#}");
        assert_eq!(read_trace_values(&t_rep, "take", "/in_a"), vec![20]);
        assert_eq!(read_trace_values(&t_rep, "take", "/in_b"), vec![10]);
        assert_eq!(read_trace_values(&t_rep, "take", "/in_c"), vec![100]);
        assert_eq!(read_trace_values(&t_rep, "pub", "/out_a"), vec![21]);
        assert_eq!(read_trace_values(&t_rep, "pub", "/out_b"), vec![11]);
        assert_eq!(read_trace_values(&t_rep, "pub", "/out_c"), vec![101]);
    }
}

#[test]
#[serial]
fn shared_wait_set_leftover_ready_take_before_first_wait_replays_identically() {
    let f = Fixture::new("mt-leftover");
    let t_rep = f.path.join("mt-leftover-rep.trace");
    let log = f.record_with_producer("mt_leftover_take", "produce_mt_leftover", &[]);
    f.run_expect(
        "mt_leftover_take",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (TRACE_ENV, t_rep.display().to_string()),
        ],
        true,
    );
    let v = read_verdict(&log);
    assert_eq!(v["verdict"], "identical", "{v:#}");
    assert_eq!(v["takes_not_replayed"], 0, "{v:#}");
    assert_eq!(v["outputs_compared"], 3, "{v:#}");
    assert_eq!(read_trace_values(&t_rep, "take", "/in_a"), vec![11, 33]);
    assert_eq!(read_trace_values(&t_rep, "take", "/in_b"), vec![22]);
    assert_eq!(read_trace_values(&t_rep, "pub", "/out_a"), vec![12]);
    assert_eq!(read_trace_values(&t_rep, "pub", "/out_b"), vec![24, 36]);
}

#[test]
#[serial]
fn shared_wait_set_sibling_timeout_drives_non_publishing_timer_identically() {
    let f = Fixture::new("mt-sibling-timer");
    let t_rec = f.path.join("mt-timer-rec.trace");
    let t_rep = f.path.join("mt-timer-rep.trace");
    let log = f.record_with_producer(
        "mt_sibling_timer",
        "produce_mt_sibling_timer",
        &[(TRACE_ENV, t_rec.display().to_string())],
    );
    assert_eq!(read_trace_values(&t_rec, "pub", "/out_a"), vec![11]);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out_b"), vec![150]);

    f.run_expect(
        "mt_sibling_timer",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (TRACE_ENV, t_rep.display().to_string()),
        ],
        true,
    );
    let v = read_verdict(&log);
    assert_eq!(v["verdict"], "identical", "{v:#}");
    assert_eq!(v["segments_divergent"], 0, "{v:#}");
    assert_eq!(v["takes_not_replayed"], 0, "{v:#}");
    assert_eq!(v["outputs_compared"], 2, "{v:#}");
    assert_eq!(read_trace_values(&t_rep, "take", "/in_a"), vec![10]);
    assert_eq!(read_trace_values(&t_rep, "take", "/in_b"), vec![100]);
    assert_eq!(read_trace_values(&t_rep, "pub", "/out_a"), vec![11]);
    assert_eq!(read_trace_values(&t_rep, "pub", "/out_b"), vec![150]);
}

#[test]
#[serial]
fn shared_wait_set_rclcpp_mixer_with_clock_and_timer_replays_identically() {
    // Hand-written literal oracle expectations for the controlled ROS-time
    // schedule in produce_mt_mixer / run_mt_mixer:
    //   /a(1) holds Group 1 across t=100 ms -> t=120 ms -> Timer #1 at 120 ms:
    //     (0 + 1) * 1000 + 120 = 1120 (NOT 1100!)
    //   /a(2) -> 1122; Timer #2 at 200 ms -> 1122 * 1000 + 200 = 1_122_200
    //   /a(3) -> 1_122_203; Timer #3 at 300 ms -> 1_122_203 * 1000 + 300 = 1_122_203_300
    let expected_a = vec![1i64, 2, 3];
    let expected_out = vec![1120i64, 1_122_200, 1_122_203_300];

    let f = Fixture::new("mt-mixer");
    let t_rec = f.path.join("mt-mixer-rec.trace");
    let log = f.record_with_producer(
        "mt_mixer",
        "produce_mt_mixer",
        &[(TRACE_ENV, t_rec.display().to_string())],
    );
    assert_eq!(read_trace_values(&t_rec, "take", "/a"), expected_a);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out"), expected_out);

    for run_idx in 1..=2 {
        let t_rep = f.path.join(format!("mt-mixer-rep-{run_idx}.trace"));
        f.run_expect(
            "mt_mixer",
            &[
                (REPLAY_ENV, log.display().to_string()),
                (TRACE_ENV, t_rep.display().to_string()),
            ],
            true,
        );
        let v = read_verdict(&log);
        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");
        assert_eq!(v["segments_divergent"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_before_first_event"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["takes_not_replayed"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_compared"], 3, "run {run_idx}: {v:#}");
        assert_eq!(
            v["units_served"], v["units_recorded"],
            "run {run_idx}: {v:#}"
        );
        assert_eq!(read_trace_values(&t_rep, "take", "/a"), expected_a);
        assert_eq!(read_trace_values(&t_rep, "pub", "/out"), expected_out);
    }

    // Divergence control: mutating timer output (+777 per fire) must produce
    // the exact mutated literal on Timer #1 (1120 + 777 = 1897) and diverge on /out.
    let t_mut = f.path.join("mt-mixer-mut.trace");
    f.run_expect(
        "mt_mixer",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (MUTATE_ENV, "1".into()),
            (TRACE_ENV, t_mut.display().to_string()),
        ],
        true,
    );
    let v_div = read_verdict(&log);
    assert_eq!(v_div["verdict"], "diverged", "{v_div:#}");
    assert!(v_div["input_mismatch"].is_null(), "{v_div:#}");
    assert_eq!(v_div["culprit"]["node"], "/mixer", "{v_div:#}");
    assert_eq!(v_div["culprit"]["topic"], "/out", "{v_div:#}");
    assert_eq!(
        read_trace_values(&t_mut, "pub", "/out").first(),
        Some(&1897)
    );
}

#[test]
#[serial]
fn shared_wait_set_sibling_handoff_prevents_timer_theft_and_unanchored_outputs() {
    // Hand-written literal oracle expectations for produce_mt_handoff_race:
    //   /a(1) -> state = 1; /clock crosses 100 ms during take_turn_for, then
    //   advances to 130 ms before Timer #1 fires: 1 * 1000 + 130 = 1130 (NOT 1100!).
    //   /a(2) -> state = 1132; Timer #2 at 200 ms: 1132 * 1000 + 200 = 1_132_200.
    let expected_a = vec![1i64, 2];
    let expected_out = vec![1130i64, 1_132_200];

    let f = Fixture::new("mt-handoff-race");
    let t_rec = f.path.join("mt-handoff-rec.trace");
    let log = f.record_with_producer(
        "mt_handoff_race",
        "produce_mt_handoff_race",
        &[(TRACE_ENV, t_rec.display().to_string())],
    );
    assert_eq!(read_trace_values(&t_rec, "take", "/a"), expected_a);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out"), expected_out);

    for run_idx in 1..=2 {
        let t_rep = f.path.join(format!("mt-handoff-rep-{run_idx}.trace"));
        f.run_expect(
            "mt_handoff_race",
            &[
                (REPLAY_ENV, log.display().to_string()),
                (TRACE_ENV, t_rep.display().to_string()),
            ],
            true,
        );
        let v = read_verdict(&log);
        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");
        assert_eq!(v["segments_divergent"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_before_first_event"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["takes_not_replayed"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_compared"], 2, "run {run_idx}: {v:#}");
        assert_eq!(
            v["units_served"], v["units_recorded"],
            "run {run_idx}: {v:#}"
        );
        assert_eq!(read_trace_values(&t_rep, "take", "/a"), expected_a);
        assert_eq!(read_trace_values(&t_rep, "pub", "/out"), expected_out);
    }
}

#[test]
#[serial]
fn shared_wait_set_timer_and_ready_sub_in_one_wait_never_drops_take_on_sibling_clear() {
    // Hand-written literal oracle expectations for produce_mt_timer_sub_wipe:
    //   Wait with timer due (100 ms) AND sub_a(7) ready:
    //     Timer #1 runs first: 0 * 1000 + 100 = 100
    //     /a(7) taken next: state = 100 + 7 = 107
    //     Timer #2 at 200 ms: 107 * 1000 + 200 = 107_200 (NOT 100_200!).
    let expected_a = vec![7i64];
    let expected_out = vec![100i64, 107_200];

    let f = Fixture::new("mt-timer-sub-wipe");
    let t_rec = f.path.join("mt-wipe-rec.trace");
    let log = f.record_with_producer(
        "mt_timer_sub_wipe",
        "produce_mt_timer_sub_wipe",
        &[(TRACE_ENV, t_rec.display().to_string())],
    );
    assert_eq!(read_trace_values(&t_rec, "take", "/a"), expected_a);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out"), expected_out);

    for run_idx in 1..=2 {
        let t_rep = f.path.join(format!("mt-wipe-rep-{run_idx}.trace"));
        f.run_expect(
            "mt_timer_sub_wipe",
            &[
                (REPLAY_ENV, log.display().to_string()),
                (TRACE_ENV, t_rep.display().to_string()),
            ],
            true,
        );
        let v = read_verdict(&log);
        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");
        assert_eq!(v["segments_divergent"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_before_first_event"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["takes_not_replayed"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_compared"], 2, "run {run_idx}: {v:#}");
        assert_eq!(
            v["units_served"], v["units_recorded"],
            "run {run_idx}: {v:#}"
        );
        assert_eq!(read_trace_values(&t_rep, "take", "/a"), expected_a);
        assert_eq!(read_trace_values(&t_rep, "pub", "/out"), expected_out);
    }
}

#[test]
#[serial]
fn shared_wait_set_independent_group_non_publishing_timer_fires_during_sibling_busy_span() {
    let f = Fixture::new("mt-indep-timer");
    let t_rec = f.path.join("mt-indep-rec.trace");
    let t_rep = f.path.join("mt-indep-rep.trace");
    let log = f.record_with_producer(
        "mt_independent_timer",
        "produce_mt_independent_timer",
        &[(TRACE_ENV, t_rec.display().to_string())],
    );
    assert_eq!(read_trace_values(&t_rec, "take", "/in_a"), vec![10]);
    assert_eq!(read_trace_values(&t_rec, "take", "/in_b"), vec![100]);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out_a"), vec![11]);
    assert_eq!(read_trace_values(&t_rec, "pub", "/out_b"), vec![150]);

    f.run_expect(
        "mt_independent_timer",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (TRACE_ENV, t_rep.display().to_string()),
        ],
        true,
    );
    let v = read_verdict(&log);
    assert_eq!(v["verdict"], "identical", "{v:#}");
    assert_eq!(v["segments_divergent"], 0, "{v:#}");
    assert_eq!(v["takes_not_replayed"], 0, "{v:#}");
    assert_eq!(v["outputs_compared"], 2, "{v:#}");
    assert_eq!(read_trace_values(&t_rep, "take", "/in_a"), vec![10]);
    assert_eq!(read_trace_values(&t_rep, "take", "/in_b"), vec![100]);
    assert_eq!(read_trace_values(&t_rep, "pub", "/out_a"), vec![11]);
    assert_eq!(read_trace_values(&t_rep, "pub", "/out_b"), vec![150]);
}

#[test]
#[serial]
fn unwaited_thread_pool_worker_remains_not_replayable() {
    let f = Fixture::new("mt-pool-refuse");
    let log = f.record_with_producer("mt_unwaited_taker", "produce_mt_unwaited_taker", &[]);
    let (_, err) = f.run_expect(
        "mt_unwaited_taker",
        &[(REPLAY_ENV, log.display().to_string())],
        false,
    );
    assert!(
        err.contains("MultiThreadedExecutor") || err.contains("not replayable"),
        "expected unwaited pool worker refusal, got: {err}"
    );
}
