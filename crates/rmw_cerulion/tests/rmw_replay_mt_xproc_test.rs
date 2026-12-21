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
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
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
            type_id_: 8, // ROS_TYPE_INT64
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
            "mt_leftover_take" => run_mt_leftover_take(),
            "produce_mt_leftover" => produce_mt_leftover(),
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

    let mut got = 0usize;
    let deadline = Instant::now() + Duration::from_secs(10);
    while got < 6 {
        let (ret, ready) = wait_subs(ws, &[tf_sub], 50);
        if ret == RMW_RET_OK && !ready.is_empty() {
            while let Some(val) = take_i64(tf_sub) {
                publish_i64(out_pub, val + 1);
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
    if recording {
        touch_marker("done");
    } else {
        let _ = wait_subs(ws, &[tf_sub], 10);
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
    let offsets = [100i64, 200, 300];
    let mut received = [0usize; 3];
    let rounds = 4usize;

    let deadline = Instant::now() + Duration::from_secs(10);
    while received.iter().any(|&c| c < rounds) {
        let (ret, ready) = wait_subs(ws, &subs, 50);
        if ret == RMW_RET_OK {
            for idx in ready {
                while received[idx] < rounds {
                    let Some(v) = take_i64(subs[idx]) else {
                        break;
                    };
                    publish_i64(pubs[idx], v + offsets[idx]);
                    received[idx] += 1;
                }
            }
        }
        assert!(
            Instant::now() < deadline,
            "timed out waiting for multi-listener messages, received={received:?}"
        );
    }
    if recording {
        touch_marker("done");
    } else if edit_mode {
        let deadline = Instant::now() + Duration::from_secs(5);
        while !INTERRUPTED.load(Ordering::Relaxed) && Instant::now() < deadline {
            let _ = wait_subs(ws, &subs, 20);
        }
    } else {
        let _ = wait_subs(ws, &subs, 10);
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

    let subs = [SendPtr(sub_a), SendPtr(sub_b)];
    let pubs = [SendPtr(pub_a), SendPtr(pub_b)];
    let ws_ptr = SendPtr(ws);

    let mut workers = Vec::new();
    for worker_id in 0..2usize {
        let wait_mutex = Arc::clone(&wait_mutex);
        let done_count = Arc::clone(&done_count);
        let stop = Arc::clone(&stop);
        let started_marked = Arc::clone(&started_marked);
        let worker_waits = Arc::clone(&worker_waits);
        let overlap_state = Arc::clone(&overlap_state);
        workers.push(std::thread::spawn(move || {
            let sub_slice = [subs[0].get(), subs[1].get()];
            let deadline = Instant::now() + Duration::from_secs(12);
            let mut ran_callback = false;
            while (!stop.load(Ordering::Acquire) || (!recording && !edit_mode && ran_callback))
                && Instant::now() < deadline
            {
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
                        ran_callback = false;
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
                // Outside wait_mutex: take and execute callback.
                if let Some(val) = take_i64(sub_slice[idx]) {
                    ran_callback = true;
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
                    }
                    let out_val = if idx == 1 && mutate && val == 200 {
                        val + 999
                    } else {
                        val + if idx == 0 { 1 } else { 2 }
                    };
                    publish_i64(pubs[idx].get(), out_val);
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
        let _ = wait_subs(ws, &[sub_a, sub_b], 10);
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

    if recording {
        wait_marker("batch1");
        let (ret, ready) = wait_subs(ws, &[sub_a, sub_b], 1000);
        assert_eq!(ret, RMW_RET_OK);
        assert_eq!(ready, vec![0, 1], "both subs must be ready in one wait");
        // Worker 0 takes /in_a and publishes /out_a.
        let va = take_i64(sub_a).expect("take /in_a");
        publish_i64(pub_a, va + 1);
        // Worker 1 takes leftover /in_b BEFORE calling rmw_wait, publishes
        // /out_b, and THEN calls rmw_wait on the SAME shared wait set `ws`.
        let sb = SendPtr(sub_b);
        let pb = SendPtr(pub_b);
        let wsp = SendPtr(ws);
        let sa = SendPtr(sub_a);
        let w1 = std::thread::spawn(move || {
            let vb = take_i64(sb.get()).expect("leftover take /in_b");
            publish_i64(pb.get(), vb + 2);
            touch_marker("batch2");
            let deadline = Instant::now() + Duration::from_secs(5);
            loop {
                let (ret, ready) = wait_subs(wsp.get(), &[sa.get(), sb.get()], 50);
                if ret == RMW_RET_OK && ready.contains(&0) {
                    let va2 = take_i64(sa.get()).expect("take second /in_a");
                    publish_i64(pb.get(), va2 + 3);
                    break;
                }
                assert!(
                    Instant::now() < deadline,
                    "timed out waiting for second /in_a"
                );
            }
        });
        w1.join().unwrap();
        touch_marker("done");
    } else {
        // Replay with 2 worker threads sharing `ws` behind `wait_mutex`.
        let wait_mutex = Arc::new(Mutex::new(VecDeque::<usize>::new()));
        let done = Arc::new(AtomicUsize::new(0));
        let subs = [SendPtr(sub_a), SendPtr(sub_b)];
        let pubs = [SendPtr(pub_a), SendPtr(pub_b)];
        let wsp = SendPtr(ws);
        let mut workers = Vec::new();
        for _ in 0..2 {
            let wm = Arc::clone(&wait_mutex);
            let d = Arc::clone(&done);
            workers.push(std::thread::spawn(move || {
                let s = [subs[0].get(), subs[1].get()];
                let deadline = Instant::now() + Duration::from_secs(10);
                while d.load(Ordering::Acquire) < 3 && Instant::now() < deadline {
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
                            let (p, out) = match (i, v) {
                                (0, 11) => (pubs[0].get(), v + 1),
                                (1, 22) => (pubs[1].get(), v + 2),
                                (0, 33) => (pubs[1].get(), v + 3),
                                other => panic!("unexpected replay take {other:?}"),
                            };
                            publish_i64(p, out);
                            d.fetch_add(1, Ordering::AcqRel);
                        }
                    }
                }
            }));
        }
        for w in workers {
            w.join().unwrap();
        }
        assert_eq!(done.load(Ordering::Acquire), 3);
        let _ = wait_subs(ws, &[sub_a, sub_b], 10);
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
    let log = f.record_with_producer(
        "tf2_single",
        "produce_tf2_single",
        &[(HEX_TAG_ENV, "555556a4a180".into())],
    );
    f.run_expect(
        "tf2_single",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (HEX_TAG_ENV, "5555559e19e0".into()),
        ],
        true,
    );
    let v = read_verdict(&log);
    assert_eq!(v["verdict"], "identical", "{v:#}");
    assert_eq!(v["takes_not_replayed"], 0, "{v:#}");
    assert_eq!(v["outputs_compared"], 6, "{v:#}");

    // 2. Two root-namespace listeners + one namespaced listener in one process,
    // verified in both verify mode and edit mode.
    let f2 = Fixture::new("tf2-multi");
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
        ],
        true,
    );
    let v2 = read_verdict(&log2);
    assert_eq!(v2["verdict"], "identical", "{v2:#}");
    assert_eq!(v2["takes_not_replayed"], 0, "{v2:#}");
    assert_eq!(v2["outputs_compared"], 12, "{v2:#}");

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
    let log = f.record_with_producer("mt_shared_ws", "produce_mt_shared_ws", &[]);

    // Repeat deterministic verify replay twice.
    for run_idx in 1..=2 {
        f.run_expect(
            "mt_shared_ws",
            &[(REPLAY_ENV, log.display().to_string())],
            true,
        );
        let v = read_verdict(&log);
        assert_eq!(v["verdict"], "identical", "run {run_idx}: {v:#}");
        assert_eq!(v["segments_divergent"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["takes_not_replayed"], 0, "run {run_idx}: {v:#}");
        assert_eq!(v["outputs_compared"], 8, "run {run_idx}: {v:#}");
        assert_eq!(
            v["units_served"], v["units_recorded"],
            "run {run_idx}: {v:#}"
        );
    }

    // Divergence control: mutating /out_b callback output must be caught and
    // attributed to the exact node and topic.
    f.run_expect(
        "mt_shared_ws",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (MUTATE_ENV, "1".into()),
        ],
        true,
    );
    let v_div = read_verdict(&log);
    assert_eq!(v_div["verdict"], "diverged", "{v_div:#}");
    assert!(v_div["input_mismatch"].is_null(), "{v_div:#}");
    assert_eq!(v_div["culprit"]["node"], "/bt_navigator", "{v_div:#}");
    assert_eq!(v_div["culprit"]["topic"], "/out_b", "{v_div:#}");

    // Edit replay on the same shared wait-set recording completes cleanly
    // without AB-BA deadlock on wait_mutex.
    f.run_expect(
        "mt_shared_ws",
        &[
            (REPLAY_ENV, log.display().to_string()),
            (REPLAY_MODE_ENV, "edit".into()),
        ],
        true,
    );
    let report = read_edit_report(&log);
    assert_eq!(report["status"], "complete", "{report:#}");
}

#[test]
#[serial]
fn shared_wait_set_leftover_ready_take_before_first_wait_replays_identically() {
    let f = Fixture::new("mt-leftover");
    let log = f.record_with_producer("mt_leftover_take", "produce_mt_leftover", &[]);
    f.run_expect(
        "mt_leftover_take",
        &[(REPLAY_ENV, log.display().to_string())],
        true,
    );
    let v = read_verdict(&log);
    assert_eq!(v["verdict"], "identical", "{v:#}");
    assert_eq!(v["takes_not_replayed"], 0, "{v:#}");
    assert_eq!(v["outputs_compared"], 3, "{v:#}");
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
