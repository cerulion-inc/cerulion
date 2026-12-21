// SPDX-License-Identifier: AGPL-3.0-only
#![cfg(unix)]
//! Integration tests for loaned-take safety:
//! - subscription loans require explicit `ROS_DISABLE_LOANED_MESSAGES=0`
//! - forged loaned takes register array ranges with the heap hook and
//!   abort naming the topic on `free()`/`realloc()`, and fall back to private
//!   copies when no heap hook is active
//! - subscriptions whose loans are never returned past the bound disable
//!   loans (`can_loan_messages = false`) with one warning naming the topic,
//!   while retaining consumers that DO return loans keep loaning.
//!
//! Run serially:
//! ```bash
//! cargo test -p rmw_cerulion --test rmw_loaned_take_safety_test -- --test-threads=1
//! ```

use serial_test::serial;
use std::ffi::{CString, OsString};
use std::os::raw::{c_char, c_void};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;
use tracing_test::traced_test;

use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::heaphook::{
    HookApi, HookReleaseCallback, TestHookGuard, RC_ERR_OVERLAP, RC_ERR_UNKNOWN, RC_OK,
};
use rmw_cerulion::runtime::SubscriptionData;
use rmw_cerulion::take_gate::RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD;
use rmw_cerulion::*;

const ROS_TYPE_FLOAT: u8 = 1;
const ROS_TYPE_DOUBLE: u8 = 2;
const ROS_TYPE_STRING: u8 = 16;

const GROWTH_CHILD_ENV: &str = "CER_RMW_LOANED_GROWTH_CHILD";
const SHUTDOWN_CHILD_ENV: &str = "CER_RMW_LOANED_SHUTDOWN_CHILD";

extern "C" {
    fn calloc(nmemb: usize, size: usize) -> *mut c_void;
    fn realloc(ptr: *mut c_void, size: usize) -> *mut c_void;
    fn free(ptr: *mut c_void);
}

fn cstr(s: &str) -> *const c_char {
    CString::new(s).expect("cstr").into_raw()
}

static UNIQUE: AtomicU64 = AtomicU64::new(0);

fn unique_suffix() -> u64 {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::SystemTime::UNIX_EPOCH)
        .expect("clock")
        .as_nanos() as u64;
    nanos ^ UNIQUE.fetch_add(1, Ordering::Relaxed)
}

struct LoanEnvGuard {
    prev: Option<OsString>,
}

impl LoanEnvGuard {
    fn set(value: &str) -> Self {
        let prev = std::env::var_os("ROS_DISABLE_LOANED_MESSAGES");
        std::env::set_var("ROS_DISABLE_LOANED_MESSAGES", value);
        Self { prev }
    }

    fn unset() -> Self {
        let prev = std::env::var_os("ROS_DISABLE_LOANED_MESSAGES");
        std::env::remove_var("ROS_DISABLE_LOANED_MESSAGES");
        Self { prev }
    }
}

impl Drop for LoanEnvGuard {
    fn drop(&mut self) {
        match &self.prev {
            Some(v) => std::env::set_var("ROS_DISABLE_LOANED_MESSAGES", v),
            None => std::env::remove_var("ROS_DISABLE_LOANED_MESSAGES"),
        }
    }
}

fn default_qos() -> ffi::rmw_qos_profile_t {
    ffi::rmw_qos_profile_t {
        history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth: 10,
        reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        durability: ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE,
        deadline: ffi::rmw_time_t { sec: 0, nsec: 0 },
        lifespan: ffi::rmw_time_t { sec: 0, nsec: 0 },
        liveliness: ffi::RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
        liveliness_lease_duration: ffi::rmw_time_t { sec: 0, nsec: 0 },
        avoid_ros_namespace_conventions: false,
    }
}

unsafe fn setup_node(name: &str) -> (*mut ffi::rmw_node_t, ()) {
    let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
    let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
    assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
    let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
    assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
    Box::leak(options);
    let node = rmw_create_node(context, cstr(name), cstr("/"));
    assert!(!node.is_null());
    (node, ())
}

fn c_member(
    name: &str,
    type_id: u8,
    offset: u32,
) -> ffi::rosidl_typesupport_introspection_c__MessageMember {
    ffi::rosidl_typesupport_introspection_c__MessageMember {
        name_: cstr(name),
        type_id_: type_id,
        offset_: offset,
        ..Default::default()
    }
}

// ── Fixed POD message (Point) ─────────────────────────────────────────────

#[repr(C)]
#[derive(Clone, Copy)]
struct CPoint {
    x: f64,
    y: f64,
    z: f64,
}

fn point_ts(unique: &str) -> *const ffi::rosidl_message_type_support_t {
    let members = Box::leak(
        vec![
            c_member("x", ROS_TYPE_DOUBLE, 0),
            c_member("y", ROS_TYPE_DOUBLE, 8),
            c_member("z", ROS_TYPE_DOUBLE, 16),
        ]
        .into_boxed_slice(),
    );
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("rmw_safety__msg"),
            message_name_: cstr(unique),
            member_count_: 3,
            size_of_: std::mem::size_of::<CPoint>(),
            members_: members.as_ptr(),
            ..Default::default()
        },
    ));
    Box::leak(Box::new(ffi::rosidl_message_type_support_t {
        typesupport_identifier: cstr("rosidl_typesupport_introspection_c"),
        data: mm as *const _ as *const c_void,
        ..Default::default()
    }))
}

// ── Forgeable message (LaserScan-shaped: float32[] ranges) ───────────────

#[repr(C)]
struct CF32Seq {
    data: *mut f32,
    size: usize,
    capacity: usize,
    #[cfg(cerulion_has_is_rosidl_buffer)]
    is_rosidl_buffer: bool,
    #[cfg(cerulion_has_is_rosidl_buffer)]
    owns_rosidl_buffer: bool,
}

#[repr(C)]
struct CScan {
    angle_min: f32,
    ranges: CF32Seq,
}

unsafe extern "C" fn scan_init(
    msg: *mut c_void,
    _init: ffi::rosidl_runtime_c__message_initialization,
) {
    let m = &mut *(msg as *mut CScan);
    m.angle_min = 0.0;
    m.ranges.data = std::ptr::null_mut();
    m.ranges.size = 0;
    m.ranges.capacity = 0;
}

unsafe extern "C" fn scan_fini(msg: *mut c_void) {
    let m = &mut *(msg as *mut CScan);
    if !m.ranges.data.is_null() {
        free(m.ranges.data as *mut c_void);
        m.ranges.data = std::ptr::null_mut();
    }
    m.ranges.size = 0;
    m.ranges.capacity = 0;
}

fn scan_ts(unique: &str) -> *const ffi::rosidl_message_type_support_t {
    let mut ranges = c_member(
        "ranges",
        ROS_TYPE_FLOAT,
        std::mem::offset_of!(CScan, ranges) as u32,
    );
    ranges.is_array_ = true;
    let members =
        Box::leak(vec![c_member("angle_min", ROS_TYPE_FLOAT, 0), ranges].into_boxed_slice());
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("rmw_safety__msg"),
            message_name_: cstr(unique),
            member_count_: 2,
            size_of_: std::mem::size_of::<CScan>(),
            members_: members.as_ptr(),
            init_function: Some(scan_init),
            fini_function: Some(scan_fini),
            ..Default::default()
        },
    ));
    Box::leak(Box::new(ffi::rosidl_message_type_support_t {
        typesupport_identifier: cstr("rosidl_typesupport_introspection_c"),
        data: mm as *const _ as *const c_void,
        ..Default::default()
    }))
}

// ── Non-loanable message (string-only) ───────────────────────────────────

#[repr(C)]
struct CRosString {
    data: *mut u8,
    size: usize,
    capacity: usize,
}

fn string_only_ts(unique: &str) -> *const ffi::rosidl_message_type_support_t {
    let members = Box::leak(vec![c_member("data", ROS_TYPE_STRING, 0)].into_boxed_slice());
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("rmw_safety__msg"),
            message_name_: cstr(unique),
            member_count_: 1,
            size_of_: std::mem::size_of::<CRosString>(),
            members_: members.as_ptr(),
            ..Default::default()
        },
    ));
    Box::leak(Box::new(ffi::rosidl_message_type_support_t {
        typesupport_identifier: cstr("rosidl_typesupport_introspection_c"),
        data: mm as *const _ as *const c_void,
        ..Default::default()
    }))
}

unsafe fn publish_scan(publisher: *const ffi::rmw_publisher_t, values: &[f32]) {
    let buf = calloc(values.len().max(1), std::mem::size_of::<f32>()) as *mut f32;
    std::ptr::copy_nonoverlapping(values.as_ptr(), buf, values.len());
    let msg = CScan {
        angle_min: -1.5,
        ranges: CF32Seq {
            data: buf,
            size: values.len(),
            capacity: values.len(),
            #[cfg(cerulion_has_is_rosidl_buffer)]
            is_rosidl_buffer: false,
            #[cfg(cerulion_has_is_rosidl_buffer)]
            owns_rosidl_buffer: false,
        },
    };
    assert_eq!(
        rmw_publish(
            publisher,
            &msg as *const _ as *const c_void,
            std::ptr::null_mut()
        ),
        RMW_RET_OK
    );
    free(buf as *mut c_void);
}

// ── Fake heap hook tracking segment registrations & release callback ──────

#[derive(Default)]
struct FakeHookState {
    segments: Vec<(usize, usize, usize)>,
    cb: HookReleaseCallback,
    register_calls: usize,
    unregister_calls: usize,
    set_cb_calls: usize,
    fail_after_n: Option<usize>,
}

static FAKE_HOOK: Mutex<FakeHookState> = Mutex::new(FakeHookState {
    segments: Vec::new(),
    cb: None,
    register_calls: 0,
    unregister_calls: 0,
    set_cb_calls: 0,
    fail_after_n: None,
});

unsafe extern "C" fn fake_register(start: *mut c_void, len: usize, cookie: usize) -> i32 {
    let mut g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
    let idx = g.register_calls;
    g.register_calls += 1;
    if let Some(limit) = g.fail_after_n {
        if idx >= limit {
            return RC_ERR_OVERLAP;
        }
    }
    g.segments.push((start as usize, len, cookie));
    RC_OK
}

unsafe extern "C" fn fake_unregister(start: *mut c_void) -> i32 {
    let mut g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
    g.unregister_calls += 1;
    if let Some(pos) = g.segments.iter().position(|(s, _, _)| *s == start as usize) {
        g.segments.swap_remove(pos);
        RC_OK
    } else {
        RC_ERR_UNKNOWN
    }
}

unsafe extern "C" fn fake_set_cb(cb: HookReleaseCallback) -> i32 {
    let mut g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
    g.set_cb_calls += 1;
    g.cb = cb;
    RC_OK
}

fn install_tracking_hook() -> TestHookGuard {
    {
        let mut g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
        g.segments.clear();
        g.cb = None;
        g.register_calls = 0;
        g.unregister_calls = 0;
        g.set_cb_calls = 0;
        g.fail_after_n = None;
    }
    TestHookGuard::install(HookApi {
        register_segment: fake_register,
        unregister_segment: fake_unregister,
        set_release_callback: fake_set_cb,
        ..HookApi::inert()
    })
}

// =========================================================================
// Explicit opt-in for subscription loans
// =========================================================================

#[test]
#[serial]
#[traced_test]
fn subscription_loans_require_explicit_zero_env() {
    unsafe {
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("optin_node_{suffix}"));
        let qos = default_qos();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let pt_ts = point_ts(&format!("OptPt{suffix}"));
        let sc_ts = scan_ts(&format!("OptScan{suffix}"));
        let st_ts = string_only_ts(&format!("OptStr{suffix}"));

        // Unset -> false
        {
            let _env = LoanEnvGuard::unset();
            let t1 = CString::new(format!("/rmw_safety/unset_pt/{suffix}")).unwrap();
            let sub1 = rmw_create_subscription(node, pt_ts, t1.as_ptr(), &qos, &sub_opts);
            assert!(!sub1.is_null());
            assert!(
                !(*sub1).can_loan_messages,
                "unset ROS_DISABLE_LOANED_MESSAGES must not offer subscription loans"
            );
            assert_eq!(rmw_destroy_subscription(node, sub1), RMW_RET_OK);

            let t2 = CString::new(format!("/rmw_safety/unset_scan/{suffix}")).unwrap();
            let sub2 = rmw_create_subscription(node, sc_ts, t2.as_ptr(), &qos, &sub_opts);
            assert!(!sub2.is_null());
            assert!(
                !(*sub2).can_loan_messages,
                "unset ROS_DISABLE_LOANED_MESSAGES must not offer forged subscription loans"
            );
            assert_eq!(rmw_destroy_subscription(node, sub2), RMW_RET_OK);
        }

        // Non-"0" values -> false
        for bad in ["1", "", "true", "00", " 0"] {
            let _env = LoanEnvGuard::set(bad);
            let t = CString::new(format!("/rmw_safety/bad_{}/{suffix}", bad.len())).unwrap();
            let sub = rmw_create_subscription(node, pt_ts, t.as_ptr(), &qos, &sub_opts);
            assert!(!sub.is_null());
            assert!(
                !(*sub).can_loan_messages,
                "ROS_DISABLE_LOANED_MESSAGES={bad:?} must not offer subscription loans"
            );
            assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        }

        // Explicit "0" -> true for loanable types, false for non-loanable string-only type
        {
            let _env = LoanEnvGuard::set("0");
            let t1 = CString::new(format!("/rmw_safety/zero_pt/{suffix}")).unwrap();
            let sub1 = rmw_create_subscription(node, pt_ts, t1.as_ptr(), &qos, &sub_opts);
            assert!(!sub1.is_null());
            assert!(
                (*sub1).can_loan_messages,
                "ROS_DISABLE_LOANED_MESSAGES=0 must enable fixed subscription loans"
            );
            assert_eq!(rmw_destroy_subscription(node, sub1), RMW_RET_OK);

            let t2 = CString::new(format!("/rmw_safety/zero_scan/{suffix}")).unwrap();
            let sub2 = rmw_create_subscription(node, sc_ts, t2.as_ptr(), &qos, &sub_opts);
            assert!(!sub2.is_null());
            assert!(
                (*sub2).can_loan_messages,
                "ROS_DISABLE_LOANED_MESSAGES=0 must enable forgeable subscription loans"
            );
            assert_eq!(rmw_destroy_subscription(node, sub2), RMW_RET_OK);

            let t3 = CString::new(format!("/rmw_safety/zero_str/{suffix}")).unwrap();
            let sub3 = rmw_create_subscription(node, st_ts, t3.as_ptr(), &qos, &sub_opts);
            assert!(!sub3.is_null());
            assert!(
                !(*sub3).can_loan_messages,
                "string-only non-loanable type stays false even with ROS_DISABLE_LOANED_MESSAGES=0"
            );
            assert_eq!(rmw_destroy_subscription(node, sub3), RMW_RET_OK);
        }

        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =========================================================================
// Without heap hook: private copy, growth succeeds safely
// =========================================================================

#[test]
#[serial]
#[traced_test]
fn forged_loaned_take_without_heap_hook_serves_private_copy_and_growth_succeeds() {
    unsafe {
        assert!(
            rmw_cerulion::heaphook::active_hook().is_none(),
            "this test must run with no heap hook active"
        );
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("nohook_node_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = scan_ts(&format!("NoHookScan{suffix}"));
        let topic = CString::new(format!("/rmw_safety/nohook/{suffix}")).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());
        assert!((*sub).can_loan_messages);

        let input = [1.0_f32, 2.5, 3.75, 4.125];
        publish_scan(pub_, &input);

        let mut loaned: *mut c_void = std::ptr::null_mut();
        let mut taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());

        // Must be tracked as a private copy (no held SHM sample).
        {
            let data = &*((*sub).data as *const SubscriptionData);
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(inner.pending_takes.len(), 0);
            assert_eq!(inner.copied_takes.len(), 1);
        }

        // Growing the received array via libc `realloc` must succeed cleanly
        // because the buffer is a private heap copy, never an SHM address.
        let scan = &mut *(loaned as *mut CScan);
        assert_eq!(scan.ranges.size, input.len());
        let new_cap = input.len() * 4;
        let grown = realloc(
            scan.ranges.data as *mut c_void,
            new_cap * std::mem::size_of::<f32>(),
        ) as *mut f32;
        assert!(!grown.is_null());
        scan.ranges.data = grown;
        scan.ranges.capacity = new_cap;
        *scan.ranges.data.add(input.len()) = 99.0;
        scan.ranges.size = input.len() + 1;
        assert_eq!(*scan.ranges.data.add(0), 1.0);
        assert_eq!(*scan.ranges.data.add(input.len()), 99.0);

        assert_eq!(
            rmw_return_loaned_message_from_subscription(sub, loaned),
            RMW_RET_OK
        );
        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =========================================================================
// With heap hook: registers range, withdraws on return & destroy,
// and aborts naming topic if freed/grown
// =========================================================================

#[test]
#[serial]
#[traced_test]
fn forged_loaned_take_with_hook_registers_and_withdraws_ranges_on_return_and_destroy() {
    unsafe {
        let _hook = install_tracking_hook();
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("hookreg_node_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = scan_ts(&format!("HookScan{suffix}"));
        let topic = CString::new(format!("/rmw_safety/hookreg/{suffix}")).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());

        // 1. Hand out a loaned scan -> range registered; return -> withdrawn.
        publish_scan(pub_, &[1.0, 2.0, 3.0, 4.0]);
        let mut loaned: *mut c_void = std::ptr::null_mut();
        let mut taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());
        {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(
                g.segments.len(),
                1,
                "forged ranges array must be registered"
            );
            assert!(g.cb.is_some(), "release callback must be installed");
        }
        assert_eq!(
            rmw_return_loaned_message_from_subscription(sub, loaned),
            RMW_RET_OK
        );
        {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(
                g.segments.len(),
                0,
                "return must withdraw the registered loaned range"
            );
        }

        // 2. Hand out a loaned scan and destroy without returning -> withdrawn.
        publish_scan(pub_, &[5.0, 6.0, 7.0]);
        loaned = std::ptr::null_mut();
        taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());
        {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(g.segments.len(), 1);
        }
        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(
                g.segments.len(),
                0,
                "subscription destroy must withdraw unreturned loaned ranges"
            );
        }
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[ignore]
fn loaned_growth_abort_child() {
    if std::env::var(GROWTH_CHILD_ENV).as_deref() != Ok("1") {
        return;
    }
    unsafe {
        let _hook = install_tracking_hook();
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("grow_child_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = scan_ts(&format!("GrowScan{suffix}"));
        let topic_name = format!("/rmw_safety/laser_scan_grow/{suffix}");
        let topic = CString::new(topic_name).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        publish_scan(pub_, &[1.0, 2.0, 3.0]);

        let mut loaned: *mut c_void = std::ptr::null_mut();
        let mut taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());

        let scan = &*(loaned as *const CScan);
        let old_ptr = scan.ranges.data as usize;
        // Simulate the heap hook's `free()` interposer firing the registered
        // release callback for `old_ptr` when the received array is grown.
        let (cb, cookie) = {
            let mut g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            let pos = g
                .segments
                .iter()
                .position(|&(start, len, _)| old_ptr >= start && old_ptr < start + len)
                .expect("forged ranges pointer must lie in a registered segment");
            let (_, _, cookie) = g.segments.swap_remove(pos);
            (g.cb.expect("release callback installed"), cookie)
        };
        cb(old_ptr as *mut c_void, cookie);
        eprintln!("LOANED-GROWTH-CALLBACK-RETURNED");
    }
}

#[test]
#[serial]
#[traced_test]
fn freeing_a_loaned_forged_range_aborts_the_process_naming_the_topic() {
    use std::os::unix::process::ExitStatusExt;
    let exe = std::env::current_exe().expect("current_exe");
    let out = std::process::Command::new(exe)
        .args([
            "--exact",
            "loaned_growth_abort_child",
            "--ignored",
            "--nocapture",
            "--test-threads=1",
        ])
        .env(GROWTH_CHILD_ENV, "1")
        .output()
        .expect("spawn child");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        !stderr.contains("LOANED-GROWTH-CALLBACK-RETURNED"),
        "freeing a loaned range must abort, not return:\n{stderr}"
    );
    assert!(
        stderr.contains("/rmw_safety/laser_scan_grow/"),
        "fatal stderr message must name the topic:\n{stderr}"
    );
    assert_eq!(
        out.status.signal(),
        Some(libc::SIGABRT),
        "child must terminate via SIGABRT, got {:?}\n{stderr}",
        out.status
    );
}

// =========================================================================
// Unreturned-loan detector disables loans & warns once
// =========================================================================

#[test]
#[serial]
#[traced_test]
fn unreturned_loans_past_bound_clear_can_loan_messages_stop_growth_and_warn_once() {
    unsafe {
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("unret_node_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = point_ts(&format!("UnretPt{suffix}"));
        let topic_str = format!("/rmw_safety/unreturned/{suffix}");
        let topic = CString::new(topic_str.clone()).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());
        assert!((*sub).can_loan_messages);

        let bound = RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD;
        let mut held = Vec::new();
        for i in 1..=bound {
            let msg = CPoint {
                x: i as f64,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                rmw_publish(
                    pub_,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let mut loaned: *mut c_void = std::ptr::null_mut();
            let mut taken = false;
            assert_eq!(
                rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
                RMW_RET_OK
            );
            assert!(taken && !loaned.is_null());
            assert!(
                (*sub).can_loan_messages,
                "can_loan_messages must stay true at unreturned loan #{i} (<= {bound})"
            );
            held.push(loaned);
        }

        // Loan #(bound + 1) trips the detector: clears `can_loan_messages`,
        // emits one warning naming the topic, and keeps already handed-out
        // loans valid.
        let trigger_msg = CPoint {
            x: (bound + 1) as f64,
            y: 1.0,
            z: 2.0,
        };
        assert_eq!(
            rmw_publish(
                pub_,
                &trigger_msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        let mut loaned: *mut c_void = std::ptr::null_mut();
        let mut taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());
        held.push(loaned);
        assert!(
            !(*sub).can_loan_messages,
            "can_loan_messages must be cleared once unreturned loans pass {bound}"
        );

        let copies_at_disable = {
            let data = &*((*sub).data as *const SubscriptionData);
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            inner.copied_takes.len()
        };

        // Once `can_loan_messages` is cleared, rclcpp switches to plain
        // copying takes (`rmw_take`), so `copied_takes` stops growing while
        // messages continue to deliver cleanly.
        for extra in 0..5 {
            let msg = CPoint {
                x: (bound + 10 + extra) as f64,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                rmw_publish(
                    pub_,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );

            // Plain copying take receives the message cleanly.
            let mut plain = CPoint {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            };
            let mut plain_taken = false;
            assert_eq!(
                rmw_take(
                    sub,
                    &mut plain as *mut _ as *mut c_void,
                    &mut plain_taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(plain_taken);
            assert_eq!(plain.x, (bound + 10 + extra) as f64);
        }

        {
            let data = &*((*sub).data as *const SubscriptionData);
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(
                inner.copied_takes.len(),
                copies_at_disable,
                "copied_takes must stop growing after loans are disabled"
            );
        }

        // Earlier handed-out loans stay readable until subscription destroy.
        let first = &*(held[0] as *const CPoint);
        assert_eq!(first.x, 1.0);
        let last = &*(held[held.len() - 1] as *const CPoint);
        assert_eq!(last.x, (bound + 1) as f64);

        // Exactly one warning emitted naming the topic and rebuild remedy.
        logs_assert(|lines: &[&str]| {
            let matching: Vec<&&str> = lines
                .iter()
                .filter(|line| {
                    line.contains("WARN")
                        && line.contains(&topic_str)
                        && line.contains("zero returns ever observed")
                        && line.contains("Rebuild")
                })
                .collect();
            if matching.len() != 1 {
                return Err(format!(
                    "expected exactly 1 unreturned-loan warning naming {topic_str}, got {}:\n{}",
                    matching.len(),
                    lines.join("\n")
                ));
            }
            Ok(())
        });

        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[serial]
#[traced_test]
fn retaining_subscription_that_returns_loans_keeps_loaning_and_never_warns() {
    unsafe {
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("retaining_node_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = point_ts(&format!("RetainPt{suffix}"));
        let topic_str = format!("/rmw_safety/retaining/{suffix}");
        let topic = CString::new(topic_str.clone()).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());
        assert!((*sub).can_loan_messages);

        // Hold a sliding window of 6 loans (> 4, exercising the copy-past-reserve
        // path) across more than RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD + 20 takes.
        let mut ring = std::collections::VecDeque::new();
        let total_takes = RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD + 25;
        for i in 0..total_takes {
            let msg = CPoint {
                x: i as f64,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                rmw_publish(
                    pub_,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let mut loaned: *mut c_void = std::ptr::null_mut();
            let mut taken = false;
            assert_eq!(
                rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
                RMW_RET_OK
            );
            assert!(taken && !loaned.is_null());
            ring.push_back(loaned);
            if ring.len() > 6 {
                let oldest = ring.pop_front().unwrap();
                assert_eq!(
                    rmw_return_loaned_message_from_subscription(sub, oldest),
                    RMW_RET_OK
                );
            }
            assert!(
                (*sub).can_loan_messages,
                "a returning consumer must keep can_loan_messages == true (take #{i})"
            );
        }
        while let Some(ptr) = ring.pop_front() {
            assert_eq!(
                rmw_return_loaned_message_from_subscription(sub, ptr),
                RMW_RET_OK
            );
        }

        logs_assert(|lines: &[&str]| {
            let bad: Vec<&&str> = lines
                .iter()
                .filter(|line| line.contains("zero returns ever observed"))
                .collect();
            if !bad.is_empty() {
                return Err(format!(
                    "returning subscription must never emit unreturned-loan warning:\n{}",
                    lines.join("\n")
                ));
            }
            Ok(())
        });

        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[serial]
#[traced_test]
fn adopt_enabled_subscription_does_not_stall_after_unreturned_loan_fallback() {
    unsafe {
        let _hook = install_tracking_hook();
        let _env = LoanEnvGuard::set("0");
        let prev_adopt = std::env::var_os("CERULION_RMW_ADOPT_TAKE");
        let prev_budget = std::env::var_os("CERULION_RMW_ADOPT_TAKE_BUDGET");
        std::env::set_var("CERULION_RMW_ADOPT_TAKE", "1");
        // Match a 4-borrow service so 3 unreturned loans leave exactly 1
        // reserved borrow.
        std::env::set_var("CERULION_RMW_ADOPT_TAKE_BUDGET", "4");

        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("adopt_stall_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = scan_ts(&format!("AdoptStallScan{suffix}"));
        let topic = CString::new(format!("/rmw_safety/adopt_stall/{suffix}")).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);

        // Restore adopt env vars immediately after create.
        match prev_adopt {
            Some(v) => std::env::set_var("CERULION_RMW_ADOPT_TAKE", v),
            None => std::env::remove_var("CERULION_RMW_ADOPT_TAKE"),
        }
        match prev_budget {
            Some(v) => std::env::set_var("CERULION_RMW_ADOPT_TAKE_BUDGET", v),
            None => std::env::remove_var("CERULION_RMW_ADOPT_TAKE_BUDGET"),
        }

        assert!(!sub.is_null() && !pub_.is_null());
        assert!((*sub).can_loan_messages);
        {
            let data = &*((*sub).data as *const SubscriptionData);
            assert!(
                data.adopt.is_some(),
                "subscription must have adopt-take armed"
            );
        }

        // Drive unreturned loans past the threshold so 3 of 4 borrows are held
        // by unreturned zero-copy loans and loans are disabled.
        let trigger = RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD + 1;
        for i in 0..trigger {
            publish_scan(pub_, &[i as f32, 1.0]);
            let mut loaned: *mut c_void = std::ptr::null_mut();
            let mut taken = false;
            assert_eq!(
                rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
                RMW_RET_OK
            );
            assert!(taken && !loaned.is_null());
        }
        assert!(!(*sub).can_loan_messages);

        // Run plain `rmw_take` calls while retaining the latest message across
        // takes. Without bypassing adoption after unreturned-loan fallback,
        // the 1st retained adopted message pins the 4th borrow and the 2nd
        // take stalls.
        let mut retained: Vec<Box<CScan>> = Vec::new();
        for round in 0..5 {
            publish_scan(pub_, &[100.0 + round as f32, 2.0, 3.0]);
            let mut msg: Box<CScan> = Box::new(std::mem::zeroed());
            scan_init(&mut *msg as *mut _ as *mut c_void, 0);
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    sub,
                    &mut *msg as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(
                taken,
                "plain take round {round} must not stall when retaining latest messages"
            );
            assert_eq!(msg.ranges.size, 3);
            assert_eq!(*msg.ranges.data, 100.0 + round as f32);
            retained.push(msg);
        }

        for mut msg in retained {
            scan_fini(&mut *msg as *mut _ as *mut c_void);
        }
        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[serial]
#[traced_test]
fn large_cache_recovers_loan_delivery_on_first_return_past_threshold() {
    unsafe {
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("large_cache_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = point_ts(&format!("LargeCachePt{suffix}"));
        let topic = CString::new(format!("/rmw_safety/large_cache/{suffix}")).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());
        assert!((*sub).can_loan_messages);

        // Fill a cache past RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD (200
        // messages). Loans disable at threshold + 1; the remaining warmup
        // messages fall back to plain copying takes.
        let mut held_loans = Vec::new();
        for i in 1..=200 {
            let msg = CPoint {
                x: i as f64,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                rmw_publish(
                    pub_,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            if (*sub).can_loan_messages {
                let mut loaned: *mut c_void = std::ptr::null_mut();
                let mut taken = false;
                assert_eq!(
                    rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
                    RMW_RET_OK
                );
                assert!(taken && !loaned.is_null());
                held_loans.push(loaned);
            } else {
                let mut plain = CPoint {
                    x: 0.0,
                    y: 0.0,
                    z: 0.0,
                };
                let mut plain_taken = false;
                assert_eq!(
                    rmw_take(
                        sub,
                        &mut plain as *mut _ as *mut c_void,
                        &mut plain_taken,
                        std::ptr::null_mut()
                    ),
                    RMW_RET_OK
                );
                assert!(plain_taken);
                assert_eq!(plain.x, i as f64);
            }
        }
        assert!(
            !(*sub).can_loan_messages,
            "fallback must have engaged once unreturned loans passed the threshold"
        );
        assert_eq!(held_loans.len(), RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD + 1);

        // Cache evicts its first message and returns one loan, re-enabling loans.
        let first = held_loans.remove(0);
        assert_eq!(
            rmw_return_loaned_message_from_subscription(sub, first),
            RMW_RET_OK
        );
        assert!(
            (*sub).can_loan_messages,
            "returning a loan must re-enable can_loan_messages for a large cache"
        );

        // Subsequent loaned takes succeed and stay enabled.
        for i in 201..=205 {
            let msg = CPoint {
                x: i as f64,
                y: 1.0,
                z: 2.0,
            };
            assert_eq!(
                rmw_publish(
                    pub_,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let mut loaned: *mut c_void = std::ptr::null_mut();
            let mut taken = false;
            assert_eq!(
                rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
                RMW_RET_OK
            );
            assert!(taken && !loaned.is_null());
            assert_eq!((*(loaned as *const CPoint)).x, i as f64);
            assert_eq!(
                rmw_return_loaned_message_from_subscription(sub, loaned),
                RMW_RET_OK
            );
            assert!((*sub).can_loan_messages);
        }

        for ptr in held_loans {
            assert_eq!(
                rmw_return_loaned_message_from_subscription(sub, ptr),
                RMW_RET_OK
            );
        }
        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =========================================================================
// Partial registration rollback (multi-array message)
// =========================================================================

#[repr(C)]
struct CScanTwoSeq {
    angle_min: f32,
    ranges: CF32Seq,
    intensities: CF32Seq,
}

unsafe extern "C" fn scan_two_init(
    msg: *mut c_void,
    _init: ffi::rosidl_runtime_c__message_initialization,
) {
    let m = &mut *(msg as *mut CScanTwoSeq);
    m.angle_min = 0.0;
    m.ranges.data = std::ptr::null_mut();
    m.ranges.size = 0;
    m.ranges.capacity = 0;
    m.intensities.data = std::ptr::null_mut();
    m.intensities.size = 0;
    m.intensities.capacity = 0;
}

unsafe extern "C" fn scan_two_fini(msg: *mut c_void) {
    let m = &mut *(msg as *mut CScanTwoSeq);
    if !m.ranges.data.is_null() {
        free(m.ranges.data as *mut c_void);
        m.ranges.data = std::ptr::null_mut();
    }
    if !m.intensities.data.is_null() {
        free(m.intensities.data as *mut c_void);
        m.intensities.data = std::ptr::null_mut();
    }
    m.ranges.size = 0;
    m.ranges.capacity = 0;
    m.intensities.size = 0;
    m.intensities.capacity = 0;
}

fn scan_two_ts(unique: &str) -> *const ffi::rosidl_message_type_support_t {
    let mut ranges = c_member(
        "ranges",
        ROS_TYPE_FLOAT,
        std::mem::offset_of!(CScanTwoSeq, ranges) as u32,
    );
    ranges.is_array_ = true;
    let mut intensities = c_member(
        "intensities",
        ROS_TYPE_FLOAT,
        std::mem::offset_of!(CScanTwoSeq, intensities) as u32,
    );
    intensities.is_array_ = true;
    let members = Box::leak(
        vec![
            c_member("angle_min", ROS_TYPE_FLOAT, 0),
            ranges,
            intensities,
        ]
        .into_boxed_slice(),
    );
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("rmw_safety__msg"),
            message_name_: cstr(unique),
            member_count_: 3,
            size_of_: std::mem::size_of::<CScanTwoSeq>(),
            members_: members.as_ptr(),
            init_function: Some(scan_two_init),
            fini_function: Some(scan_two_fini),
            ..Default::default()
        },
    ));
    Box::leak(Box::new(ffi::rosidl_message_type_support_t {
        typesupport_identifier: cstr("rosidl_typesupport_introspection_c"),
        data: mm as *const _ as *const c_void,
        ..Default::default()
    }))
}

#[test]
#[serial]
#[traced_test]
fn partial_hook_registration_failure_withdraws_first_range_and_serves_copy() {
    unsafe {
        let _hook = install_tracking_hook();
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("partial_reg_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = scan_two_ts(&format!("PartialScan{suffix}"));
        let topic_str = format!("/rmw_safety/partial_reg/{suffix}");
        let topic = CString::new(topic_str.clone()).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());

        let r_vals = [1.0_f32, 2.0, 3.0];
        let i_vals = [10.0_f32, 20.0, 30.0];
        let r_buf = calloc(r_vals.len(), std::mem::size_of::<f32>()) as *mut f32;
        let i_buf = calloc(i_vals.len(), std::mem::size_of::<f32>()) as *mut f32;
        std::ptr::copy_nonoverlapping(r_vals.as_ptr(), r_buf, r_vals.len());
        std::ptr::copy_nonoverlapping(i_vals.as_ptr(), i_buf, i_vals.len());
        let msg = CScanTwoSeq {
            angle_min: -0.5,
            ranges: CF32Seq {
                data: r_buf,
                size: r_vals.len(),
                capacity: r_vals.len(),
                #[cfg(cerulion_has_is_rosidl_buffer)]
                is_rosidl_buffer: false,
                #[cfg(cerulion_has_is_rosidl_buffer)]
                owns_rosidl_buffer: false,
            },
            intensities: CF32Seq {
                data: i_buf,
                size: i_vals.len(),
                capacity: i_vals.len(),
                #[cfg(cerulion_has_is_rosidl_buffer)]
                is_rosidl_buffer: false,
                #[cfg(cerulion_has_is_rosidl_buffer)]
                owns_rosidl_buffer: false,
            },
        };
        assert_eq!(
            rmw_publish(
                pub_,
                &msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        free(r_buf as *mut c_void);
        free(i_buf as *mut c_void);

        // Allow the 1st range registration to succeed and fail the 2nd.
        {
            let mut g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            g.fail_after_n = Some(1);
        }

        let mut loaned: *mut c_void = std::ptr::null_mut();
        let mut taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());

        // The 1st registration must have been withdrawn and the frame served as
        // a private copy.
        {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(g.register_calls, 2, "must attempt both forged ranges");
            assert_eq!(
                g.unregister_calls, 1,
                "must withdraw the 1st range when the 2nd fails"
            );
            assert_eq!(g.segments.len(), 0, "zero active registrations must remain");
        }
        {
            let data = &*((*sub).data as *const SubscriptionData);
            assert_eq!(
                data.loan_hook_fallback_count(),
                1,
                "unconditional hook-registration fallback counter must increment"
            );
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(inner.pending_takes.len(), 0);
            assert_eq!(inner.copied_takes.len(), 1);
        }

        logs_assert(|lines: &[&str]| {
            let matching: Vec<&&str> = lines
                .iter()
                .filter(|line| {
                    line.contains("WARN")
                        && line.contains(&topic_str)
                        && line.contains("register_segment_failed")
                        && line.contains("total_failures=1")
                })
                .collect();
            if matching.len() != 1 {
                return Err(format!(
                    "expected 1 WARN naming {topic_str} and register_segment_failed, got {}:\n{}",
                    matching.len(),
                    lines.join("\n")
                ));
            }
            Ok(())
        });

        let got = &*(loaned as *const CScanTwoSeq);
        assert_eq!(
            std::slice::from_raw_parts(got.ranges.data, got.ranges.size),
            &r_vals
        );
        assert_eq!(
            std::slice::from_raw_parts(got.intensities.data, got.intensities.size),
            &i_vals
        );

        assert_eq!(
            rmw_return_loaned_message_from_subscription(sub, loaned),
            RMW_RET_OK
        );
        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
        {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(g.segments.len(), 0);
        }
    }
}

// =========================================================================
// Post-final-shutdown loaned take does not reinstall release callback
// =========================================================================

#[test]
#[ignore]
fn post_shutdown_loaned_take_child() {
    if std::env::var(SHUTDOWN_CHILD_ENV).as_deref() != Ok("1") {
        return;
    }
    unsafe {
        let _hook = install_tracking_hook();
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();

        let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
        let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
        assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
        let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
        assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
        Box::leak(options);
        let node = rmw_create_node(context, cstr(&format!("shut_child_{suffix}")), cstr("/"));
        assert!(!node.is_null());

        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = scan_ts(&format!("ShutScan{suffix}"));
        let topic = CString::new(format!("/rmw_safety/post_shutdown/{suffix}")).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());
        publish_scan(pub_, &[7.0, 8.0, 9.0]);

        // Shut down the sole live context, which clears the heap-hook release
        // callback.
        assert_eq!(rmw_shutdown(context), RMW_RET_OK);
        let cb_calls_after_shutdown = {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert!(
                g.cb.is_none(),
                "final rmw_shutdown must clear the release callback"
            );
            g.set_cb_calls
        };

        // A loaned take after final shutdown must NOT reinstall the callback
        // and must serve a private copy safely.
        let mut loaned: *mut c_void = std::ptr::null_mut();
        let mut taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());
        {
            let g = FAKE_HOOK.lock().unwrap_or_else(|e| e.into_inner());
            assert!(
                g.cb.is_none(),
                "loaned take after final rmw_shutdown must not reinstall the release callback"
            );
            assert_eq!(g.set_cb_calls, cb_calls_after_shutdown);
            assert_eq!(g.segments.len(), 0);
        }
        {
            let data = &*((*sub).data as *const SubscriptionData);
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(inner.pending_takes.len(), 0);
            assert_eq!(inner.copied_takes.len(), 1);
        }
        let scan = &*(loaned as *const CScan);
        assert_eq!(
            std::slice::from_raw_parts(scan.ranges.data, scan.ranges.size),
            &[7.0, 8.0, 9.0]
        );
        assert_eq!(
            rmw_return_loaned_message_from_subscription(sub, loaned),
            RMW_RET_OK
        );
        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
        eprintln!("POST-SHUTDOWN-LOAN-OK");
    }
}

#[test]
#[serial]
#[traced_test]
fn loaned_take_after_final_shutdown_does_not_reinstall_callback_and_serves_copy() {
    let exe = std::env::current_exe().expect("current_exe");
    let out = std::process::Command::new(exe)
        .args([
            "--exact",
            "post_shutdown_loaned_take_child",
            "--ignored",
            "--nocapture",
            "--test-threads=1",
        ])
        .env(SHUTDOWN_CHILD_ENV, "1")
        .output()
        .expect("spawn child");
    let stderr = String::from_utf8_lossy(&out.stderr);
    assert!(
        out.status.success() && stderr.contains("POST-SHUTDOWN-LOAN-OK"),
        "post-shutdown child failed ({:?}):\n{stderr}",
        out.status
    );
}

// =========================================================================
// Reused message on adopt-armed subscription after unreturned-loan fallback
// =========================================================================

#[test]
#[serial]
#[traced_test]
fn reused_message_on_adopt_subscription_releases_prior_buffer_before_fallback_copy() {
    unsafe {
        let _hook = install_tracking_hook();
        let _env = LoanEnvGuard::set("0");
        let prev_adopt = std::env::var_os("CERULION_RMW_ADOPT_TAKE");
        let prev_budget = std::env::var_os("CERULION_RMW_ADOPT_TAKE_BUDGET");
        std::env::set_var("CERULION_RMW_ADOPT_TAKE", "1");
        std::env::set_var("CERULION_RMW_ADOPT_TAKE_BUDGET", "4");

        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("adopt_reuse_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = scan_ts(&format!("AdoptReuseScan{suffix}"));
        let topic = CString::new(format!("/rmw_safety/adopt_reuse/{suffix}")).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);

        match prev_adopt {
            Some(v) => std::env::set_var("CERULION_RMW_ADOPT_TAKE", v),
            None => std::env::remove_var("CERULION_RMW_ADOPT_TAKE"),
        }
        match prev_budget {
            Some(v) => std::env::set_var("CERULION_RMW_ADOPT_TAKE_BUDGET", v),
            None => std::env::remove_var("CERULION_RMW_ADOPT_TAKE_BUDGET"),
        }

        assert!(!sub.is_null() && !pub_.is_null());
        {
            let data = &*((*sub).data as *const SubscriptionData);
            assert!(data.adopt.is_some(), "adopt-take must be armed");
        }

        // Trigger the unreturned-loan fallback (threshold + 1 unreturned loans).
        let trigger = RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD + 1;
        for i in 0..trigger {
            publish_scan(pub_, &[i as f32, 1.0]);
            let mut loaned: *mut c_void = std::ptr::null_mut();
            let mut taken = false;
            assert_eq!(
                rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
                RMW_RET_OK
            );
            assert!(taken && !loaned.is_null());
        }
        assert!(!(*sub).can_loan_messages);

        // Reuse a caller-owned message that already holds a larger-capacity
        // buffer (capacity = 8). If the fallback copying path skipped
        // `release_forgeable_members`, `unflatten` of a smaller 2-element
        // array would write into the existing buffer (leaving capacity == 8,
        // which for a previously adopted SHM buffer faults on read-only SHM).
        let mut msg: Box<CScan> = Box::new(std::mem::zeroed());
        scan_init(&mut *msg as *mut _ as *mut c_void, 0);
        let old_buf = calloc(8, std::mem::size_of::<f32>()) as *mut f32;
        msg.ranges.data = old_buf;
        msg.ranges.size = 4;
        msg.ranges.capacity = 8;

        publish_scan(pub_, &[42.0_f32, 84.0]);
        let mut taken = false;
        assert_eq!(
            rmw_take(
                sub,
                &mut *msg as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(taken);
        assert_eq!(msg.ranges.size, 2);
        assert_eq!(
            msg.ranges.capacity, 2,
            "release_forgeable_members must free and reset prior buffer before copying decode"
        );
        assert_eq!(
            std::slice::from_raw_parts(msg.ranges.data, msg.ranges.size),
            &[42.0_f32, 84.0]
        );

        scan_fini(&mut *msg as *mut _ as *mut c_void);
        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =========================================================================
// In-flight loaned take after unreturned-loan disable serves copy (no UNSUPPORTED)
// =========================================================================

#[test]
#[serial]
#[traced_test]
fn direct_loaned_take_after_unreturned_disable_serves_copy_without_unsupported() {
    unsafe {
        let _env = LoanEnvGuard::set("0");
        let suffix = unique_suffix();
        let (node, _opts) = setup_node(&format!("inflight_disable_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let ts = point_ts(&format!("InFlightPt{suffix}"));
        let topic = CString::new(format!("/rmw_safety/inflight_disable/{suffix}")).unwrap();

        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let pub_ = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!sub.is_null() && !pub_.is_null());
        assert!((*sub).can_loan_messages);

        // Drive past the unreturned-loan threshold so `can_loan_messages` clears.
        let trigger = RMW_UNRETURNED_LOAN_DISABLE_THRESHOLD + 1;
        for i in 1..=trigger {
            let msg = CPoint {
                x: i as f64,
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                rmw_publish(
                    pub_,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let mut loaned: *mut c_void = std::ptr::null_mut();
            let mut taken = false;
            assert_eq!(
                rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
                RMW_RET_OK
            );
            assert!(taken && !loaned.is_null());
        }
        assert!(!(*sub).can_loan_messages);

        // Empty queue still returns RMW_RET_OK with taken = false (not UNSUPPORTED).
        let mut empty_out: *mut c_void = std::ptr::null_mut();
        let mut empty_taken = true;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut empty_out, &mut empty_taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(!empty_taken && empty_out.is_null());

        // Publish a fresh message and call `rmw_take_loaned_message` directly
        // (modeling a second MultiThreadedExecutor thread that read
        // `can_loan_messages == true` before the first thread cleared it).
        let expected = CPoint {
            x: 777.5,
            y: -12.25,
            z: 3.5,
        };
        assert_eq!(
            rmw_publish(
                pub_,
                &expected as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        let copies_before = {
            let data = &*((*sub).data as *const SubscriptionData);
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            inner.copied_takes.len()
        };
        let mut loaned: *mut c_void = std::ptr::null_mut();
        let mut taken = false;
        assert_eq!(
            rmw_take_loaned_message(sub, &mut loaned, &mut taken, std::ptr::null_mut()),
            RMW_RET_OK
        );
        assert!(taken && !loaned.is_null());
        let got = &*(loaned as *const CPoint);
        assert_eq!(got.x, expected.x);
        assert_eq!(got.y, expected.y);
        assert_eq!(got.z, expected.z);

        // Served via `copied_takes`, and returning it succeeds, frees the copy,
        // and re-enables loans (large-cache recovery).
        {
            let data = &*((*sub).data as *const SubscriptionData);
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(inner.copied_takes.len(), copies_before + 1);
        }
        assert_eq!(
            rmw_return_loaned_message_from_subscription(sub, loaned),
            RMW_RET_OK
        );
        {
            let data = &*((*sub).data as *const SubscriptionData);
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            assert_eq!(inner.copied_takes.len(), copies_before);
        }
        assert!(
            (*sub).can_loan_messages,
            "returning the copy must still trigger large-cache recovery"
        );

        assert_eq!(rmw_destroy_publisher(node, pub_), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}
