// SPDX-License-Identifier: AGPL-3.0-only
// The crate root is `#![cfg(unix)]`, so on a non-unix target this test
// file must compile to NOTHING or its `use rmw_cerulion::…` items vanish.
#![cfg(unix)]
//! Allocation regression pins for `rmw_count_publishers` on the live path.
//!
//! Uses a thread-scoped `#[global_allocator]` counting allocator (same pattern
//! as `rmw_borrow_zero_alloc_test.rs`) to prove:
//!
//! 1. Adding local publishers to a topic adds ZERO heap allocations to
//!    `rmw_count_publishers` (no `Vec<EndpointRecord>` or `String` clones).
//! 2. With both local and remote publishers present across processes,
//!    `rmw_count_publishers` constructs ZERO `EndpointRecord`s and ZERO owned
//!    strings compared to `rmw_get_publishers_info_by_topic`.
//!
//! ```bash
//! cargo test -p rmw_cerulion --test rmw_count_publishers_alloc_test -- --test-threads=1
//! ```

use serial_test::serial;
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ffi::CString;
use std::io::{BufRead, BufReader, Write};
use std::os::raw::{c_char, c_void};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use cerulion_core::testing::{
    child_iceoryx_config, IsolatedRoot, CHILD_IOX2_PREFIX_ENV, CHILD_IOX2_ROOT_ENV,
};
use cerulion_core::transport::{TransportConfig, TransportManager};
use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::*;

const ENV_CHILD: &str = "CER_RMW_COUNT_ALLOC_CHILD";
const CHILD_TEST: &str = "subprocess_remote_publisher";
const CHILD_READY: &str = "COUNT_ALLOC_CHILD_READY";
const ROS_TYPE_DOUBLE: u8 = 2;

// ---------------------------------------------------------------------------
// Counting allocator (thread-scoped; counts alloc + alloc_zeroed + realloc)
// ---------------------------------------------------------------------------

thread_local! {
    static MEASURED_THREAD: Cell<bool> = const { Cell::new(false) };
}

struct CountingAllocator {
    inner: System,
    count: AtomicU64,
    enabled: AtomicBool,
}

impl CountingAllocator {
    const fn new() -> Self {
        Self {
            inner: System,
            count: AtomicU64::new(0),
            enabled: AtomicBool::new(false),
        }
    }
    fn enable(&self) {
        MEASURED_THREAD.set(true);
        self.count.store(0, Ordering::SeqCst);
        self.enabled.store(true, Ordering::SeqCst);
    }
    fn disable(&self) -> u64 {
        self.enabled.store(false, Ordering::SeqCst);
        MEASURED_THREAD.set(false);
        self.count.load(Ordering::SeqCst)
    }
    fn tally(&self) {
        if self.enabled.load(Ordering::Relaxed) {
            let measured = MEASURED_THREAD.try_with(Cell::get).unwrap_or(false);
            if measured {
                self.count.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        self.tally();
        unsafe { self.inner.alloc(layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        self.tally();
        unsafe { self.inner.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        self.tally();
        unsafe { self.inner.realloc(ptr, layout, new_size) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { self.inner.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator::new();

extern "C" {
    fn malloc(size: usize) -> *mut c_void;
    fn free(ptr: *mut c_void);
}

unsafe extern "C" fn malloc_allocate(size: usize, _state: *mut c_void) -> *mut c_void {
    malloc(size)
}

unsafe extern "C" fn malloc_deallocate(ptr: *mut c_void, _state: *mut c_void) {
    free(ptr)
}

fn malloc_allocator() -> ffi::rcutils_allocator_t {
    let mut a: ffi::rcutils_allocator_t = unsafe { std::mem::zeroed() };
    a.allocate = Some(malloc_allocate);
    a.deallocate = Some(malloc_deallocate);
    a
}

fn cstr(s: &str) -> *const c_char {
    CString::new(s).expect("cstr").into_raw()
}

fn point_ts(name: &str) -> *const ffi::rosidl_message_type_support_t {
    let members: Vec<_> = ["x", "y", "z"]
        .iter()
        .zip([0u32, 8, 16])
        .map(
            |(field, offset)| ffi::rosidl_typesupport_introspection_c__MessageMember {
                name_: cstr(field),
                type_id_: ROS_TYPE_DOUBLE,
                offset_: offset,
                ..Default::default()
            },
        )
        .collect();
    let members = Box::leak(members.into_boxed_slice());
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("rmw_ca__msg"),
            message_name_: cstr(name),
            member_count_: members.len() as u32,
            size_of_: 3 * std::mem::size_of::<f64>(),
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

fn default_qos() -> ffi::rmw_qos_profile_t {
    ffi::rmw_qos_profile_t {
        history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth: 8,
        reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        durability: ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE,
        deadline: ffi::rmw_time_t { sec: 0, nsec: 0 },
        lifespan: ffi::rmw_time_t { sec: 0, nsec: 0 },
        liveliness: ffi::RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
        liveliness_lease_duration: ffi::rmw_time_t { sec: 0, nsec: 0 },
        avoid_ros_namespace_conventions: false,
    }
}

unsafe fn init_node(name: &str) -> (*mut ffi::rmw_context_t, *mut ffi::rmw_node_t) {
    let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
    let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
    assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
    let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
    assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
    let node = rmw_create_node(context, cstr(name), cstr("/"));
    assert!(!node.is_null(), "node creation failed");
    (context, node)
}

unsafe fn free_info(info: &mut ffi::rmw_topic_endpoint_info_array_t) {
    for i in 0..info.size {
        let record = &*info.info_array.add(i);
        for s in [record.node_name, record.node_namespace, record.topic_type] {
            free(s.cast_mut().cast());
        }
    }
    free(info.info_array.cast());
}

#[allow(clippy::disallowed_methods)]
#[test]
#[ignore]
fn subprocess_remote_publisher() {
    if std::env::var(ENV_CHILD).as_deref() != Ok("1") {
        return;
    }
    let topic = std::env::var("CER_RMW_COUNT_ALLOC_TOPIC").expect("topic env");
    let config = child_iceoryx_config().expect("isolated root");
    let _manager = TransportManager::init_with_config(
        TransportConfig {
            node_name: format!("rmw_ca_child_{}", std::process::id()),
            ..Default::default()
        },
        config,
    )
    .expect("child transport");
    unsafe {
        let (_ctx, node) = init_node("count_alloc_remote");
        let ts = point_ts("Point");
        let qos = default_qos();
        let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let topic_c = CString::new(topic).expect("topic");
        let _p1 = rmw_create_publisher(node, ts, topic_c.as_ptr(), &qos, &opts);
        let _p2 = rmw_create_publisher(node, ts, topic_c.as_ptr(), &qos, &opts);
        assert!(!_p1.is_null() && !_p2.is_null());
        let mut out = std::io::stdout().lock();
        writeln!(out).expect("newline");
        writeln!(out, "{CHILD_READY}").expect("ready");
        out.flush().expect("flush");
        let mut buf = String::new();
        let _ = std::io::stdin().read_line(&mut buf);
    }
    std::process::exit(0);
}

struct RemoteChild {
    process: std::process::Child,
    stdin: Option<std::process::ChildStdin>,
}

impl RemoteChild {
    fn spawn(root: &IsolatedRoot, topic: &str) -> Self {
        let exe = std::env::current_exe().expect("current_exe");
        let mut process = std::process::Command::new(exe)
            .args([
                "--exact",
                CHILD_TEST,
                "--ignored",
                "--nocapture",
                "--test-threads=1",
            ])
            .env(ENV_CHILD, "1")
            .env("CER_RMW_COUNT_ALLOC_TOPIC", topic)
            .env(CHILD_IOX2_ROOT_ENV, &root.root)
            .env(CHILD_IOX2_PREFIX_ENV, &root.prefix)
            .stdin(std::process::Stdio::piped())
            .stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::inherit())
            .spawn()
            .expect("spawn remote child");
        let stdin = process.stdin.take();
        let stdout = process.stdout.take().expect("child stdout");
        // Install the cleanup guard before waiting, so the child is killed if
        // the readiness wait times out or panics.
        let child = Self { process, stdin };
        let deadline = Instant::now() + Duration::from_secs(30);
        let (tx, lines) = std::sync::mpsc::channel();
        // Read on a separate thread so a child that stalls without printing
        // cannot block the deadline check.
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
        loop {
            match lines.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
                Ok(line) if line.trim() == CHILD_READY => break,
                Ok(_) => {}
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                    panic!("remote child timed out before ready")
                }
                Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => {
                    panic!("remote child exited before ready")
                }
            }
        }
        child
    }
}

impl Drop for RemoteChild {
    fn drop(&mut self) {
        self.stdin.take();
        let _ = self.process.kill();
        let _ = self.process.wait();
    }
}

#[test]
#[serial]
fn rmw_count_publishers_does_not_allocate_endpoint_records_for_local_or_remote_publishers() {
    // Anti-vacuity: prove the counting allocator catches heap allocations on
    // this thread.
    ALLOCATOR.enable();
    let probe = Box::new(42u64);
    let probe_allocs = ALLOCATOR.disable();
    drop(probe);
    assert!(
        probe_allocs >= 1,
        "counting allocator must observe Box::new"
    );

    let root = IsolatedRoot::mint("rmwca");
    let _manager = TransportManager::init_with_config(
        TransportConfig {
            node_name: format!("rmw_ca_parent_{}", std::process::id()),
            ..Default::default()
        },
        root.config(),
    )
    .expect("parent transport");

    unsafe {
        let (_ctx, node) = init_node("count_alloc_parent");
        let ts = point_ts("Point");
        let qos = default_qos();
        let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();

        // --- 1. Local publishers: scaling from 1 to 4 local publishers must
        // add ZERO allocations (no cloning of Vec<EndpointRecord> or Strings).
        let local_topic = CString::new("/rmw_ca/local").expect("topic");
        let p0 = rmw_create_publisher(node, ts, local_topic.as_ptr(), &qos, &opts);
        assert!(!p0.is_null());

        let mut count = 0usize;
        // Warm up once.
        assert_eq!(
            rmw_count_publishers(node, local_topic.as_ptr(), &mut count),
            RMW_RET_OK
        );
        assert_eq!(count, 1);

        ALLOCATOR.enable();
        let ret = rmw_count_publishers(node, local_topic.as_ptr(), &mut count);
        let allocs_1_local = ALLOCATOR.disable();
        assert_eq!(ret, RMW_RET_OK);
        assert_eq!(count, 1);

        let extra: Vec<_> = (0..3)
            .map(|_| {
                let p = rmw_create_publisher(node, ts, local_topic.as_ptr(), &qos, &opts);
                assert!(!p.is_null());
                p
            })
            .collect();

        ALLOCATOR.enable();
        let ret = rmw_count_publishers(node, local_topic.as_ptr(), &mut count);
        let allocs_4_local = ALLOCATOR.disable();
        assert_eq!(ret, RMW_RET_OK);
        assert_eq!(count, 4);
        assert_eq!(
            allocs_4_local, allocs_1_local,
            "adding 3 local publishers must add 0 allocations to rmw_count_publishers \
             (1 local: {allocs_1_local}, 4 local: {allocs_4_local})"
        );

        // --- 2. Mixed local + remote publishers: count must allocate zero
        // EndpointRecords / owned Strings compared to get_publishers_info.
        let shared_topic = "/rmw_ca/shared";
        let shared_c = CString::new(shared_topic).expect("topic");
        let local_shared = rmw_create_publisher(node, ts, shared_c.as_ptr(), &qos, &opts);
        assert!(!local_shared.is_null());
        let remote_child = RemoteChild::spawn(&root, shared_topic);

        // Warm up both paths.
        assert_eq!(
            rmw_count_publishers(node, shared_c.as_ptr(), &mut count),
            RMW_RET_OK
        );
        assert_eq!(count, 3, "1 local + 2 remote publishers");

        ALLOCATOR.enable();
        let ret_count = rmw_count_publishers(node, shared_c.as_ptr(), &mut count);
        let count_allocs = ALLOCATOR.disable();
        assert_eq!(ret_count, RMW_RET_OK);
        assert_eq!(count, 3);

        // Use C malloc/free for the rcutils out-param so Rust's global
        // allocator measures only Rust-side record construction.
        let mut allocator = malloc_allocator();
        let mut info: ffi::rmw_topic_endpoint_info_array_t = std::mem::zeroed();
        ALLOCATOR.enable();
        let ret_info = rmw_get_publishers_info_by_topic(
            node,
            &mut allocator,
            shared_c.as_ptr(),
            false,
            &mut info,
        );
        let info_allocs = ALLOCATOR.disable();
        assert_eq!(ret_info, RMW_RET_OK);
        assert_eq!(info.size, 3);
        free_info(&mut info);

        // Info allocates at least the Vec<EndpointRecord> + 3 Strings per
        // publisher (1 local + 2 remote = 9 Strings + Vec growth >= 10).
        // Count must avoid all of those record/string allocations.
        assert!(
            info_allocs >= count_allocs + 10,
            "rmw_count_publishers must not allocate EndpointRecords or owned Strings \
             (count_allocs={count_allocs}, info_allocs={info_allocs})"
        );

        // --- 3. Pure count-path primitives: borrowed topic validation and
        // marker matching over real iceoryx2 ServiceDetails perform ZERO heap
        // allocations.
        ALLOCATOR.enable();
        let validated = rmw_cerulion::runtime::validate_ros_topic(shared_topic).expect("valid");
        let validate_allocs = ALLOCATOR.disable();
        assert_eq!(validated, shared_topic);
        assert_eq!(
            validate_allocs, 0,
            "borrowed topic validation must allocate 0 bytes"
        );

        {
            use iceoryx2::service::{messaging_pattern::MessagingPattern, Service};
            let rt = rmw_cerulion::runtime::runtime().expect("runtime");
            let data_name: iceoryx2::prelude::ServiceName = format!("{shared_topic}/data")
                .as_str()
                .try_into()
                .expect("data name");
            let iox_cfg = rt.transport.iox_config();
            let data_details = iceoryx2::service::ipc_threadsafe::Service::details(
                &data_name,
                &iox_cfg,
                MessagingPattern::PublishSubscribe,
            )
            .expect("data details")
            .expect("data exists");
            let data_nodes = data_details.dynamic_details.expect("dynamic").nodes;
            let mut data_publishers = Vec::new();
            let exists =
                iceoryx2::service::ipc_threadsafe::Service::list_publish_subscribe_publishers(
                    &data_name,
                    &iox_cfg,
                    |pub_details| {
                        data_publishers.push((
                            pub_details.publisher_id.value(),
                            pub_details.node_id.value(),
                        ));
                        iceoryx2::prelude::CallbackProgression::Continue
                    },
                )
                .expect("data publishers");
            assert!(exists, "data service must exist");
            let mut remote_marker = None;
            iceoryx2::service::ipc_threadsafe::Service::list(&iox_cfg, |d| {
                if cerulion_core::transport::rmw_graph_registry::matches_publisher_marker_for_test(
                    &d,
                    shared_topic,
                    0,
                    &data_nodes,
                    &data_publishers,
                ) {
                    remote_marker = Some(d);
                    return iceoryx2::prelude::CallbackProgression::Stop;
                }
                iceoryx2::prelude::CallbackProgression::Continue
            })
            .expect("list markers");
            let marker = remote_marker.expect("at least one publisher marker");

            ALLOCATOR.enable();
            let matched =
                cerulion_core::transport::rmw_graph_registry::matches_publisher_marker_for_test(
                    &marker,
                    shared_topic,
                    0,
                    &data_nodes,
                    &data_publishers,
                );
            let marker_allocs = ALLOCATOR.disable();
            assert!(matched, "real publisher marker must match");
            assert_eq!(
                marker_allocs, 0,
                "marker inclusion check (including QoS JSON validation) must allocate 0 bytes"
            );
        }

        // --- 4. Lookup errors surface as RMW_RET_ERROR (never RMW_RET_OK with
        // partial results) and leave *count unchanged.
        let overlong = CString::new(format!("/{}", "x".repeat(300))).expect("overlong");
        let mut sentinel_count = 0xDEAD_BEEFusize;
        assert_eq!(
            rmw_count_publishers(node, overlong.as_ptr(), &mut sentinel_count),
            ffi::RMW_RET_ERROR
        );
        assert_eq!(
            sentinel_count, 0xDEAD_BEEFusize,
            "failed count must not overwrite out-param"
        );
        let mut err_info: ffi::rmw_topic_endpoint_info_array_t = std::mem::zeroed();
        assert_eq!(
            rmw_get_publishers_info_by_topic(
                node,
                &mut allocator,
                overlong.as_ptr(),
                false,
                &mut err_info,
            ),
            ffi::RMW_RET_ERROR
        );

        drop(remote_child);
        assert_eq!(rmw_destroy_publisher(node, local_shared), RMW_RET_OK);
        for p in extra {
            assert_eq!(rmw_destroy_publisher(node, p), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_publisher(node, p0), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}
