// SPDX-License-Identifier: AGPL-3.0-only
// The crate root is `#![cfg(unix)]`, so on a non-unix target this test
// file must compile to NOTHING or its `use rmw_cerulion::…` items vanish.
#![cfg(unix)]
//! `rmw_get_topic_names_and_types` lists the topics of other processes on the
//! same host, with their exact types, through the rmw graph registry.
//! Publisher info and counts also work without listing topics first.
//!
//! Every arm runs its rmw processes as children of this test binary (the
//! `#[ignore]`d `subprocess_child_rmw_process`, inert without its environment),
//! all on one isolated iceoryx2 root that the arm owns and removes at its end.
//! The test process itself opens no transport. Each child obeys one command per
//! stdin line (create or destroy an endpoint, list, gather, exit) and answers
//! each with one `XPROC_REPLY` line, so the arms run in lockstep with no sleep.
//! Every listing is compared with a hand-written string. The arms that count
//! log lines read the child's stderr after it has exited.
//!
//! The children share the machine's iceoryx2 and spawn processes, so run serial:
//!
//! ```bash
//! cargo test -p rmw_cerulion --test rmw_graph_xproc_test -- --test-threads=1
//! ```

use serial_test::serial;
use std::collections::HashMap;
use std::ffi::{CStr, CString};
use std::io::{BufRead, BufReader, Write};
use std::os::raw::{c_char, c_void};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use cerulion_core::resim_slots::resim_namespace_slot;
use cerulion_core::testing::{
    child_iceoryx_config, IsolatedRoot, CHILD_IOX2_PREFIX_ENV, CHILD_IOX2_ROOT_ENV,
};
use cerulion_core::transport::dead_node_sweep::sweep_node_config;
use cerulion_core::transport::rmw_graph_registry::{
    GatherCompleteness, RmwGraphGatherWindow, RMW_GRAPH_MAX_NODES, RMW_GRAPH_MAX_READERS,
    RMW_GRAPH_MAX_WRITERS, RMW_GRAPH_QUEUE_DEPTH, RMW_GRAPH_REGISTRY_SERVICE_NAME,
};
use cerulion_core::transport::{TransportConfig, TransportManager};
use cerulion_core::wire::MaxSliceLen;
use iceoryx2::node::NodeBuilder;
use iceoryx2::prelude::ServiceName;
use iceoryx2::service::ipc_threadsafe::Service as CerService;
use rmw_cerulion::ffi::{self, RMW_RET_ERROR, RMW_RET_OK, RMW_RET_TIMEOUT};
use rmw_cerulion::*;

/// Set to "1" only on a spawned child, so a bare `-- --ignored` run does nothing.
const ENV_CHILD: &str = "CER_RMW_GRAPH_XPROC_CHILD";
/// Set to "1" on a child that installs [`PanicOnGraphReport`] before rmw init.
const ENV_PANICKING_LOG: &str = "CER_RMW_GRAPH_XPROC_PANICKING_LOG";
/// Set to "1" on a child that panics when `cerulion_core::transport::rmw_graph_registry`
/// emits a degraded warning (fires after snapshot publish during `notify_change`).
const ENV_PANIC_ON_CORE_GRAPH_WARN: &str = "CER_RMW_GRAPH_XPROC_PANIC_CORE_WARN";
/// Set to "1" on a child that creates an incompatible `/__cerulion/rmw_graph/change`
/// service BEFORE `rmw_init` / `rmw_create_node` opens the normal one.
const ENV_HOLD_BAD_CHANGE_BEFORE_NODE: &str = "CER_RMW_GRAPH_XPROC_BAD_CHANGE_BEFORE_NODE";
const ENV_PREINIT_SHARED_TRANSPORT: &str = "CER_RMW_GRAPH_XPROC_PREINIT_SHARED";
const ENV_EXPECT_INIT_ERR: &str = "CER_RMW_GRAPH_XPROC_EXPECT_INIT_ERR";
const CHILD_TEST: &str = "subprocess_child_rmw_process";
/// The longest a child may take to answer one command before the parent kills
/// it and fails. It turns a wedged child into a failed test, not a hung one.
const REPLY_DEADLINE: Duration = Duration::from_secs(60);
const REPLY: &str = "XPROC_REPLY ";
/// The window of the child's `gather` command: long enough that a writer the
/// gather still waits for shows as `Incomplete` rather than a lucky `Settled`.
const GATHER_WINDOW: Duration = Duration::from_secs(5);

const ROS_TYPE_DOUBLE: u8 = 2;
const RMW_RET_INVALID_ARGUMENT: i32 = 11;
const RMW_RET_BAD_ALLOC: i32 = 10;

// =====================================================================
// Type support: `rmw_gx__msg/<Name>` is the ROS graph type `rmw_gx/msg/<Name>`.
// =====================================================================

#[repr(C)]
#[derive(Clone, Copy, Default)]
struct PointMsg {
    x: f64,
    y: f64,
    z: f64,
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
            message_namespace_: cstr("rmw_gx__msg"),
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

// =====================================================================
// Allocators: a plain malloc one, and a countdown one that fails after a
// budget and keeps a ledger of every pointer it handed out and freed.
// =====================================================================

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

/// The callbacks never panic (an unwind out of an `extern "C"` fn aborts);
/// the child reads the ledger after the call.
#[derive(Default)]
struct FaultAlloc {
    remaining: AtomicUsize,
    allocated: Mutex<Vec<usize>>,
    freed: Mutex<Vec<usize>>,
}

impl FaultAlloc {
    fn with_budget(n: usize) -> Self {
        Self {
            remaining: AtomicUsize::new(n),
            ..Default::default()
        }
    }

    /// Every pointer handed out was freed exactly once, and nothing else was.
    fn balanced(&self) -> bool {
        let mut allocated = self.allocated.lock().expect("ledger").clone();
        let mut freed = self.freed.lock().expect("ledger").clone();
        allocated.sort_unstable();
        freed.sort_unstable();
        allocated == freed
    }
}

unsafe extern "C" fn fault_allocate(size: usize, state: *mut c_void) -> *mut c_void {
    let st = &*(state as *const FaultAlloc);
    if st
        .remaining
        .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| n.checked_sub(1))
        .is_err()
    {
        return std::ptr::null_mut();
    }
    let p = malloc(size);
    if !p.is_null() {
        st.allocated
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .push(p as usize);
    }
    p
}

unsafe extern "C" fn fault_deallocate(ptr: *mut c_void, state: *mut c_void) {
    let st = &*(state as *const FaultAlloc);
    let mut freed = st.freed.lock().unwrap_or_else(|e| e.into_inner());
    // Record first and free at most once, so a double free shows in the
    // ledger instead of corrupting the heap.
    let again = freed.contains(&(ptr as usize));
    freed.push(ptr as usize);
    if !again {
        free(ptr);
    }
}

fn fault_allocator(state: &FaultAlloc) -> ffi::rcutils_allocator_t {
    let mut a: ffi::rcutils_allocator_t = unsafe { std::mem::zeroed() };
    a.allocate = Some(fault_allocate);
    a.deallocate = Some(fault_deallocate);
    a.state = state as *const FaultAlloc as *mut c_void;
    a
}

/// Read a filled `rmw_names_and_types_t` as `(name, types)` rows in the order
/// the C ABI returned them, then free every allocation through `allocator`.
unsafe fn take_names_and_types(
    nat: &mut ffi::rmw_names_and_types_t,
    allocator: &ffi::rcutils_allocator_t,
) -> Vec<(String, Vec<String>)> {
    let dealloc = allocator.deallocate.expect("deallocate");
    let mut rows = Vec::with_capacity(nat.names.size);
    for i in 0..nat.names.size {
        let name = *nat.names.data.add(i);
        let types = &mut *nat.types.add(i);
        let mut type_names = Vec::with_capacity(types.size);
        for k in 0..types.size {
            let t = *types.data.add(k);
            type_names.push(CStr::from_ptr(t).to_str().expect("utf-8").to_string());
            dealloc(t as *mut c_void, allocator.state);
        }
        if !types.data.is_null() {
            dealloc(types.data as *mut c_void, allocator.state);
        }
        rows.push((
            CStr::from_ptr(name).to_str().expect("utf-8").to_string(),
            type_names,
        ));
        dealloc(name as *mut c_void, allocator.state);
    }
    if !nat.types.is_null() {
        dealloc(nat.types as *mut c_void, allocator.state);
    }
    if !nat.names.data.is_null() {
        dealloc(nat.names.data as *mut c_void, allocator.state);
    }
    rows
}

/// `topic=type,type;topic=type` over the rows whose name starts with `prefix`.
fn render(rows: &[(String, Vec<String>)], prefix: &str) -> String {
    rows.iter()
        .filter(|(name, _)| name.starts_with(prefix))
        .map(|(name, types)| format!("{name}={}", types.join(",")))
        .collect::<Vec<_>>()
        .join(";")
}

/// The first words of every report the rmw graph registry wiring logs.
const GRAPH_REPORTS: [&str; 2] = ["rmw graph registry", "topic listing"];
const HOST_PANIC: &str = "the host's tracing subscriber panicked on a report";

/// A host tracing subscriber that panics on each report of the rmw graph
/// registry wiring, and on nothing else. rmw installs its own subscriber with
/// `try_init`, so one the host installed first wins.
struct PanicOnGraphReport;

impl tracing::Subscriber for PanicOnGraphReport {
    fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
        true
    }
    fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
        tracing::span::Id::from_u64(1)
    }
    fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
    fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
    fn event(&self, event: &tracing::Event<'_>) {
        struct Message(String);
        impl tracing::field::Visit for Message {
            fn record_debug(&mut self, field: &tracing::field::Field, value: &dyn std::fmt::Debug) {
                if field.name() == "message" {
                    self.0 = format!("{value:?}");
                }
            }
        }
        if !event.metadata().target().starts_with("rmw_cerulion::api::") {
            return;
        }
        let mut message = Message(String::new());
        event.record(&mut message);
        if GRAPH_REPORTS.iter().any(|r| message.0.starts_with(r)) {
            panic!("{HOST_PANIC}");
        }
    }
    fn enter(&self, _: &tracing::span::Id) {}
    fn exit(&self, _: &tracing::span::Id) {}
}

static CORE_GRAPH_WARN_PANICS: AtomicUsize = AtomicUsize::new(0);

struct PanicOnCoreGraphWarn;

impl tracing::Subscriber for PanicOnCoreGraphWarn {
    fn enabled(&self, _: &tracing::Metadata<'_>) -> bool {
        true
    }
    fn new_span(&self, _: &tracing::span::Attributes<'_>) -> tracing::span::Id {
        tracing::span::Id::from_u64(1)
    }
    fn record(&self, _: &tracing::span::Id, _: &tracing::span::Record<'_>) {}
    fn record_follows_from(&self, _: &tracing::span::Id, _: &tracing::span::Id) {}
    fn event(&self, event: &tracing::Event<'_>) {
        if event.metadata().target() == "cerulion_core::transport::rmw_graph_registry"
            && *event.metadata().level() == tracing::Level::WARN
        {
            CORE_GRAPH_WARN_PANICS.fetch_add(1, Ordering::SeqCst);
            panic!("injected host subscriber panic on rmw_graph_registry warn");
        }
    }
    fn enter(&self, _: &tracing::span::Id) {}
    fn exit(&self, _: &tracing::span::Id) {}
}

// =====================================================================
// THE CHILD: one rmw process on the arm's isolated root.
// =====================================================================

struct ChildState {
    context: *mut ffi::rmw_context_t,
    node: *mut ffi::rmw_node_t,
    type_supports: HashMap<String, usize>,
    publishers: HashMap<String, *mut ffi::rmw_publisher_t>,
    subscriptions: HashMap<String, *mut ffi::rmw_subscription_t>,
    natives: Vec<cerulion_core::transport::publisher::CerulionPublisher>,
    /// Every reader slot of the registry service, held by `hog`.
    held_slots: Vec<iceoryx2::port::subscriber::Subscriber<CerService, [u8], ()>>,
    /// Incompatible change service kept alive for the child's lifetime when
    /// `ENV_HOLD_BAD_CHANGE_BEFORE_NODE=1`.
    _bad_change_service: Option<iceoryx2::service::port_factory::event::PortFactory<CerService>>,
    raw_node: Option<iceoryx2::node::Node<CerService>>,
    /// In-flight background `rmw_wait` on this node's `graph_guard_condition`.
    pending_wait: Option<std::thread::JoinHandle<String>>,
}

unsafe fn wait_graph_guard_once(
    context: *mut ffi::rmw_context_t,
    node: *mut ffi::rmw_node_t,
    timeout_ms: u64,
) -> String {
    let graph_guard = rmw_node_get_graph_guard_condition(node);
    assert!(!graph_guard.is_null(), "graph_guard_condition");
    let wait_set = rmw_create_wait_set(context, 1);
    assert!(!wait_set.is_null(), "rmw_create_wait_set");
    let mut guard_ptrs = [(*graph_guard).data];
    let mut guards = ffi::rmw_guard_conditions_t {
        guard_condition_count: 1,
        guard_conditions: guard_ptrs.as_mut_ptr(),
    };
    let timeout = ffi::rmw_time_t {
        sec: timeout_ms / 1000,
        nsec: (timeout_ms % 1000) * 1_000_000,
    };
    let started = Instant::now();
    let ret = rmw_wait(
        std::ptr::null_mut(),
        &mut guards,
        std::ptr::null_mut(),
        std::ptr::null_mut(),
        std::ptr::null_mut(),
        wait_set,
        &timeout,
    );
    let elapsed_ms = started.elapsed().as_millis();
    assert_eq!(rmw_destroy_wait_set(wait_set), RMW_RET_OK);
    if ret == RMW_RET_OK {
        assert!(
            !guard_ptrs[0].is_null(),
            "RMW_RET_OK must leave graph_guard_condition non-null"
        );
        format!("woke:{elapsed_ms}")
    } else if ret == RMW_RET_TIMEOUT {
        assert!(
            guard_ptrs[0].is_null(),
            "RMW_RET_TIMEOUT must null out graph_guard_condition"
        );
        format!("timeout:{elapsed_ms}")
    } else {
        format!("err:{ret}")
    }
}

impl ChildState {
    /// Take every reader slot of the registry service, opened with the
    /// registry's own static config, so a gather cannot open its subscriber.
    fn hog(&mut self) {
        let config = child_iceoryx_config().expect("the isolated root");
        let node = self.raw_node.get_or_insert_with(|| {
            NodeBuilder::new()
                .config(&sweep_node_config(&config))
                .create::<CerService>()
                .expect("raw node")
        });
        let name: ServiceName = RMW_GRAPH_REGISTRY_SERVICE_NAME
            .try_into()
            .expect("service name");
        let service = node
            .service_builder(&name)
            .publish_subscribe::<[u8]>()
            .subscriber_max_buffer_size(RMW_GRAPH_QUEUE_DEPTH)
            .max_subscribers(RMW_GRAPH_MAX_READERS)
            .max_publishers(RMW_GRAPH_MAX_WRITERS)
            .max_nodes(RMW_GRAPH_MAX_NODES)
            .history_size(0)
            .enable_safe_overflow(true)
            .open_or_create()
            .expect("registry service");
        self.held_slots = (0..RMW_GRAPH_MAX_READERS)
            .map(|_| service.subscriber_builder().create().expect("hold a slot"))
            .collect();
    }

    fn ts(&mut self, name: &str) -> *const ffi::rosidl_message_type_support_t {
        *self
            .type_supports
            .entry(name.to_string())
            .or_insert_with(|| point_ts(name) as usize) as *const _
    }

    unsafe fn list(&self) -> Vec<(String, Vec<String>)> {
        let mut allocator = malloc_allocator();
        let mut nat: ffi::rmw_names_and_types_t = std::mem::zeroed();
        let ret = rmw_get_topic_names_and_types(self.node, &mut allocator, false, &mut nat);
        assert_eq!(ret, RMW_RET_OK, "rmw_get_topic_names_and_types");
        take_names_and_types(&mut nat, &allocator)
    }

    /// One command line in, one reply payload out.
    unsafe fn run(&mut self, line: &str) -> String {
        let words: Vec<&str> = line.split_whitespace().collect();
        let qos = default_qos();
        match words.as_slice() {
            [kind @ ("pub" | "retained"), topic, type_name] => {
                let mut qos = qos;
                if *kind == "retained" {
                    qos.reliability = ffi::RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
                    qos.durability = ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
                    qos.depth = 5;
                }
                let ts = self.ts(type_name);
                let topic_c = CString::new(*topic).expect("topic");
                let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
                let p = rmw_create_publisher(self.node, ts, topic_c.as_ptr(), &qos, &opts);
                assert!(!p.is_null(), "create publisher on {topic}");
                self.publishers.insert(topic.to_string(), p);
                "ok".into()
            }
            ["cap_pub", topic, type_name, max_nodes] => {
                let max_nodes: usize = max_nodes.parse().expect("max_nodes");
                let config = child_iceoryx_config().expect("the isolated root");
                let seed_node = NodeBuilder::new()
                    .config(&sweep_node_config(&config))
                    .create::<CerService>()
                    .expect("seed node");
                let data_name: ServiceName = format!("{topic}/data")
                    .as_str()
                    .try_into()
                    .expect("data service name");
                let attrs =
                    cerulion_core::transport::wire_header_attribute::data_service_specifier()
                        .expect("wire header specifier");
                let _seed = seed_node
                    .service_builder(&data_name)
                    .publish_subscribe::<[u8]>()
                    .max_nodes(max_nodes)
                    .max_publishers(max_nodes)
                    .max_subscribers(max_nodes)
                    .subscriber_max_buffer_size(16)
                    .subscriber_max_borrowed_samples(4)
                    .history_size(16)
                    .enable_safe_overflow(true)
                    .create_with_attributes(&attrs)
                    .expect("create node-capped data service");
                let ts = self.ts(type_name);
                let topic_c = CString::new(*topic).expect("topic");
                let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
                let p = rmw_create_publisher(self.node, ts, topic_c.as_ptr(), &qos, &opts);
                assert!(!p.is_null(), "create publisher on capped {topic}");
                self.publishers.insert(topic.to_string(), p);
                "ok".into()
            }
            ["open_data_full", topic] => {
                use iceoryx2::service::builder::publish_subscribe::PublishSubscribeOpenError;
                let config = child_iceoryx_config().expect("the isolated root");
                let probe_node = NodeBuilder::new()
                    .config(&sweep_node_config(&config))
                    .create::<CerService>()
                    .expect("probe node");
                let data_name: ServiceName = format!("{topic}/data")
                    .as_str()
                    .try_into()
                    .expect("data service name");
                match probe_node
                    .service_builder(&data_name)
                    .publish_subscribe::<[u8]>()
                    .open()
                {
                    Err(PublishSubscribeOpenError::ExceedsMaxNumberOfNodes) => "full".into(),
                    Ok(_) => "opened".into(),
                    Err(other) => format!("err:{other:?}"),
                }
            }
            ["sub", topic, type_name] => {
                let ts = self.ts(type_name);
                let topic_c = CString::new(*topic).expect("topic");
                let opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
                let s = rmw_create_subscription(self.node, ts, topic_c.as_ptr(), &qos, &opts);
                assert!(!s.is_null(), "create subscription on {topic}");
                self.subscriptions.insert(topic.to_string(), s);
                "ok".into()
            }
            ["unpub", topic] => {
                let p = self
                    .publishers
                    .remove(*topic)
                    .expect("a publisher to destroy");
                assert_eq!(rmw_destroy_publisher(self.node, p), RMW_RET_OK);
                "ok".into()
            }
            ["unsub", topic] => {
                let s = self
                    .subscriptions
                    .remove(*topic)
                    .expect("a subscription to destroy");
                assert_eq!(rmw_destroy_subscription(self.node, s), RMW_RET_OK);
                "ok".into()
            }
            ["native", topic] => {
                let rt = rmw_cerulion::runtime::runtime().expect("runtime");
                let p = rt
                    .transport
                    .create_publisher(topic, MaxSliceLen::const_new(4096), 0)
                    .expect("native publisher");
                self.natives.push(p);
                "ok".into()
            }
            ["gid", topic] => {
                let mut gid: ffi::rmw_gid_t = std::mem::zeroed();
                assert_eq!(
                    rmw_get_gid_for_publisher(self.publishers[*topic], &mut gid),
                    RMW_RET_OK
                );
                format!("{:02x?}", gid.data)
            }
            ["publishers", topic] => {
                let topic = CString::new(*topic).unwrap();
                let mut allocator = malloc_allocator();
                let mut info: ffi::rmw_topic_endpoint_info_array_t = std::mem::zeroed();
                assert_eq!(
                    rmw_get_publishers_info_by_topic(
                        self.node,
                        &mut allocator,
                        topic.as_ptr(),
                        false,
                        &mut info
                    ),
                    RMW_RET_OK
                );
                let mut count = usize::MAX;
                assert_eq!(
                    rmw_count_publishers(self.node, topic.as_ptr(), &mut count),
                    RMW_RET_OK
                );
                assert_eq!(count, info.size);
                let mut rows = Vec::new();
                for i in 0..info.size {
                    let record = &*info.info_array.add(i);
                    assert_eq!(record.endpoint_type, ffi::RMW_ENDPOINT_PUBLISHER);
                    let node_name = CStr::from_ptr(record.node_name);
                    assert!(
                        node_name == c"graph_xproc_child" || node_name == c"graph_xproc_reinit",
                        "unexpected node_name {node_name:?}"
                    );
                    assert_eq!(CStr::from_ptr(record.node_namespace), c"/");
                    assert_eq!(record.qos_profile.history, qos.history);
                    let profile = record.qos_profile;
                    let suffix =
                        if profile.durability == ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL {
                            assert_eq!(
                                profile.reliability,
                                ffi::RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT
                            );
                            assert_eq!(profile.depth, 5);
                            ":retained"
                        } else {
                            assert_eq!(profile.reliability, qos.reliability);
                            assert_eq!(profile.durability, qos.durability);
                            assert_eq!(profile.depth, 0);
                            ""
                        };
                    rows.push(format!(
                        "{}={:02x?}{suffix}",
                        CStr::from_ptr(record.topic_type).to_str().unwrap(),
                        record.endpoint_gid
                    ));
                    for s in [record.node_name, record.node_namespace, record.topic_type] {
                        free(s.cast_mut().cast());
                    }
                }
                free(info.info_array.cast());
                rows.sort();
                rows.join(";")
            }
            ["list", prefix] => render(&self.list(), prefix),
            ["gather", prefix] => {
                let rt = rmw_cerulion::runtime::runtime().expect("runtime");
                let own = rt.graph_registry.as_ref().and_then(|w| w.writer_id());
                let gather = rt
                    .transport
                    .gather_rmw_graph(own, RmwGraphGatherWindow::fixed(GATHER_WINDOW))
                    .expect("gather");
                let verdict = match gather.completeness {
                    GatherCompleteness::Settled => "settled".to_string(),
                    GatherCompleteness::Incomplete {
                        live_writers,
                        writers_heard,
                    } => format!("incomplete:{live_writers}:{writers_heard}"),
                };
                let rows: Vec<(String, Vec<String>)> = gather
                    .topics
                    .into_iter()
                    .map(|(t, types)| (t, types.into_iter().collect()))
                    .collect();
                format!("{verdict} {}", render(&rows, prefix))
            }
            ["nulls"] => {
                let mut allocator = malloc_allocator();
                let mut nat: ffi::rmw_names_and_types_t = std::mem::zeroed();
                let codes = [
                    rmw_get_topic_names_and_types(
                        std::ptr::null(),
                        &mut allocator,
                        false,
                        &mut nat,
                    ),
                    rmw_get_topic_names_and_types(self.node, std::ptr::null_mut(), false, &mut nat),
                    rmw_get_topic_names_and_types(
                        self.node,
                        &mut allocator,
                        false,
                        std::ptr::null_mut(),
                    ),
                ];
                codes.map(|c| c.to_string()).join(",")
            }
            ["faults"] => self.fault_walk(),
            ["hog"] => {
                self.hog();
                "ok".into()
            }
            ["unhog"] => {
                self.held_slots.clear();
                "ok".into()
            }
            ["core_warn_panics"] => CORE_GRAPH_WARN_PANICS.load(Ordering::SeqCst).to_string(),
            ["prefix"] => {
                let rt = rmw_cerulion::runtime::runtime().expect("runtime");
                rt.transport.iox_config().global.prefix.to_string()
            }
            ["root_path"] => {
                let rt = rmw_cerulion::runtime::runtime().expect("runtime");
                String::from(rt.transport.iox_config().global.root_path())
            }
            ["send", topic, x, y, z] => {
                let p = *self.publishers.get(*topic).expect("publisher to send on");
                let msg = PointMsg {
                    x: x.parse().expect("x"),
                    y: y.parse().expect("y"),
                    z: z.parse().expect("z"),
                };
                let ret = rmw_publish(
                    p,
                    &msg as *const PointMsg as *const c_void,
                    std::ptr::null_mut(),
                );
                assert_eq!(ret, RMW_RET_OK, "rmw_publish on {topic}");
                "ok".into()
            }
            ["take", topic] => {
                let s = *self
                    .subscriptions
                    .get(*topic)
                    .expect("subscription to take from");
                let mut msg = PointMsg::default();
                let mut taken = false;
                let ret = rmw_take(
                    s,
                    &mut msg as *mut PointMsg as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut(),
                );
                assert_eq!(ret, RMW_RET_OK, "rmw_take on {topic}");
                if taken {
                    format!("got:{},{},{}", msg.x, msg.y, msg.z)
                } else {
                    "none".into()
                }
            }
            ["shutdown"] => {
                assert_eq!(rmw_shutdown(self.context), RMW_RET_OK, "rmw_shutdown");
                "ok".into()
            }
            ["drain_graph_guard"] => {
                let res = wait_graph_guard_once(self.context, self.node, 0);
                if res.starts_with("woke:") {
                    "fired".into()
                } else if res.starts_with("timeout:") {
                    "clear".into()
                } else {
                    res
                }
            }
            ["guard_triggered"] => {
                let graph_guard = rmw_node_get_graph_guard_condition(self.node);
                assert!(!graph_guard.is_null(), "graph_guard_condition");
                let state =
                    &*((*graph_guard).data as *const rmw_cerulion::runtime::GuardConditionState);
                if state.triggered.load(Ordering::Acquire) {
                    "true".into()
                } else {
                    "false".into()
                }
            }
            ["clear_guard_flag"] => {
                let graph_guard = rmw_node_get_graph_guard_condition(self.node);
                assert!(!graph_guard.is_null(), "graph_guard_condition");
                let state =
                    &*((*graph_guard).data as *const rmw_cerulion::runtime::GuardConditionState);
                state.triggered.store(false, Ordering::Release);
                if let Some(d) = &state.doorbell {
                    d.drain();
                }
                "ok".into()
            }
            ["wait_graph_guard", timeout_ms] => {
                let ms: u64 = timeout_ms.parse().expect("timeout_ms");
                wait_graph_guard_once(self.context, self.node, ms)
            }
            ["start_wait_graph_guard", timeout_ms] => {
                assert!(
                    self.pending_wait.is_none(),
                    "a background graph guard wait is already running"
                );
                let ms: u64 = timeout_ms.parse().expect("timeout_ms");
                let ctx_addr = self.context as usize;
                let node_addr = self.node as usize;
                let baseline = rmw_cerulion::test_seams::rmw_wait_block_entries();
                let handle = std::thread::spawn(move || {
                    wait_graph_guard_once(
                        ctx_addr as *mut ffi::rmw_context_t,
                        node_addr as *mut ffi::rmw_node_t,
                        ms,
                    )
                });
                assert!(
                    rmw_cerulion::test_seams::wait_until_rmw_wait_blocks(
                        baseline,
                        Duration::from_secs(5),
                    ),
                    "background waiter did not reach rmw_wait's blocking boundary"
                );
                self.pending_wait = Some(handle);
                "waiting".into()
            }
            ["join_wait_graph_guard"] => {
                let handle = self
                    .pending_wait
                    .take()
                    .expect("no background graph guard wait in flight");
                handle.join().expect("waiter thread panicked")
            }
            ["watcher_wakes"] => {
                let rt = rmw_cerulion::runtime::runtime().expect("runtime");
                let slot = rt.graph_watcher.lock().unwrap_or_else(|e| e.into_inner());
                match slot.as_ref() {
                    Some(w) => w.wakes().to_string(),
                    None => "none".into(),
                }
            }
            ["burst_pub", topic_prefix, count] => {
                let n: usize = count.parse().expect("burst count");
                let ts = self.ts("Point");
                let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
                for i in 0..n {
                    let topic = format!("{topic_prefix}/{i}");
                    let topic_c = CString::new(topic).expect("topic");
                    let p = rmw_create_publisher(self.node, ts, topic_c.as_ptr(), &qos, &opts);
                    assert!(!p.is_null(), "burst create publisher {i}");
                    assert_eq!(rmw_destroy_publisher(self.node, p), RMW_RET_OK);
                }
                "ok".into()
            }
            ["reinit_pub_then_destroy_stale", topic, type_name] => {
                let old_pub = self
                    .publishers
                    .remove(*topic)
                    .expect("stale publisher from shut-down context");
                let old_node = self.node;
                let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
                let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
                assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
                let new_ctx: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
                assert_eq!(rmw_init(&*options, new_ctx), RMW_RET_OK);
                let new_node = rmw_create_node(new_ctx, cstr("graph_xproc_reinit"), cstr("/"));
                assert!(!new_node.is_null(), "new_node");

                let ts = self.ts(type_name);
                let topic_c = CString::new(*topic).expect("topic");
                let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
                let new_pub = rmw_create_publisher(new_node, ts, topic_c.as_ptr(), &qos, &opts);
                assert!(!new_pub.is_null(), "new_pub");

                // Destroy the stale publisher from the shut-down context AFTER
                // the new context registered the same (topic, type).
                assert_eq!(rmw_destroy_publisher(old_node, old_pub), RMW_RET_OK);

                self.context = new_ctx;
                self.node = new_node;
                self.publishers.insert(topic.to_string(), new_pub);
                "ok".into()
            }
            ["race_shutdown_and_reinit", topic, type_name, rounds] => {
                let n: usize = rounds.parse().expect("rounds");
                let ts = self.ts(type_name) as usize;
                let topic_str = (*topic).to_string();
                let mut cur_ctx = self.context;
                let mut cur_node = self.node;
                let mut cur_pub = self
                    .publishers
                    .remove(*topic)
                    .expect("initial publisher for race");

                for _ in 0..n {
                    let barrier = Arc::new(std::sync::Barrier::new(2));
                    let b_shut = Arc::clone(&barrier);
                    let shut_ctx_addr = cur_ctx as usize;
                    let shut_handle = std::thread::spawn(move || {
                        b_shut.wait();
                        assert_eq!(
                            rmw_shutdown(shut_ctx_addr as *mut ffi::rmw_context_t),
                            RMW_RET_OK
                        );
                    });

                    let b_init = Arc::clone(&barrier);
                    let t_clone = topic_str.clone();
                    let init_handle = std::thread::spawn(move || {
                        let mut options: Box<ffi::rmw_init_options_t> =
                            Box::new(std::mem::zeroed());
                        let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
                        assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
                        let next_ctx: *mut ffi::rmw_context_t =
                            Box::leak(Box::new(std::mem::zeroed()));
                        b_init.wait();
                        assert_eq!(rmw_init(&*options, next_ctx), RMW_RET_OK);
                        let next_node =
                            rmw_create_node(next_ctx, cstr("graph_xproc_raced"), cstr("/"));
                        assert!(!next_node.is_null(), "next_node");
                        let topic_c = CString::new(t_clone).expect("topic");
                        let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
                        let next_pub = rmw_create_publisher(
                            next_node,
                            ts as *const ffi::rosidl_message_type_support_t,
                            topic_c.as_ptr(),
                            &qos,
                            &opts,
                        );
                        assert!(!next_pub.is_null(), "next_pub");
                        (next_ctx as usize, next_node as usize, next_pub as usize)
                    });

                    shut_handle.join().expect("shutdown thread");
                    let (next_ctx_a, next_node_a, next_pub_a) =
                        init_handle.join().expect("reinit thread");
                    assert_eq!(rmw_destroy_publisher(cur_node, cur_pub), RMW_RET_OK);
                    cur_ctx = next_ctx_a as *mut ffi::rmw_context_t;
                    cur_node = next_node_a as *mut ffi::rmw_node_t;
                    cur_pub = next_pub_a as *mut ffi::rmw_publisher_t;
                }
                self.context = cur_ctx;
                self.node = cur_node;
                self.publishers.insert(topic_str, cur_pub);
                "ok".into()
            }
            other => panic!("unknown child command {other:?}"),
        }
    }

    /// Fail the allocator at the first, second, ... allocation until a call
    /// succeeds. One `budget:ret:state` row per call, where `state` is `clean`
    /// when the ledger balances and (for a failed call) the out-param is empty.
    unsafe fn fault_walk(&self) -> String {
        let mut rows = Vec::new();
        for budget in 0..64 {
            let state = FaultAlloc::with_budget(budget);
            let mut allocator = fault_allocator(&state);
            let mut nat: ffi::rmw_names_and_types_t = std::mem::zeroed();
            let ret = rmw_get_topic_names_and_types(self.node, &mut allocator, false, &mut nat);
            let empty = nat.names.size == 0 && nat.names.data.is_null() && nat.types.is_null();
            if ret == RMW_RET_OK {
                take_names_and_types(&mut nat, &allocator);
            }
            let clean = state.balanced() && (ret == RMW_RET_OK || empty);
            rows.push(format!(
                "{budget}:{ret}:{}",
                if clean { "clean" } else { "dirty" }
            ));
            if ret == RMW_RET_OK {
                break;
            }
        }
        rows.join(";")
    }
}

/// `#[ignore]`d: only an arm spawns it, with `ENV_CHILD=1` and the root.
// `process::exit` is the point of the `exit` command: the process dies with
// every endpoint live and nothing dropped, as a ROS process does when it ends.
#[allow(clippy::disallowed_methods)]
#[test]
#[ignore]
fn subprocess_child_rmw_process() {
    if std::env::var(ENV_CHILD).as_deref() != Ok("1") {
        return;
    }
    if std::env::var(ENV_PANICKING_LOG).as_deref() == Ok("1") {
        tracing::subscriber::set_global_default(PanicOnGraphReport)
            .expect("the first subscriber of this process");
    } else if std::env::var(ENV_PANIC_ON_CORE_GRAPH_WARN).as_deref() == Ok("1") {
        tracing::subscriber::set_global_default(PanicOnCoreGraphWarn)
            .expect("the first subscriber of this process");
    }
    let (early_raw_node, early_bad_change) =
        if std::env::var(ENV_HOLD_BAD_CHANGE_BEFORE_NODE).as_deref() == Ok("1") {
            let config = child_iceoryx_config().expect("the isolated root");
            let node = NodeBuilder::new()
                .config(&sweep_node_config(&config))
                .create::<CerService>()
                .expect("raw node");
            let name: ServiceName =
                cerulion_core::transport::rmw_graph_registry::RMW_GRAPH_CHANGE_SERVICE_NAME
                    .try_into()
                    .expect("service name");
            let service = node
                .service_builder(&name)
                .event()
                .max_listeners(1)
                .max_notifiers(1)
                .open_or_create()
                .expect("incompatible change service before node creation");
            (Some(node), Some(service))
        } else {
            (None, None)
        };
    let is_replay = std::env::var_os("CERULION_RMW_REPLAY").is_some_and(|v| !v.is_empty());
    let preinit_shared =
        !is_replay || std::env::var(ENV_PREINIT_SHARED_TRANSPORT).as_deref() == Ok("1");
    let preinit_manager = if preinit_shared {
        let config = child_iceoryx_config().expect("the parent sets the isolated root");
        Some(
            TransportManager::init_with_config(
                TransportConfig {
                    node_name: format!("rmw_cerulion_{}", std::process::id()),
                    ..Default::default()
                },
                config,
            )
            .expect("the child initialises the transport on the isolated root"),
        )
    } else {
        None
    };
    let mut out = std::io::stdout().lock();
    unsafe {
        let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
        let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
        assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
        let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
        let init_ret = rmw_init(&*options, context);
        if std::env::var(ENV_EXPECT_INIT_ERR).as_deref() == Ok("1") {
            let transport_live = TransportManager::get().is_ok();
            writeln!(out).expect("reply");
            writeln!(
                out,
                "{REPLY}init_ret:{init_ret}:transport_live:{transport_live}"
            )
            .expect("reply");
            out.flush().expect("flush");
            std::process::exit(0);
        }
        assert_eq!(init_ret, RMW_RET_OK);
        let node = rmw_create_node(context, cstr("graph_xproc_child"), cstr("/"));
        assert!(!node.is_null(), "node");
        let rt = rmw_cerulion::runtime::runtime().expect("runtime");
        if let Some(manager) = preinit_manager {
            assert!(
                std::sync::Arc::ptr_eq(&rt.transport, &manager),
                "the rmw runtime did not adopt the isolated transport"
            );
        }
        let mut state = ChildState {
            context,
            node,
            type_supports: HashMap::new(),
            publishers: HashMap::new(),
            subscriptions: HashMap::new(),
            natives: Vec::new(),
            held_slots: Vec::new(),
            _bad_change_service: early_bad_change,
            raw_node: early_raw_node,
            pending_wait: None,
        };
        // A leading newline: libtest has printed `test <name> ... ` already.
        writeln!(out).expect("reply");
        writeln!(out, "{REPLY}ready").expect("reply");
        out.flush().expect("flush");
        for line in std::io::stdin().lock().lines() {
            let line = line.expect("stdin");
            if line.trim() == "exit" {
                std::process::exit(0);
            }
            let reply = state.run(&line);
            writeln!(out, "{REPLY}{reply}").expect("reply");
            out.flush().expect("flush");
        }
    }
    std::process::exit(0);
}

// =====================================================================
// THE PARENT
// =====================================================================

/// A child rmw process. Dropping it kills and reaps a child that still runs.
struct Child {
    name: &'static str,
    process: std::process::Child,
    stdin: Option<std::process::ChildStdin>,
    replies: Receiver<String>,
    stderr: Arc<Mutex<Vec<String>>>,
    stderr_reader: Option<std::thread::JoinHandle<()>>,
}

impl Child {
    fn spawn(root: &IsolatedRoot, name: &'static str) -> Child {
        Self::spawn_with(root, name, &[])
    }

    fn spawn_with(root: &IsolatedRoot, name: &'static str, envs: &[(&str, &str)]) -> Child {
        Self::spawn_in(root, None, name, envs)
    }

    fn spawn_in(
        root: &IsolatedRoot,
        cwd: Option<&std::path::Path>,
        name: &'static str,
        envs: &[(&str, &str)],
    ) -> Child {
        let mut child = Self::spawn_raw(root, cwd, name, envs);
        assert_eq!(child.reply("start"), "ready");
        child
    }

    fn spawn_expecting_init_reply(
        root: &IsolatedRoot,
        cwd: Option<&std::path::Path>,
        name: &'static str,
        envs: &[(&str, &str)],
    ) -> (String, Vec<String>) {
        let mut child = Self::spawn_raw(root, cwd, name, envs);
        let reply = child.reply("init_ret");
        let deadline = Instant::now() + REPLY_DEADLINE;
        loop {
            match child.process.try_wait().expect("try_wait") {
                Some(status) => {
                    assert!(
                        status.success(),
                        "child {} exited with {status}",
                        child.name
                    );
                    break;
                }
                None if Instant::now() > deadline => {
                    panic!("child {} did not exit in {REPLY_DEADLINE:?}", child.name)
                }
                None => std::thread::sleep(Duration::from_millis(10)),
            }
        }
        if let Some(reader) = child.stderr_reader.take() {
            reader.join().expect("stderr reader");
        }
        let lines = child.stderr.lock().expect("stderr lines").clone();
        (reply, lines)
    }

    fn spawn_raw(
        root: &IsolatedRoot,
        cwd: Option<&std::path::Path>,
        name: &'static str,
        envs: &[(&str, &str)],
    ) -> Child {
        let exe = std::env::current_exe().expect("current_exe");
        let mut command = std::process::Command::new(exe);
        command
            .args([
                "--exact",
                CHILD_TEST,
                "--ignored",
                "--nocapture",
                "--test-threads=1",
            ])
            .env(ENV_CHILD, "1")
            .env(CHILD_IOX2_ROOT_ENV, &root.root)
            .env(CHILD_IOX2_PREFIX_ENV, &root.prefix)
            .stdin(std::process::Stdio::piped())
            .stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::piped());
        if let Some(dir) = cwd {
            command.current_dir(dir);
        }
        for (key, value) in envs {
            command.env(key, value);
        }
        let mut process = command.spawn().expect("spawn child");
        let stdin = process.stdin.take();
        let stdout = process.stdout.take().expect("child stdout");
        let child_stderr = process.stderr.take().expect("child stderr");
        let (tx, replies) = std::sync::mpsc::channel();
        // Drain stdout to its end even after the parent stops reading, so the
        // child never fails a write on a closed pipe.
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if let Some(at) = line.find(REPLY) {
                    let _ = tx.send(line[at + REPLY.len()..].to_string());
                }
            }
        });
        let stderr = Arc::new(Mutex::new(Vec::new()));
        let sink = Arc::clone(&stderr);
        let stderr_reader = std::thread::spawn(move || {
            for line in BufReader::new(child_stderr).lines() {
                let Ok(line) = line else { break };
                eprintln!("[{name}] {line}");
                sink.lock().expect("stderr lines").push(line);
            }
        });
        Child {
            name,
            process,
            stdin,
            replies,
            stderr,
            stderr_reader: Some(stderr_reader),
        }
    }

    fn reply(&mut self, what: &str) -> String {
        match self.replies.recv_timeout(REPLY_DEADLINE) {
            Ok(reply) => reply,
            Err(RecvTimeoutError::Timeout) => {
                panic!(
                    "child {} gave no reply to `{what}` in {REPLY_DEADLINE:?}",
                    self.name
                )
            }
            Err(RecvTimeoutError::Disconnected) => {
                panic!("child {} exited before it replied to `{what}`", self.name)
            }
        }
    }

    fn ask(&mut self, command: &str) -> String {
        let stdin = self.stdin.as_mut().expect("child stdin");
        writeln!(stdin, "{command}").expect("write a command");
        stdin.flush().expect("flush a command");
        self.reply(command)
    }

    /// Send a signal to this child, by the process id this test started.
    fn signal(&self, signal: &str) {
        let status = std::process::Command::new("kill")
            .args([signal, &self.process.id().to_string()])
            .status()
            .expect("run kill");
        assert!(status.success(), "kill {signal} child {}", self.name);
    }

    /// End the child with `process::exit(0)`, every endpoint still live, wait
    /// until it is gone, and return every line it wrote to stderr.
    fn exit_without_destroying(mut self) -> Vec<String> {
        let stdin = self.stdin.as_mut().expect("child stdin");
        writeln!(stdin, "exit").expect("write exit");
        stdin.flush().expect("flush exit");
        let deadline = Instant::now() + REPLY_DEADLINE;
        loop {
            match self.process.try_wait().expect("try_wait") {
                Some(status) => {
                    assert!(status.success(), "child {} exited with {status}", self.name);
                    break;
                }
                None if Instant::now() > deadline => {
                    panic!("child {} did not exit in {REPLY_DEADLINE:?}", self.name)
                }
                None => std::thread::sleep(Duration::from_millis(10)),
            }
        }
        if let Some(reader) = self.stderr_reader.take() {
            reader.join().expect("stderr reader");
        }
        self.stderr.lock().expect("stderr lines").clone()
    }
}

/// How many of `lines` contain `text`.
fn count(lines: &[String], text: &str) -> usize {
    lines.iter().filter(|l| l.contains(text)).count()
}

/// A scratch directory removed on drop.
struct ScratchDir(std::path::PathBuf);

impl ScratchDir {
    fn mint(tag: &str) -> Self {
        let dir = std::env::temp_dir().join(format!("{tag}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("scratch dir");
        Self(dir)
    }
}

impl Drop for ScratchDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

impl Drop for Child {
    fn drop(&mut self) {
        drop(self.stdin.take());
        if let Ok(None) = self.process.try_wait() {
            let _ = self.process.kill();
        }
        let _ = self.process.wait();
    }
}

/// A topic prefix no other arm uses.
fn prefix(arm: &str) -> String {
    format!("/rgx_{arm}_{}", std::process::id())
}

#[test]
#[serial]
fn publisher_queries_follow_live_ports_without_listing_topics_first() {
    let root = IsolatedRoot::mint("rgxpub");
    let topic = prefix("publishers");
    let query = format!("publishers {topic}");
    let mut first = Child::spawn(&root, "first");
    let mut reader = Child::spawn(&root, "reader");
    assert_eq!(reader.ask(&query), "");
    assert_eq!(first.ask(&format!("sub {topic} Point")), "ok");
    assert_eq!(reader.ask(&query), "");
    assert_eq!(first.ask(&format!("pub {topic} Point")), "ok");
    let row =
        |child: &mut Child| format!("rmw_gx/msg/Point={}", child.ask(&format!("gid {topic}")));
    let a = row(&mut first);
    assert_eq!(reader.ask(&query), a);
    let mut late = Child::spawn(&root, "late");
    assert_eq!(late.ask(&query), a);
    assert_eq!(reader.ask(&format!("retained {topic} Point")), "ok");
    let b = row(&mut reader);
    assert_ne!(a, b);
    let mut both = [a.clone(), format!("{b}:retained")];
    both.sort();
    for child in [&mut first, &mut reader, &mut late] {
        assert_eq!(child.ask(&query), both.join(";"));
    }
    assert_eq!(reader.ask(&format!("unpub {topic}")), "ok");
    assert_eq!(late.ask(&query), a);
    first.exit_without_destroying();
    assert_eq!(late.ask(&query), "");
    assert_eq!(late.ask(&format!("native {topic}")), "ok");
    assert_eq!(reader.ask(&query), "");
}

#[test]
#[serial]
fn publisher_queries_report_remote_publishers_when_topic_node_slots_are_full() {
    let root = IsolatedRoot::mint("rgxfull");
    let topic = prefix("full_nodes");
    let query = format!("publishers {topic}");
    let mut pub_a = Child::spawn(&root, "pub_a");
    let mut pub_b = Child::spawn(&root, "pub_b");
    let mut reader = Child::spawn(&root, "reader");

    // Two node slots on `{topic}/data`: pub_a creates the capped service and
    // attaches (releasing its temporary seed node), then pub_b takes the second
    // and final node slot.
    assert_eq!(pub_a.ask(&format!("cap_pub {topic} Point 2")), "ok");
    assert_eq!(pub_b.ask(&format!("pub {topic} Point")), "ok");

    // Anti-vacuity: confirm the data service has zero free node slots for a
    // separate process.
    assert_eq!(reader.ask(&format!("open_data_full {topic}")), "full");

    let row =
        |child: &mut Child| format!("rmw_gx/msg/Point={}", child.ask(&format!("gid {topic}")));
    let a = row(&mut pub_a);
    let b = row(&mut pub_b);
    assert_ne!(a, b);
    let mut expected = [a.clone(), b];
    expected.sort();

    // A separate process with no endpoint on the full topic must still see both
    // live remote publishers via both rmw_count_publishers and
    // rmw_get_publishers_info_by_topic.
    assert_eq!(reader.ask(&query), expected.join(";"));

    // Destroying one publisher removes it immediately while keeping the other.
    assert_eq!(pub_b.ask(&format!("unpub {topic}")), "ok");
    assert_eq!(reader.ask(&query), a);

    // Process exit without destroy clears the remaining publisher.
    pub_a.exit_without_destroying();
    assert_eq!(reader.ask(&query), "");
}

#[test]
#[serial]
fn another_process_lists_a_childs_publisher_and_subscription_only_topic_with_exact_types() {
    let root = IsolatedRoot::mint("rgxa");
    let p = prefix("a");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    assert_eq!(
        talker.ask(&format!("pub {p}/joint_states JointState")),
        "ok"
    );
    assert_eq!(talker.ask(&format!("sub {p}/commands Command")), "ok");
    assert_eq!(lister.ask(&format!("pub {p}/local Local")), "ok");
    let expected = format!(
        "{p}/commands=rmw_gx/msg/Command;{p}/joint_states=rmw_gx/msg/JointState;\
         {p}/local=rmw_gx/msg/Local"
    );
    assert_eq!(lister.ask(&format!("list {p}")), expected);
    assert_eq!(talker.ask(&format!("list {p}")), expected);
}

#[test]
#[serial]
fn a_destroyed_endpoint_leaves_the_listing_of_another_process() {
    let root = IsolatedRoot::mint("rgxb");
    let p = prefix("b");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    assert_eq!(
        talker.ask(&format!("pub {p}/joint_states JointState")),
        "ok"
    );
    assert_eq!(talker.ask(&format!("sub {p}/commands Command")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/commands=rmw_gx/msg/Command;{p}/joint_states=rmw_gx/msg/JointState")
    );
    assert_eq!(talker.ask(&format!("unpub {p}/joint_states")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/commands=rmw_gx/msg/Command")
    );
    assert_eq!(talker.ask(&format!("unsub {p}/commands")), "ok");
    assert_eq!(lister.ask(&format!("list {p}")), "");
}

#[test]
#[serial]
fn a_process_that_exits_without_destroying_leaves_the_listing_and_is_not_waited_for() {
    let root = IsolatedRoot::mint("rgxc");
    let p = prefix("c");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    assert_eq!(
        talker.ask(&format!("pub {p}/joint_states JointState")),
        "ok"
    );
    assert_eq!(
        lister.ask(&format!("gather {p}")),
        format!("settled {p}/joint_states=rmw_gx/msg/JointState")
    );
    talker.exit_without_destroying();
    // The exited process's port is still listed on the registry service; its
    // node is dead, so the gather does not wait for it and drops its pairs.
    assert_eq!(lister.ask(&format!("gather {p}")), "settled ");
    assert_eq!(lister.ask(&format!("list {p}")), "");
}

#[test]
#[serial]
fn a_topic_a_native_publisher_created_first_lists_with_the_ros_type() {
    let root = IsolatedRoot::mint("rgxd");
    let p = prefix("d");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    assert_eq!(lister.ask(&format!("native {p}/native_first")), "ok");
    assert_eq!(lister.ask(&format!("list {p}")), "");
    assert_eq!(talker.ask(&format!("pub {p}/native_first Gamma")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/native_first=rmw_gx/msg/Gamma")
    );
}

#[test]
#[serial]
fn two_processes_with_different_types_on_one_topic_list_both_sorted() {
    let root = IsolatedRoot::mint("rgxe");
    let p = prefix("e");
    let mut first = Child::spawn(&root, "first");
    let mut second = Child::spawn(&root, "second");
    assert_eq!(first.ask(&format!("sub {p}/shared Zulu")), "ok");
    assert_eq!(second.ask(&format!("pub {p}/shared Alpha")), "ok");
    let expected = format!("{p}/shared=rmw_gx/msg/Alpha,rmw_gx/msg/Zulu");
    assert_eq!(first.ask(&format!("list {p}")), expected);
    assert_eq!(second.ask(&format!("list {p}")), expected);
}

#[test]
#[serial]
fn two_listings_of_the_same_graph_are_byte_identical_whatever_the_creation_order() {
    let root = IsolatedRoot::mint("rgxf");
    let p = prefix("f");
    let mut lister = Child::spawn(&root, "lister");
    let mut forward = Child::spawn(&root, "forward");
    let mut backward = Child::spawn(&root, "backward");
    for (topic, ty) in [("a", "Alpha"), ("b", "Bravo"), ("c", "Charlie")] {
        assert_eq!(forward.ask(&format!("pub {p}/fwd/{topic} {ty}")), "ok");
    }
    for (topic, ty) in [("c", "Charlie"), ("b", "Bravo"), ("a", "Alpha")] {
        assert_eq!(backward.ask(&format!("pub {p}/bwd/{topic} {ty}")), "ok");
    }
    let expected = format!(
        "{p}/bwd/a=rmw_gx/msg/Alpha;{p}/bwd/b=rmw_gx/msg/Bravo;{p}/bwd/c=rmw_gx/msg/Charlie;\
         {p}/fwd/a=rmw_gx/msg/Alpha;{p}/fwd/b=rmw_gx/msg/Bravo;{p}/fwd/c=rmw_gx/msg/Charlie"
    );
    assert_eq!(lister.ask(&format!("list {p}")), expected);
    assert_eq!(lister.ask(&format!("list {p}")), expected);
}

#[test]
#[serial]
fn an_endpoint_whose_type_name_is_over_the_frame_bound_is_created_but_listed_only_locally() {
    let root = IsolatedRoot::mint("rgxg");
    let p = prefix("g");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    // `rmw_gx/msg/` is 11 bytes, so a 250-byte name makes a 261-byte type name,
    // over the registry's 256-byte bound.
    let long = "L".repeat(250);
    assert_eq!(talker.ask(&format!("pub {p}/long {long}")), "ok");
    assert_eq!(talker.ask(&format!("pub {p}/short Short")), "ok");
    assert_eq!(
        talker.ask(&format!("list {p}")),
        format!("{p}/long=rmw_gx/msg/{long};{p}/short=rmw_gx/msg/Short")
    );
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/short=rmw_gx/msg/Short")
    );
    // The destroy of the refused endpoint succeeds and removes nothing else.
    assert_eq!(talker.ask(&format!("unpub {p}/long")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/short=rmw_gx/msg/Short")
    );
    let talker_log = talker.exit_without_destroying();
    assert_eq!(
        count(&talker_log, "an endpoint is not listed for other processes"),
        1,
        "the refused name logs once: {talker_log:#?}"
    );
}

#[test]
#[serial]
fn a_listing_with_a_null_argument_is_refused() {
    let root = IsolatedRoot::mint("rgxh");
    let mut lister = Child::spawn(&root, "lister");
    let refused = RMW_RET_INVALID_ARGUMENT;
    assert_eq!(
        lister.ask("nulls"),
        format!("{refused},{refused},{refused}")
    );
}

#[test]
#[serial]
fn a_failed_allocation_at_every_point_frees_everything_and_leaves_the_out_param_empty() {
    let root = IsolatedRoot::mint("rgxi");
    let p = prefix("i");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    // One topic with two types, one from each process: the names array (its
    // buffer and one string), the types buffer, and the topic's types array
    // (its buffer and two strings) make six allocations.
    assert_eq!(lister.ask(&format!("sub {p}/mixed Zulu")), "ok");
    assert_eq!(talker.ask(&format!("pub {p}/mixed Alpha")), "ok");
    let bad = RMW_RET_BAD_ALLOC;
    assert_eq!(
        lister.ask("faults"),
        format!(
            "0:{bad}:clean;1:{bad}:clean;2:{bad}:clean;3:{bad}:clean;4:{bad}:clean;\
             5:{bad}:clean;6:0:clean"
        )
    );
}

#[test]
#[serial]
fn a_failed_allocation_in_a_later_topic_frees_the_types_of_every_earlier_topic() {
    let root = IsolatedRoot::mint("rgxn");
    let p = prefix("n");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    // Two topics in sorted order: `a_mixed` with two types, one from each
    // process, then `b_single` with one. The names array (its buffer and two
    // strings) and the types buffer make four allocations, `a_mixed`'s types
    // array (its buffer and two strings) three more, and `b_single`'s (its
    // buffer and one string) the last two. Budgets 7 and 8 fail inside
    // `b_single`, after `a_mixed`'s array is whole; the ledger balances only
    // when that earlier array is freed too.
    assert_eq!(lister.ask(&format!("sub {p}/a_mixed Zulu")), "ok");
    assert_eq!(talker.ask(&format!("pub {p}/a_mixed Alpha")), "ok");
    assert_eq!(talker.ask(&format!("pub {p}/b_single Bravo")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/a_mixed=rmw_gx/msg/Alpha,rmw_gx/msg/Zulu;{p}/b_single=rmw_gx/msg/Bravo")
    );
    let bad = RMW_RET_BAD_ALLOC;
    assert_eq!(
        lister.ask("faults"),
        format!(
            "0:{bad}:clean;1:{bad}:clean;2:{bad}:clean;3:{bad}:clean;4:{bad}:clean;\
             5:{bad}:clean;6:{bad}:clean;7:{bad}:clean;8:{bad}:clean;9:0:clean"
        )
    );
}

/// The host's tracing subscriber panics on every report the rmw graph
/// registry wiring makes. Each report runs on a handle that is already in the
/// local graph, or on a listing that already holds its answer, so the
/// creates, the destroy and the listings still succeed.
#[test]
#[serial]
fn a_panicking_host_subscriber_fails_no_create_destroy_or_listing() {
    let root = IsolatedRoot::mint("rgxo");
    let p = prefix("o");
    let mut lister = Child::spawn_with(&root, "lister", &[(ENV_PANICKING_LOG, "1")]);
    let mut talker = Child::spawn(&root, "talker");
    let mut hog = Child::spawn(&root, "hog");
    assert_eq!(talker.ask(&format!("pub {p}/remote Remote")), "ok");
    // Two refused names report a failure and a suppressed repeat, and the next
    // listed endpoint reports the recovery.
    let long = "L".repeat(250);
    assert_eq!(lister.ask(&format!("pub {p}/long_a {long}")), "ok");
    assert_eq!(lister.ask(&format!("pub {p}/long_b {long}")), "ok");
    assert_eq!(lister.ask(&format!("pub {p}/short Short")), "ok");
    assert_eq!(lister.ask(&format!("unpub {p}/long_a")), "ok");
    assert_eq!(lister.ask(&format!("unpub {p}/long_b")), "ok");
    // Two gathers that cannot open report a failure and a suppressed repeat,
    // and the next full listing reports the recovery.
    assert_eq!(hog.ask("hog"), "ok");
    for _ in 0..2 {
        assert_eq!(
            lister.ask(&format!("list {p}")),
            format!("{p}/short=rmw_gx/msg/Short")
        );
    }
    assert_eq!(hog.ask("unhog"), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/remote=rmw_gx/msg/Remote;{p}/short=rmw_gx/msg/Short")
    );
    assert_eq!(
        talker.ask(&format!("list {p}")),
        format!("{p}/remote=rmw_gx/msg/Remote;{p}/short=rmw_gx/msg/Short")
    );
    // Every report the host subscriber saw panicked, and every call above
    // still answered. Per latch there is a failure, a suppressed repeat and a
    // recovery, but the suppressed repeat is a `debug!` and `cerulion_core`
    // builds `tracing` with `release_max_level_info`: a release build never
    // emits it. So the count is three per latch in a debug build and two in a
    // release build (a failure and a recovery).
    let log = lister.exit_without_destroying();
    let reports_per_latch = if cfg!(debug_assertions) { 3 } else { 2 };
    assert_eq!(count(&log, HOST_PANIC), 2 * reports_per_latch, "{log:#?}");
}

#[test]
#[serial]
fn one_pair_lists_once_for_two_processes_and_until_its_last_local_endpoint_leaves() {
    let root = IsolatedRoot::mint("rgxj");
    let p = prefix("j");
    let mut lister = Child::spawn(&root, "lister");
    let mut talker = Child::spawn(&root, "talker");
    let mut other = Child::spawn(&root, "other");
    assert_eq!(talker.ask(&format!("pub {p}/shared Same")), "ok");
    assert_eq!(other.ask(&format!("pub {p}/shared Same")), "ok");
    assert_eq!(talker.ask(&format!("pub {p}/counted Count")), "ok");
    assert_eq!(talker.ask(&format!("sub {p}/counted Count")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/counted=rmw_gx/msg/Count;{p}/shared=rmw_gx/msg/Same")
    );
    assert_eq!(talker.ask(&format!("unpub {p}/counted")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/counted=rmw_gx/msg/Count;{p}/shared=rmw_gx/msg/Same")
    );
    assert_eq!(talker.ask(&format!("unsub {p}/counted")), "ok");
    assert_eq!(talker.ask(&format!("unpub {p}/shared")), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/shared=rmw_gx/msg/Same")
    );
}

/// The lister logs at info, so its recovery line is visible.
const LISTER_LOG: (&str, &str) = ("RUST_LOG", "rmw_cerulion=info,cerulion_core=warn");
const MISSED: &str = "topic listing may miss topics of other processes; it returns";
const HEARD_AGAIN: &str = "topic listing hears every other process again";

#[test]
#[serial]
fn a_listing_that_cannot_hear_a_stopped_process_returns_its_own_topics_and_warns_once() {
    let root = IsolatedRoot::mint("rgxk");
    let p = prefix("k");
    let mut lister = Child::spawn_with(&root, "lister", &[LISTER_LOG]);
    let mut talker = Child::spawn(&root, "talker");
    assert_eq!(lister.ask(&format!("pub {p}/local Local")), "ok");
    assert_eq!(talker.ask(&format!("pub {p}/remote Remote")), "ok");
    let both = format!("{p}/local=rmw_gx/msg/Local;{p}/remote=rmw_gx/msg/Remote");
    assert_eq!(lister.ask(&format!("list {p}")), both);
    // A stopped process keeps its live node and its writer, and answers no
    // doorbell: every listing ends its window `Incomplete`.
    let gid = talker.ask(&format!("gid {p}/remote"));
    talker.signal("-STOP");
    assert_eq!(
        lister.ask(&format!("publishers {p}/remote")),
        format!("rmw_gx/msg/Remote={gid}")
    );
    for _ in 0..3 {
        assert_eq!(
            lister.ask(&format!("list {p}")),
            format!("{p}/local=rmw_gx/msg/Local")
        );
    }
    talker.signal("-CONT");
    assert_eq!(lister.ask(&format!("list {p}")), both);
    let log = lister.exit_without_destroying();
    assert_eq!(count(&log, MISSED), 1, "{log:#?}");
    assert_eq!(count(&log, HEARD_AGAIN), 1, "{log:#?}");
}

#[test]
#[serial]
fn a_listing_whose_gather_cannot_open_returns_its_own_topics_and_warns_once() {
    let root = IsolatedRoot::mint("rgxl");
    let p = prefix("l");
    let mut lister = Child::spawn_with(&root, "lister", &[LISTER_LOG]);
    let mut talker = Child::spawn(&root, "talker");
    let mut hog = Child::spawn(&root, "hog");
    assert_eq!(lister.ask(&format!("pub {p}/local Local")), "ok");
    assert_eq!(talker.ask(&format!("pub {p}/remote Remote")), "ok");
    assert_eq!(hog.ask("hog"), "ok");
    for _ in 0..3 {
        assert_eq!(
            lister.ask(&format!("list {p}")),
            format!("{p}/local=rmw_gx/msg/Local")
        );
    }
    assert_eq!(hog.ask("unhog"), "ok");
    assert_eq!(
        lister.ask(&format!("list {p}")),
        format!("{p}/local=rmw_gx/msg/Local;{p}/remote=rmw_gx/msg/Remote")
    );
    let log = lister.exit_without_destroying();
    assert_eq!(count(&log, MISSED), 1, "{log:#?}");
    assert!(
        log.iter()
            .any(|l| l.contains(MISSED) && l.contains("could not create the gather subscriber")),
        "the warning names the cause: {log:#?}"
    );
    assert_eq!(count(&log, HEARD_AGAIN), 1, "{log:#?}");
}

/// Write `config/iceoryx2.toml` under `dir` so a child whose `Config::global_config()`
/// resolves from its working directory uses `root` instead of `/tmp/iceoryx2/`.
fn write_iox_config(dir: &std::path::Path, root: &IsolatedRoot) {
    let config_dir = dir.join("config");
    std::fs::create_dir_all(&config_dir).expect("config dir");
    std::fs::write(
        config_dir.join("iceoryx2.toml"),
        format!(
            "[global]\nroot-path = \"{}\"\nprefix = \"{}\"\n",
            root.root, root.prefix
        ),
    )
    .expect("write iceoryx2.toml");
}

#[test]
#[serial]
fn a_replayed_process_neither_lists_its_topics_for_others_nor_reads_theirs() {
    let root = IsolatedRoot::mint("rgxm");
    let logs = ScratchDir::mint("rgx_delivery_logs");
    let cfg_dir = ScratchDir::mint("rgxm_cfg");
    write_iox_config(&cfg_dir.0, &root);
    let logs_dir = logs.0.to_str().expect("utf-8 path").to_string();
    let p = prefix("m");
    let mut talker = Child::spawn(&root, "talker");
    assert_eq!(talker.ask(&format!("pub {p}/live Live")), "ok");

    let mut recorder = Child::spawn_with(
        &root,
        "recorder",
        &[("CERULION_RMW_DELIVERY_LOG", logs_dir.as_str())],
    );
    assert_eq!(recorder.ask(&format!("pub {p}/replayed Replayed")), "ok");
    let both = format!("{p}/live=rmw_gx/msg/Live;{p}/replayed=rmw_gx/msg/Replayed");
    assert_eq!(recorder.ask(&format!("list {p}")), both);
    assert_eq!(talker.ask(&format!("list {p}")), both);
    assert_eq!(
        talker.ask(&format!("publishers {p}/replayed")),
        format!(
            "rmw_gx/msg/Replayed={}",
            recorder.ask(&format!("gid {p}/replayed"))
        )
    );
    assert_eq!(recorder.ask("shutdown"), "ok");
    recorder.exit_without_destroying();
    assert_eq!(
        talker.ask(&format!("list {p}")),
        format!("{p}/live=rmw_gx/msg/Live")
    );

    let log = std::fs::read_dir(&logs.0)
        .expect("the recording directory")
        .map(|e| e.expect("entry").path())
        .find(|path| path.to_string_lossy().ends_with(".rdl.mcap"))
        .expect("the recorder wrote a delivery log");
    let log = log.to_str().expect("utf-8 path").to_string();
    let mut replayed = Child::spawn_in(
        &root,
        Some(&cfg_dir.0),
        "replayed",
        &[("CERULION_RMW_REPLAY", log.as_str())],
    );
    let replay_prefix = replayed.ask("prefix");
    assert!(
        resim_namespace_slot(&replay_prefix).is_some(),
        "replayed child must run on a private cer_resim_ prefix, got '{replay_prefix}'"
    );
    assert_eq!(
        std::path::Path::new(&replayed.ask("root_path")),
        std::path::Path::new(&root.root),
        "replayed child must keep the configured iceoryx2 root_path"
    );
    assert_eq!(replayed.ask(&format!("pub {p}/replayed Replayed")), "ok");
    assert_eq!(
        replayed.ask(&format!("list {p}")),
        format!("{p}/replayed=rmw_gx/msg/Replayed")
    );
    assert_eq!(
        talker.ask(&format!("list {p}")),
        format!("{p}/live=rmw_gx/msg/Live")
    );
    assert_eq!(talker.ask(&format!("publishers {p}/replayed")), "");
    assert_eq!(replayed.ask("shutdown"), "ok");
    replayed.exit_without_destroying();
}

#[test]
#[serial]
fn a_replayed_process_publishes_only_on_its_private_namespace_and_never_reaches_live_subscribers() {
    let root = IsolatedRoot::mint("rgxp");
    let logs = ScratchDir::mint("rgxp_logs");
    let cfg_dir = ScratchDir::mint("rgxp_cfg");
    write_iox_config(&cfg_dir.0, &root);
    let logs_dir = logs.0.to_str().expect("utf-8 path").to_string();
    let p = prefix("p");

    let mut live_sub = Child::spawn(&root, "live_sub");
    assert_eq!(live_sub.ask(&format!("sub {p}/cmd Point")), "ok");

    let mut recorder = Child::spawn_with(
        &root,
        "recorder",
        &[("CERULION_RMW_DELIVERY_LOG", logs_dir.as_str())],
    );
    assert_eq!(recorder.ask(&format!("pub {p}/cmd Point")), "ok");
    assert_eq!(recorder.ask(&format!("send {p}/cmd 1 2 3")), "ok");
    let deadline = Instant::now() + Duration::from_secs(5);
    let mut received = String::new();
    while Instant::now() < deadline {
        received = live_sub.ask(&format!("take {p}/cmd"));
        if received != "none" {
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(
        received, "got:1,2,3",
        "positive control: live recorder must deliver to live subscriber"
    );
    assert_eq!(recorder.ask("shutdown"), "ok");
    recorder.exit_without_destroying();

    let log_path = std::fs::read_dir(&logs.0)
        .expect("recording dir")
        .map(|e| e.expect("entry").path())
        .find(|path| path.to_string_lossy().ends_with(".rdl.mcap"))
        .expect("delivery log");
    let log2_path = logs.0.join("concurrent_copy.rdl.mcap");
    std::fs::copy(&log_path, &log2_path).expect("copy delivery log");
    let log1 = log_path.to_str().expect("utf-8").to_string();
    let log2 = log2_path.to_str().expect("utf-8").to_string();

    let mut replayed_1 = Child::spawn_in(
        &root,
        Some(&cfg_dir.0),
        "replayed_1",
        &[("CERULION_RMW_REPLAY", log1.as_str())],
    );
    let prefix_1 = replayed_1.ask("prefix");
    let slot_1 = resim_namespace_slot(&prefix_1)
        .unwrap_or_else(|| panic!("replayed_1 must run on a cer_resim_ prefix, got '{prefix_1}'"));
    assert_ne!(prefix_1, root.prefix);
    assert_eq!(
        std::path::Path::new(&replayed_1.ask("root_path")),
        std::path::Path::new(&root.root)
    );

    let mut replayed_2 = Child::spawn_in(
        &root,
        Some(&cfg_dir.0),
        "replayed_2",
        &[("CERULION_RMW_REPLAY", log2.as_str())],
    );
    let prefix_2 = replayed_2.ask("prefix");
    let slot_2 = resim_namespace_slot(&prefix_2)
        .unwrap_or_else(|| panic!("replayed_2 must run on a cer_resim_ prefix, got '{prefix_2}'"));
    assert_ne!(
        slot_1, slot_2,
        "concurrent replays must hold distinct private slots (both got {slot_1})"
    );

    assert_eq!(replayed_1.ask(&format!("pub {p}/cmd Point")), "ok");
    assert_eq!(replayed_1.ask(&format!("pub {p}/only_replay Point")), "ok");
    assert_eq!(replayed_2.ask(&format!("sub {p}/cmd Point")), "ok");

    for i in 0..5 {
        assert_eq!(
            replayed_1.ask(&format!("send {p}/cmd {} {} {}", i + 10, i + 20, i + 30)),
            "ok"
        );
    }

    assert_eq!(live_sub.ask(&format!("take {p}/cmd")), "none");
    assert_eq!(
        live_sub.ask(&format!("list {p}")),
        format!("{p}/cmd=rmw_gx/msg/Point")
    );
    assert_eq!(replayed_2.ask(&format!("take {p}/cmd")), "none");

    assert_eq!(replayed_1.ask("shutdown"), "ok");
    assert_eq!(replayed_2.ask("shutdown"), "ok");
    replayed_1.exit_without_destroying();
    replayed_2.exit_without_destroying();
}

#[test]
#[serial]
fn a_replayed_process_refuses_when_transport_is_already_on_shared_namespace() {
    let root = IsolatedRoot::mint("rgxr");
    let logs = ScratchDir::mint("rgxr_logs");
    let cfg_dir = ScratchDir::mint("rgxr_cfg");
    write_iox_config(&cfg_dir.0, &root);
    let logs_dir = logs.0.to_str().expect("utf-8 path").to_string();
    let p = prefix("r");

    let mut recorder = Child::spawn_with(
        &root,
        "recorder",
        &[("CERULION_RMW_DELIVERY_LOG", logs_dir.as_str())],
    );
    assert_eq!(recorder.ask(&format!("pub {p}/cmd Point")), "ok");
    assert_eq!(recorder.ask("shutdown"), "ok");
    recorder.exit_without_destroying();

    let log_path = std::fs::read_dir(&logs.0)
        .expect("recording dir")
        .map(|e| e.expect("entry").path())
        .find(|path| path.to_string_lossy().ends_with(".rdl.mcap"))
        .expect("delivery log");
    let log = log_path.to_str().expect("utf-8").to_string();

    let (reply, stderr_lines) = Child::spawn_expecting_init_reply(
        &root,
        Some(&cfg_dir.0),
        "refused_replay",
        &[
            ("CERULION_RMW_REPLAY", log.as_str()),
            (ENV_PREINIT_SHARED_TRANSPORT, "1"),
            (ENV_EXPECT_INIT_ERR, "1"),
        ],
    );
    assert_eq!(
        reply,
        format!("init_ret:{RMW_RET_ERROR}:transport_live:true"),
        "rmw_init must return RMW_RET_ERROR when transport is already on shared namespace"
    );
    let combined_stderr = stderr_lines.join("\n");
    assert!(
        combined_stderr.contains(&root.prefix)
            && combined_stderr.contains("private resim namespace"),
        "stderr must name the pre-existing namespace '{}' and refusal reason: {combined_stderr}",
        root.prefix
    );

    let verdict_path = format!("{log}.verdict.json");
    let verdict_raw =
        std::fs::read_to_string(&verdict_path).expect("verdict file written on refusal");
    let verdict: serde_json::Value =
        serde_json::from_str(&verdict_raw).expect("valid verdict JSON");
    assert_eq!(verdict["verdict"], "refused", "{verdict:#}");
    assert_eq!(verdict["refused_at"], "start", "{verdict:#}");
    let refused_msg = verdict["refused"].as_str().unwrap_or_default();
    assert!(
        refused_msg.contains(&root.prefix),
        "verdict refusal must name the pre-existing namespace '{}': {verdict:#}",
        root.prefix
    );
}

#[test]
#[serial]
fn a_replayed_process_refuses_cleanly_on_invalid_run_scope_before_transport_init() {
    let root = IsolatedRoot::mint("rgxscope");
    let logs = ScratchDir::mint("rgxscope_logs");
    let cfg_dir = ScratchDir::mint("rgxscope_cfg");
    write_iox_config(&cfg_dir.0, &root);
    let logs_dir = logs.0.to_str().expect("utf-8 path").to_string();
    let p = prefix("scope");

    let mut recorder = Child::spawn_with(
        &root,
        "recorder",
        &[("CERULION_RMW_DELIVERY_LOG", logs_dir.as_str())],
    );
    assert_eq!(recorder.ask(&format!("pub {p}/cmd Point")), "ok");
    assert_eq!(recorder.ask("shutdown"), "ok");
    recorder.exit_without_destroying();

    let log_path = std::fs::read_dir(&logs.0)
        .expect("recording dir")
        .map(|e| e.expect("entry").path())
        .find(|path| path.to_string_lossy().ends_with(".rdl.mcap"))
        .expect("delivery log");
    let log = log_path.to_str().expect("utf-8").to_string();
    let scope_env = cerulion_core::transport::egress_scope::RUN_SCOPE_ENV;

    let (reply, stderr_lines) = Child::spawn_expecting_init_reply(
        &root,
        Some(&cfg_dir.0),
        "bad_scope_replay",
        &[
            ("CERULION_RMW_REPLAY", log.as_str()),
            ("CERULION_NETWORK", ""),
            (scope_env, "not-valid-json"),
            (ENV_EXPECT_INIT_ERR, "1"),
        ],
    );
    assert_eq!(
        reply,
        format!("init_ret:{RMW_RET_ERROR}:transport_live:false"),
        "rmw_init must return RMW_RET_ERROR without initializing transport on invalid {scope_env}"
    );
    let combined_stderr = stderr_lines.join("\n");
    assert!(
        combined_stderr.contains(scope_env),
        "stderr must name {scope_env}: {combined_stderr}"
    );

    let verdict_path = format!("{log}.verdict.json");
    let verdict_raw =
        std::fs::read_to_string(&verdict_path).expect("verdict file written on refusal");
    let verdict: serde_json::Value =
        serde_json::from_str(&verdict_raw).expect("valid verdict JSON");
    assert_eq!(verdict["verdict"], "refused", "{verdict:#}");
    assert_eq!(verdict["refused_at"], "start", "{verdict:#}");
    let refused_msg = verdict["refused"].as_str().unwrap_or_default();
    assert!(
        refused_msg.contains(scope_env),
        "verdict must record the {scope_env} refusal instead of staying running: {verdict:#}"
    );
}

#[test]
#[serial]
fn remote_publisher_appearance_removal_and_repeated_lifecycle_wake_blocked_wait_set() {
    let root = IsolatedRoot::mint("rgxw1");
    let p = prefix("w1");

    // Startup order A: listener is already running and blocked in rmw_wait
    // BEFORE the remote publisher process even starts.
    let mut listener = Child::spawn(&root, "listener");
    assert_eq!(listener.ask("drain_graph_guard"), "fired");
    assert_eq!(listener.ask("drain_graph_guard"), "clear");

    // Item 2 (no publisher): waiting with no remote publisher times out cleanly.
    let idle = listener.ask("wait_graph_guard 150");
    assert!(
        idle.starts_with("timeout:"),
        "must not falsely wake with no remote publisher, got {idle}"
    );
    assert_eq!(listener.ask("watcher_wakes"), "0");

    // Start remote publisher process; listener is ALREADY blocked in rmw_wait.
    let mut publisher = Child::spawn(&root, "publisher");

    // Items 1 & 4 (appearance + removal + repeated create -> remove -> create -> remove).
    for cycle in 0..2 {
        assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
        assert_eq!(publisher.ask(&format!("pub {p}/chatter Point")), "ok");
        let woke_add = listener.ask("join_wait_graph_guard");
        assert!(
            woke_add.starts_with("woke:"),
            "cycle {cycle}: remote publisher appearance must wake blocked rmw_wait, got {woke_add}"
        );
        assert_eq!(
            listener.ask(&format!("list {p}")),
            format!("{p}/chatter=rmw_gx/msg/Point"),
            "cycle {cycle}: topic must be visible immediately after wake"
        );
        let expected_pub = format!(
            "rmw_gx/msg/Point={}",
            publisher.ask(&format!("gid {p}/chatter"))
        );
        assert_eq!(
            listener.ask(&format!("publishers {p}/chatter")),
            expected_pub,
            "cycle {cycle}: publisher marker must already be visible immediately after wake"
        );

        assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
        assert_eq!(publisher.ask(&format!("unpub {p}/chatter")), "ok");
        let woke_rm = listener.ask("join_wait_graph_guard");
        assert!(
            woke_rm.starts_with("woke:"),
            "cycle {cycle}: remote publisher removal must wake blocked rmw_wait, got {woke_rm}"
        );
        assert_eq!(
            listener.ask(&format!("list {p}")),
            "",
            "cycle {cycle}: topic must be gone immediately after removal wake"
        );
        assert_eq!(
            listener.ask(&format!("publishers {p}/chatter")),
            "",
            "cycle {cycle}: publisher marker must be gone immediately after removal wake"
        );
    }

    listener.exit_without_destroying();
    publisher.exit_without_destroying();
}

#[test]
#[serial]
fn remote_publisher_started_before_listener_and_removal_still_wakes() {
    let root = IsolatedRoot::mint("rgxw2");
    let p = prefix("w2");

    // Startup order B: remote publisher starts and creates its publisher BEFORE
    // the listener process starts.
    let mut publisher = Child::spawn(&root, "early_pub");
    assert_eq!(publisher.ask(&format!("pub {p}/early Point")), "ok");

    let mut listener = Child::spawn(&root, "late_listener");
    // Initial node-create guard fires; listing immediately sees the existing remote publisher.
    assert_eq!(listener.ask("drain_graph_guard"), "fired");
    assert_eq!(
        listener.ask(&format!("list {p}")),
        format!("{p}/early=rmw_gx/msg/Point")
    );

    // Subsequent removal of that remote publisher wakes an already-blocked wait set.
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(publisher.ask(&format!("unpub {p}/early")), "ok");
    let woke_rm = listener.ask("join_wait_graph_guard");
    assert!(
        woke_rm.starts_with("woke:"),
        "removal of pre-existing remote publisher must wake blocked rmw_wait, got {woke_rm}"
    );
    assert_eq!(listener.ask(&format!("list {p}")), "");

    listener.exit_without_destroying();
    publisher.exit_without_destroying();
}

#[test]
#[serial]
fn steady_state_and_rapid_remote_churn_do_not_cause_wake_storms() {
    let root = IsolatedRoot::mint("rgxw3");
    let p = prefix("w3");

    let mut listener = Child::spawn(&root, "listener");
    assert_eq!(listener.ask("drain_graph_guard"), "fired");
    let mut publisher = Child::spawn(&root, "publisher");

    // Create one steady publisher and consume its appearance wake.
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(publisher.ask(&format!("pub {p}/steady Point")), "ok");
    let woke = listener.ask("join_wait_graph_guard");
    assert!(woke.starts_with("woke:"), "got {woke}");
    let _ = listener.ask("drain_graph_guard");

    // Steady state: multiple topic listings (gather doorbell rings) + waiting
    // past the 500ms republish interval must NOT wake the graph guard.
    let wakes_before_steady: u64 = listener.ask("watcher_wakes").parse().expect("wakes");
    for _ in 0..3 {
        assert_eq!(
            listener.ask(&format!("list {p}")),
            format!("{p}/steady=rmw_gx/msg/Point")
        );
    }
    let steady_wait = listener.ask("wait_graph_guard 650");
    assert!(
        steady_wait.starts_with("timeout:"),
        "steady-state republish/gathers must not wake graph guard, got {steady_wait}"
    );
    let wakes_after_steady: u64 = listener.ask("watcher_wakes").parse().expect("wakes");
    assert_eq!(wakes_after_steady, wakes_before_steady);

    // Rapid burst: 20 creates + 20 destroys (40 transitions) must coalesce cleanly
    // with bounded wakes and zero lingering wake storm.
    assert_eq!(publisher.ask(&format!("burst_pub {p}/burst 20")), "ok");
    // The wakes land when the listener's watcher thread has seen the burst, so wait
    // for the first one and then for the count to stop moving (two samples 100 ms
    // apart agree), instead of assuming a fixed pause was long enough. A storm
    // never stops moving, or passes 40, and fails either way.
    let burst_deadline = Instant::now() + Duration::from_secs(30);
    let mut wakes_after_burst: u64 = listener.ask("watcher_wakes").parse().expect("wakes");
    loop {
        if wakes_after_burst > wakes_after_steady {
            std::thread::sleep(Duration::from_millis(100));
            let again: u64 = listener.ask("watcher_wakes").parse().expect("wakes");
            if again == wakes_after_burst {
                break;
            }
            wakes_after_burst = again;
        } else {
            std::thread::sleep(Duration::from_millis(10));
            wakes_after_burst = listener.ask("watcher_wakes").parse().expect("wakes");
        }
        assert!(
            Instant::now() < burst_deadline,
            "the burst's wakes never arrived or never settled (got {wakes_after_burst} after \
             {wakes_after_steady} while steady)"
        );
    }
    let burst_delta = wakes_after_burst - wakes_after_steady;
    assert!(
        (1..=40).contains(&burst_delta),
        "burst wakes must be bounded (got {burst_delta})"
    );
    let _ = listener.ask("drain_graph_guard");
    let post_burst = listener.ask("wait_graph_guard 150");
    assert!(
        post_burst.starts_with("timeout:"),
        "must not continue waking after burst settles, got {post_burst}"
    );

    listener.exit_without_destroying();
    publisher.exit_without_destroying();
}

#[test]
#[serial]
fn local_endpoint_create_and_destroy_wake_graph_guard_without_self_echo() {
    let root = IsolatedRoot::mint("rgxw4");
    let p = prefix("w4");

    let mut local = Child::spawn(&root, "local");
    assert_eq!(local.ask("drain_graph_guard"), "fired");
    assert_eq!(local.ask("drain_graph_guard"), "clear");

    assert_eq!(local.ask(&format!("pub {p}/local Point")), "ok");
    assert_eq!(local.ask("drain_graph_guard"), "fired");
    let after_pub = local.ask("wait_graph_guard 120");
    assert!(
        after_pub.starts_with("timeout:"),
        "local create must not trigger a delayed self-echo wake, got {after_pub}"
    );

    assert_eq!(local.ask(&format!("unpub {p}/local")), "ok");
    assert_eq!(local.ask("drain_graph_guard"), "fired");
    let after_unpub = local.ask("wait_graph_guard 120");
    assert!(
        after_unpub.starts_with("timeout:"),
        "local destroy must not trigger a delayed self-echo wake, got {after_unpub}"
    );
    assert_eq!(local.ask("watcher_wakes"), "0");

    local.exit_without_destroying();
}

#[test]
#[serial]
fn replay_mode_is_isolated_from_live_remote_graph_transitions() {
    let root = IsolatedRoot::mint("rgxw5");
    let logs = ScratchDir::mint("rgxw5_logs");
    let cfg_dir = ScratchDir::mint("rgxw5_cfg");
    write_iox_config(&cfg_dir.0, &root);
    let logs_dir = logs.0.to_str().expect("utf-8 path").to_string();
    let p = prefix("w5");

    // Record a minimal delivery log so the replayed child can boot in Replay mode.
    let mut recorder = Child::spawn_with(
        &root,
        "recorder",
        &[("CERULION_RMW_DELIVERY_LOG", logs_dir.as_str())],
    );
    assert_eq!(recorder.ask(&format!("pub {p}/rec Point")), "ok");
    assert_eq!(recorder.ask("shutdown"), "ok");
    recorder.exit_without_destroying();

    let log_path = std::fs::read_dir(&logs.0)
        .expect("recording dir")
        .map(|e| e.expect("entry").path())
        .find(|path| path.to_string_lossy().ends_with(".rdl.mcap"))
        .expect("delivery log");
    let log = log_path.to_str().expect("utf-8").to_string();

    let mut replayed = Child::spawn_in(
        &root,
        Some(&cfg_dir.0),
        "replayed",
        &[("CERULION_RMW_REPLAY", log.as_str())],
    );
    // Replay mode must never start the cross-process graph change watcher.
    assert_eq!(replayed.ask("watcher_wakes"), "none");
    assert_eq!(replayed.ask("clear_guard_flag"), "ok");
    assert_eq!(replayed.ask("guard_triggered"), "false");

    // Live remote publisher transitions on the shared root must NOT wake the replayed node.
    let mut live_pub = Child::spawn(&root, "live_pub");
    assert_eq!(live_pub.ask(&format!("pub {p}/live Point")), "ok");
    assert_eq!(live_pub.ask(&format!("unpub {p}/live")), "ok");
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(
        replayed.ask("guard_triggered"),
        "false",
        "replayed node's graph_guard_condition must stay isolated from live remote transitions"
    );

    assert_eq!(replayed.ask("shutdown"), "ok");
    replayed.exit_without_destroying();
    live_pub.exit_without_destroying();
}

#[test]
#[serial]
fn remote_publisher_orderly_shutdown_and_abrupt_exit_both_wake_blocked_wait_set() {
    let root = IsolatedRoot::mint("rgxw6");
    let p = prefix("w6");

    let mut listener = Child::spawn(&root, "listener");
    assert_eq!(listener.ask("drain_graph_guard"), "fired");

    // 1. Orderly rmw_shutdown with a live publisher (never explicitly destroyed).
    let mut pub_shutdown = Child::spawn(&root, "pub_shutdown");
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(pub_shutdown.ask(&format!("pub {p}/orderly Point")), "ok");
    let woke_add = listener.ask("join_wait_graph_guard");
    assert!(woke_add.starts_with("woke:"), "got {woke_add}");
    assert_eq!(
        listener.ask(&format!("list {p}")),
        format!("{p}/orderly=rmw_gx/msg/Point")
    );

    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(pub_shutdown.ask("shutdown"), "ok");
    let woke_shutdown = listener.ask("join_wait_graph_guard");
    assert!(
        woke_shutdown.starts_with("woke:"),
        "orderly rmw_shutdown must wake blocked wait set, got {woke_shutdown}"
    );
    assert_eq!(listener.ask(&format!("list {p}")), "");
    pub_shutdown.exit_without_destroying();

    // 2. Abrupt process::exit(0) with a live publisher (bypasses rmw_shutdown
    //    and rmw_destroy_publisher completely).
    let mut pub_abrupt = Child::spawn(&root, "pub_abrupt");
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(pub_abrupt.ask(&format!("pub {p}/abrupt Point")), "ok");
    let woke_add2 = listener.ask("join_wait_graph_guard");
    assert!(woke_add2.starts_with("woke:"), "got {woke_add2}");
    assert_eq!(
        listener.ask(&format!("list {p}")),
        format!("{p}/abrupt=rmw_gx/msg/Point")
    );

    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    pub_abrupt.exit_without_destroying();
    let woke_exit = listener.ask("join_wait_graph_guard");
    assert!(
        woke_exit.starts_with("woke:"),
        "abrupt publisher process exit must wake blocked wait set, got {woke_exit}"
    );
    assert_eq!(listener.ask(&format!("list {p}")), "");

    listener.exit_without_destroying();
}

#[test]
#[serial]
fn shutdown_reinit_race_and_stale_destroy_preserve_new_context_topics() {
    let root = IsolatedRoot::mint("rgxw7");
    let p = prefix("w7");

    let mut listener = Child::spawn(&root, "listener");
    assert_eq!(listener.ask("drain_graph_guard"), "fired");

    // 1. Stale endpoint destroy after shutdown + re-init must not delete the
    //    new context's registration for the same (topic, type).
    let mut publisher = Child::spawn(&root, "publisher");
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(publisher.ask(&format!("pub {p}/reinit Point")), "ok");
    let woke_add = listener.ask("join_wait_graph_guard");
    assert!(woke_add.starts_with("woke:"), "got {woke_add}");
    assert_eq!(
        listener.ask(&format!("list {p}")),
        format!("{p}/reinit=rmw_gx/msg/Point")
    );

    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(publisher.ask("shutdown"), "ok");
    let woke_shut = listener.ask("join_wait_graph_guard");
    assert!(woke_shut.starts_with("woke:"), "got {woke_shut}");
    assert_eq!(listener.ask(&format!("list {p}")), "");

    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(
        publisher.ask(&format!("reinit_pub_then_destroy_stale {p}/reinit Point")),
        "ok"
    );
    let woke_reinit = listener.ask("join_wait_graph_guard");
    assert!(woke_reinit.starts_with("woke:"), "got {woke_reinit}");
    assert_eq!(
        listener.ask(&format!("list {p}")),
        format!("{p}/reinit=rmw_gx/msg/Point"),
        "destroying stale handle from shut-down context must not hide new context's topic"
    );

    // 2. Concurrent rmw_shutdown racing rmw_init + rmw_create_publisher across
    //    repeated rounds must never retire the newly-registered live topic.
    assert_eq!(
        publisher.ask(&format!("race_shutdown_and_reinit {p}/reinit Point 10")),
        "ok"
    );
    assert_eq!(
        listener.ask(&format!("list {p}")),
        format!("{p}/reinit=rmw_gx/msg/Point"),
        "racing shutdown must never hide a topic created on a concurrently initialized context"
    );

    listener.exit_without_destroying();
    publisher.exit_without_destroying();
}

#[test]
#[serial]
fn panic_after_snapshot_publish_still_preserves_epoch_for_destroy_removal() {
    let root = IsolatedRoot::mint("rgxw8");
    let p = prefix("w8");

    // Pre-create an incompatible change service BEFORE any RMW node opens the
    // normal change service, so `notify_change` emits a warning AFTER
    // `state.publish()` has already published the snapshot.
    let holder = Child::spawn_with(&root, "holder", &[(ENV_HOLD_BAD_CHANGE_BEFORE_NODE, "1")]);

    let mut listener = Child::spawn(&root, "listener");
    let mut publisher = Child::spawn_with(
        &root,
        "panicking_pub",
        &[(ENV_PANIC_ON_CORE_GRAPH_WARN, "1")],
    );
    assert_eq!(publisher.ask("core_warn_panics"), "0");

    // `rmw_create_publisher` succeeds despite the host subscriber panicking
    // inside `notify_change` after the snapshot was published.
    assert_eq!(publisher.ask(&format!("pub {p}/panic_rm Point")), "ok");
    let panics: usize = publisher
        .ask("core_warn_panics")
        .parse()
        .expect("panic count");
    assert!(
        panics >= 1,
        "expected injected panic on rmw_graph_registry warn during pub, got {panics}"
    );
    assert_eq!(
        listener.ask(&format!("list {p}")),
        format!("{p}/panic_rm=rmw_gx/msg/Point")
    );

    // Destroying the publisher MUST still remove the topic from remote lists
    // (the saved epoch was recorded before the panic, not left at 0).
    assert_eq!(publisher.ask(&format!("unpub {p}/panic_rm")), "ok");
    assert_eq!(
        listener.ask(&format!("list {p}")),
        "",
        "destroyed topic must be removed even when add panicked after snapshot publish"
    );

    holder.exit_without_destroying();
    listener.exit_without_destroying();
    publisher.exit_without_destroying();
}

#[test]
#[serial]
fn orderly_shutdown_clears_remote_publisher_queries_and_reinit_restores_them() {
    let root = IsolatedRoot::mint("rgxw9");
    let p = prefix("w9");
    let topic = format!("{p}/shut_pub");

    let mut listener = Child::spawn(&root, "listener");
    assert_eq!(listener.ask("drain_graph_guard"), "fired");

    let mut publisher = Child::spawn(&root, "publisher");
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(publisher.ask(&format!("pub {topic} Point")), "ok");
    let woke_add = listener.ask("join_wait_graph_guard");
    assert!(woke_add.starts_with("woke:"), "got {woke_add}");
    let gid1 = format!(
        "rmw_gx/msg/Point={}",
        publisher.ask(&format!("gid {topic}"))
    );
    assert_eq!(listener.ask(&format!("publishers {topic}")), gid1);

    // Final rmw_shutdown with the publisher still undestroyed: both
    // rmw_count_publishers and rmw_get_publishers_info_by_topic (checked inside
    // `publishers`) must report zero immediately after the shutdown wake.
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(publisher.ask("shutdown"), "ok");
    let woke_shut = listener.ask("join_wait_graph_guard");
    assert!(
        woke_shut.starts_with("woke:"),
        "orderly shutdown must wake blocked wait set, got {woke_shut}"
    );
    assert_eq!(listener.ask(&format!("list {p}")), "");
    assert_eq!(
        listener.ask(&format!("publishers {topic}")),
        "",
        "remote publisher count and info must be empty after final rmw_shutdown"
    );

    // Re-init + new publisher on the same topic restores remote publisher
    // visibility, and destroying the stale handle does not remove it.
    assert_eq!(listener.ask("start_wait_graph_guard 5000"), "waiting");
    assert_eq!(
        publisher.ask(&format!("reinit_pub_then_destroy_stale {topic} Point")),
        "ok"
    );
    let woke_reinit = listener.ask("join_wait_graph_guard");
    assert!(
        woke_reinit.starts_with("woke:"),
        "re-init publisher must wake blocked wait set, got {woke_reinit}"
    );
    let gid2 = format!(
        "rmw_gx/msg/Point={}",
        publisher.ask(&format!("gid {topic}"))
    );
    assert_ne!(gid1, gid2);
    assert_eq!(
        listener.ask(&format!("publishers {topic}")),
        gid2,
        "new publisher created after rmw_init must be visible to remote queries"
    );

    listener.exit_without_destroying();
    publisher.exit_without_destroying();
}
