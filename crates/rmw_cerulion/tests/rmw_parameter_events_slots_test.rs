// SPDX-License-Identifier: AGPL-3.0-only
//! Behavioural tests for ROS 2 system topic subscriber slots
//! (/parameter_events, /rosout, /bond, lifecycle transition events) and
//! rmw error-state reporting on publisher and subscription creation failures.

#![cfg(unix)]

use std::collections::BTreeSet;
use std::ffi::CString;
use std::io::{BufRead, BufReader, Write};
use std::os::raw::{c_char, c_void};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

use cerulion_core::testing::{IsolatedRoot, CHILD_IOX2_PREFIX_ENV, CHILD_IOX2_ROOT_ENV};
use cerulion_core::transport::{TransportConfig, TransportManager};
use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::type_bridge::ros_type;
use rmw_cerulion::*;
use serial_test::serial;

const ENV_CHILD: &str = "CER_RMW_PARAM_EVENTS_CHILD";
const ENV_TOPIC: &str = "CER_RMW_PARAM_EVENTS_TOPIC";
const ENV_START_IDX: &str = "CER_RMW_PARAM_EVENTS_START_IDX";
const ENV_NODE_COUNT: &str = "CER_RMW_PARAM_EVENTS_NODE_COUNT";
const ENV_ORDER: &str = "CER_RMW_PARAM_EVENTS_ORDER";
const ENV_TOTAL_NODES: &str = "CER_RMW_PARAM_EVENTS_TOTAL_NODES";
const CHILD_TEST: &str = "parameter_events_xproc_child";
const REPLY_PREFIX: &str = "PE_CHILD_REPLY:";

extern "C" {
    fn malloc(size: usize) -> *mut c_void;
    fn free(ptr: *mut c_void);
}

#[repr(C)]
struct CRosString {
    data: *mut u8,
    size: usize,
    capacity: usize,
}

impl CRosString {
    unsafe fn empty() -> Self {
        let ptr = malloc(1) as *mut u8;
        assert!(!ptr.is_null(), "malloc failed");
        *ptr = 0;
        Self {
            data: ptr,
            size: 0,
            capacity: 1,
        }
    }

    unsafe fn from_str(s: &str) -> Self {
        let bytes = s.as_bytes();
        let ptr = malloc(bytes.len() + 1) as *mut u8;
        assert!(!ptr.is_null(), "malloc failed");
        std::ptr::copy_nonoverlapping(bytes.as_ptr(), ptr, bytes.len());
        *ptr.add(bytes.len()) = 0;
        Self {
            data: ptr,
            size: bytes.len(),
            capacity: bytes.len() + 1,
        }
    }

    unsafe fn as_str(&self) -> String {
        if self.data.is_null() || self.size == 0 {
            return String::new();
        }
        let slice = std::slice::from_raw_parts(self.data, self.size);
        String::from_utf8_lossy(slice).into_owned()
    }
}

impl Drop for CRosString {
    fn drop(&mut self) {
        if !self.data.is_null() {
            unsafe { free(self.data as *mut c_void) };
            self.data = std::ptr::null_mut();
        }
    }
}

#[repr(C)]
struct CParameterEvent {
    sec: i32,
    nanosec: u32,
    node: CRosString,
}

#[repr(C)]
struct CLog {
    level: u8,
    name: CRosString,
}

#[repr(C)]
struct CBondStatus {
    active: u8,
    id: CRosString,
}

#[repr(C)]
struct CTransitionEvent {
    timestamp: u64,
    label: CRosString,
}

fn cstr(s: &str) -> *const c_char {
    CString::new(s).expect("cstr").into_raw()
}

fn member(
    name: &str,
    type_id: u8,
    offset: usize,
) -> ffi::rosidl_typesupport_introspection_c__MessageMember {
    ffi::rosidl_typesupport_introspection_c__MessageMember {
        name_: cstr(name),
        type_id_: type_id,
        offset_: offset as u32,
        ..Default::default()
    }
}

fn make_message_ts(
    namespace: &str,
    name: &str,
    size_of: usize,
    members: Vec<ffi::rosidl_typesupport_introspection_c__MessageMember>,
) -> *const ffi::rosidl_message_type_support_t {
    let members = Box::leak(members.into_boxed_slice());
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr(namespace),
            message_name_: cstr(name),
            member_count_: members.len() as u32,
            size_of_: size_of,
            members_: members.as_ptr(),
            ..Default::default()
        },
    ));
    let ts = ffi::rosidl_message_type_support_t {
        typesupport_identifier: cstr("rosidl_typesupport_introspection_c"),
        data: mm as *const _ as *const c_void,
        ..Default::default()
    };
    Box::leak(Box::new(ts))
}

fn parameter_event_ts() -> *const ffi::rosidl_message_type_support_t {
    make_message_ts(
        "rcl_interfaces__msg",
        "ParameterEvent",
        std::mem::size_of::<CParameterEvent>(),
        vec![
            member(
                "sec",
                ros_type::INT32,
                std::mem::offset_of!(CParameterEvent, sec),
            ),
            member(
                "nanosec",
                ros_type::UINT32,
                std::mem::offset_of!(CParameterEvent, nanosec),
            ),
            member(
                "node",
                ros_type::STRING,
                std::mem::offset_of!(CParameterEvent, node),
            ),
        ],
    )
}

fn log_ts() -> *const ffi::rosidl_message_type_support_t {
    make_message_ts(
        "rcl_interfaces__msg",
        "Log",
        std::mem::size_of::<CLog>(),
        vec![
            member("level", ros_type::UINT8, std::mem::offset_of!(CLog, level)),
            member("name", ros_type::STRING, std::mem::offset_of!(CLog, name)),
        ],
    )
}

fn bond_status_ts() -> *const ffi::rosidl_message_type_support_t {
    make_message_ts(
        "bond__msg",
        "Status",
        std::mem::size_of::<CBondStatus>(),
        vec![
            member(
                "active",
                ros_type::BOOLEAN,
                std::mem::offset_of!(CBondStatus, active),
            ),
            member(
                "id",
                ros_type::STRING,
                std::mem::offset_of!(CBondStatus, id),
            ),
        ],
    )
}

fn transition_event_ts() -> *const ffi::rosidl_message_type_support_t {
    make_message_ts(
        "lifecycle_msgs__msg",
        "TransitionEvent",
        std::mem::size_of::<CTransitionEvent>(),
        vec![
            member(
                "timestamp",
                ros_type::UINT64,
                std::mem::offset_of!(CTransitionEvent, timestamp),
            ),
            member(
                "label",
                ros_type::STRING,
                std::mem::offset_of!(CTransitionEvent, label),
            ),
        ],
    )
}

static UNIQUE: AtomicU64 = AtomicU64::new(0);

fn unique_suffix() -> u64 {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::SystemTime::UNIX_EPOCH)
        .expect("clock")
        .as_nanos() as u64;
    nanos ^ UNIQUE.fetch_add(1, Ordering::Relaxed)
}

unsafe fn default_qos() -> ffi::rmw_qos_profile_t {
    let mut qos: ffi::rmw_qos_profile_t = std::mem::zeroed();
    qos.history = ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    qos.depth = 16;
    qos.reliability = ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    qos.durability = ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE;
    qos
}

unsafe fn init_context() -> *mut ffi::rmw_context_t {
    let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
    let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
    assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
    let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
    assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
    Box::leak(options);
    context
}

unsafe fn setup_node(name: &str) -> (*mut ffi::rmw_context_t, *mut ffi::rmw_node_t) {
    let context = init_context();
    let node = rmw_create_node(context, cstr(name), cstr("/"));
    assert!(!node.is_null(), "node creation failed");
    (context, node)
}

struct ChildWorker {
    name: String,
    process: Child,
    stdin: Option<ChildStdin>,
    replies: Receiver<String>,
}

impl ChildWorker {
    fn spawn(
        root: &IsolatedRoot,
        name: String,
        topic: &str,
        start_idx: usize,
        node_count: usize,
        total_nodes: usize,
        order: &str,
    ) -> Self {
        let exe = std::env::current_exe().expect("current_exe");
        let mut command = Command::new(exe);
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
            .env(ENV_TOPIC, topic)
            .env(ENV_START_IDX, start_idx.to_string())
            .env(ENV_NODE_COUNT, node_count.to_string())
            .env(ENV_TOTAL_NODES, total_nodes.to_string())
            .env(ENV_ORDER, order)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());

        let mut process = command.spawn().expect("spawn child");
        let stdin = process.stdin.take();
        let stdout = process.stdout.take().expect("child stdout");
        let stderr = process.stderr.take().expect("child stderr");
        let (tx, replies) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines() {
                let Ok(line) = line else { break };
                if let Some(at) = line.find(REPLY_PREFIX) {
                    let _ = tx.send(line[at + REPLY_PREFIX.len()..].to_string());
                }
            }
        });
        std::thread::spawn(move || {
            for line in BufReader::new(stderr).lines() {
                let Ok(line) = line else { break };
                eprintln!("[child stderr] {line}");
            }
        });
        Self {
            name,
            process,
            stdin,
            replies,
        }
    }

    fn send(&mut self, cmd: &str) {
        let stdin = self.stdin.as_mut().expect("child stdin open");
        writeln!(stdin, "{cmd}").expect("write child command");
        stdin.flush().expect("flush child command");
    }

    fn recv(&self, timeout: Duration) -> String {
        match self.replies.recv_timeout(timeout) {
            Ok(line) => line,
            Err(RecvTimeoutError::Timeout) => {
                panic!("child {} timed out after {:?}", self.name, timeout)
            }
            Err(RecvTimeoutError::Disconnected) => {
                panic!("child {} exited before replying", self.name)
            }
        }
    }

    fn finish(mut self, timeout: Duration) {
        self.stdin.take();
        let deadline = Instant::now() + timeout;
        loop {
            if let Some(status) = self.process.try_wait().expect("try_wait child") {
                assert!(status.success(), "child {} exited with {status}", self.name);
                return;
            }
            assert!(
                Instant::now() < deadline,
                "child {} did not exit within {:?}",
                self.name,
                timeout
            );
            std::thread::sleep(Duration::from_millis(20));
        }
    }
}

impl Drop for ChildWorker {
    fn drop(&mut self) {
        if self.process.try_wait().ok().flatten().is_none() {
            let _ = self.process.kill();
            let _ = self.process.wait();
        }
    }
}

#[test]
#[ignore = "subprocess helper invoked by twenty_nodes_across_four_processes_exchange_parameter_events_in_both_start_orders"]
fn parameter_events_xproc_child() {
    if std::env::var(ENV_CHILD).as_deref() != Ok("1") {
        return;
    }
    let topic_str = std::env::var(ENV_TOPIC).expect("topic env");
    let start_idx: usize = std::env::var(ENV_START_IDX)
        .expect("start_idx env")
        .parse()
        .expect("start_idx usize");
    let node_count: usize = std::env::var(ENV_NODE_COUNT)
        .expect("node_count env")
        .parse()
        .expect("node_count usize");
    let total_nodes: usize = std::env::var(ENV_TOTAL_NODES)
        .expect("total_nodes env")
        .parse()
        .expect("total_nodes usize");
    let order = std::env::var(ENV_ORDER).expect("order env");

    let stdin = std::io::stdin();
    let mut lines = stdin.lock().lines();
    let mut wait_cmd = |expected: &str| {
        let got = lines
            .next()
            .expect("parent closed stdin early")
            .expect("read stdin line");
        assert_eq!(got.trim(), expected, "unexpected parent command");
    };

    // The parent passes its isolated iceoryx2 root in the environment; join it
    // before rmw_init, which otherwise opens the default namespace.
    let config = cerulion_core::testing::child_iceoryx_config().expect("isolated root");
    TransportManager::init_with_config(
        TransportConfig {
            node_name: format!("rmw_cerulion_{}", std::process::id()),
            ..Default::default()
        },
        config,
    )
    .expect("child transport on the isolated root");

    unsafe {
        let context = init_context();
        let ts = parameter_event_ts();
        let topic = CString::new(topic_str.clone()).expect("topic cstr");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();

        let mut nodes = Vec::with_capacity(node_count);
        for offset in 0..node_count {
            let name = format!("pe_node_{:02}", start_idx + offset);
            let node = rmw_create_node(context, cstr(&name), cstr("/"));
            assert!(!node.is_null(), "failed to create node {name}");
            nodes.push(node);
        }

        let mut pubs = Vec::with_capacity(node_count);
        let mut subs = Vec::with_capacity(node_count);

        if order == "pub_first_leader" {
            for (offset, &node) in nodes.iter().enumerate() {
                let p = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
                assert!(
                    !p.is_null(),
                    "leader publisher {} failed: {:?}",
                    start_idx + offset,
                    ffi::last_rcl_error_text()
                );
                pubs.push(p);
            }
            println!("{REPLY_PREFIX}LEADER_CREATED");
            wait_cmd("ATTACH_REST");
            for (offset, &node) in nodes.iter().enumerate() {
                let s = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
                assert!(
                    !s.is_null(),
                    "leader subscription {} failed: {:?}",
                    start_idx + offset,
                    ffi::last_rcl_error_text()
                );
                subs.push(s);
            }
        } else if order == "sub_first_leader" {
            for (offset, &node) in nodes.iter().enumerate() {
                let s = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
                assert!(
                    !s.is_null(),
                    "leader subscription {} failed: {:?}",
                    start_idx + offset,
                    ffi::last_rcl_error_text()
                );
                subs.push(s);
            }
            println!("{REPLY_PREFIX}LEADER_CREATED");
            wait_cmd("ATTACH_REST");
            for (offset, &node) in nodes.iter().enumerate() {
                let p = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
                assert!(
                    !p.is_null(),
                    "leader publisher {} failed: {:?}",
                    start_idx + offset,
                    ffi::last_rcl_error_text()
                );
                pubs.push(p);
            }
        } else {
            for (offset, &node) in nodes.iter().enumerate() {
                let s = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
                assert!(
                    !s.is_null(),
                    "follower subscription {} failed: {:?}",
                    start_idx + offset,
                    ffi::last_rcl_error_text()
                );
                subs.push(s);
                let p = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
                assert!(
                    !p.is_null(),
                    "follower publisher {} failed: {:?}",
                    start_idx + offset,
                    ffi::last_rcl_error_text()
                );
                pubs.push(p);
            }
        }

        println!("{REPLY_PREFIX}READY");
        wait_cmd("PUBLISH");

        let mut seen: Vec<BTreeSet<String>> = vec![BTreeSet::new(); node_count];
        let deadline = Instant::now() + Duration::from_secs(10);
        let mut next_pub = Instant::now();

        while Instant::now() < deadline {
            if Instant::now() >= next_pub {
                for (offset, &p) in pubs.iter().enumerate() {
                    let label = format!("node-{:02}", start_idx + offset);
                    let msg = CParameterEvent {
                        sec: (start_idx + offset) as i32,
                        nanosec: 1,
                        node: CRosString::from_str(&label),
                    };
                    let ret = rmw_publish(
                        p,
                        &msg as *const CParameterEvent as *const c_void,
                        std::ptr::null_mut(),
                    );
                    assert_eq!(ret, RMW_RET_OK, "publish failed for {label}");
                }
                next_pub = Instant::now() + Duration::from_millis(150);
            }

            let mut progressed = false;
            for (offset, &s) in subs.iter().enumerate() {
                loop {
                    let mut msg = CParameterEvent {
                        sec: 0,
                        nanosec: 0,
                        node: CRosString::empty(),
                    };
                    let mut taken = false;
                    let ret = rmw_take(
                        s,
                        &mut msg as *mut CParameterEvent as *mut c_void,
                        &mut taken,
                        std::ptr::null_mut(),
                    );
                    assert_eq!(ret, RMW_RET_OK, "rmw_take failed");
                    if !taken {
                        break;
                    }
                    progressed = true;
                    seen[offset].insert(msg.node.as_str());
                }
            }

            if seen.iter().all(|set| set.len() == total_nodes) {
                break;
            }
            if !progressed {
                std::thread::sleep(Duration::from_millis(15));
            }
        }

        for (offset, set) in seen.iter().enumerate() {
            assert_eq!(
                set.len(),
                total_nodes,
                "node {:02} saw {} of {} publishers: {:?}",
                start_idx + offset,
                set.len(),
                total_nodes,
                set
            );
        }

        println!("{REPLY_PREFIX}DONE:{total_nodes}");
        wait_cmd("SHUTDOWN");

        for (node, (p, s)) in nodes.into_iter().zip(pubs.into_iter().zip(subs)) {
            assert_eq!(rmw_destroy_subscription(node, s), RMW_RET_OK);
            assert_eq!(rmw_destroy_publisher(node, p), RMW_RET_OK);
            assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
        }
    }
}

fn run_twenty_node_xproc(leader_order: &str) {
    const PROCESS_COUNT: usize = 4;
    const NODES_PER_PROCESS: usize = 5;
    const TOTAL_NODES: usize = PROCESS_COUNT * NODES_PER_PROCESS;

    let root = IsolatedRoot::mint("rpe20");
    let topic = format!("/rmw_pe/{}/parameter_events", unique_suffix());

    let mut children = Vec::with_capacity(PROCESS_COUNT);
    let leader = ChildWorker::spawn(
        &root,
        format!("{leader_order}_proc_0"),
        &topic,
        0,
        NODES_PER_PROCESS,
        TOTAL_NODES,
        leader_order,
    );
    assert_eq!(
        leader.recv(Duration::from_secs(10)),
        "LEADER_CREATED",
        "leader did not create the topic"
    );
    children.push(leader);

    for proc_idx in 1..PROCESS_COUNT {
        children.push(ChildWorker::spawn(
            &root,
            format!("{leader_order}_proc_{proc_idx}"),
            &topic,
            proc_idx * NODES_PER_PROCESS,
            NODES_PER_PROCESS,
            TOTAL_NODES,
            "follower",
        ));
    }

    children[0].send("ATTACH_REST");
    for child in &children {
        assert_eq!(
            child.recv(Duration::from_secs(10)),
            "READY",
            "child {} did not reach READY",
            child.name
        );
    }

    for child in &mut children {
        child.send("PUBLISH");
    }
    let expected = format!("DONE:{TOTAL_NODES}");
    for child in &children {
        assert_eq!(
            child.recv(Duration::from_secs(15)),
            expected,
            "child {} did not receive events from all {TOTAL_NODES} nodes",
            child.name
        );
    }

    for child in &mut children {
        child.send("SHUTDOWN");
    }
    for child in children {
        child.finish(Duration::from_secs(10));
    }
}

#[test]
#[serial]
fn twenty_nodes_across_four_processes_exchange_parameter_events_in_both_start_orders() {
    run_twenty_node_xproc("pub_first_leader");
    run_twenty_node_xproc("sub_first_leader");
}

#[test]
#[serial]
fn thirty_third_parameter_event_subscriber_fails_with_topic_and_limit_in_rmw_error() {
    unsafe {
        let suffix = unique_suffix();
        let (_, node) = setup_node(&format!("pe_sub33_{suffix}"));
        let ts = parameter_event_ts();
        let topic_str = format!("/rmw_pe/sub33_{suffix}/parameter_events");
        let topic = CString::new(topic_str.clone()).expect("topic");
        let qos = default_qos();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();

        let mut subs = Vec::with_capacity(32);
        for idx in 0..32 {
            let s = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
            assert!(
                !s.is_null(),
                "subscriber {idx} of 32 must succeed, got error: {:?}",
                ffi::last_rcl_error_text()
            );
            subs.push(s);
        }

        let asks_before = ffi::rcl_error_asks();
        let extra = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(extra.is_null(), "33rd subscriber must be refused");
        assert_eq!(
            ffi::rcl_error_asks(),
            asks_before + 1,
            "failed rmw_create_subscription must set rmw error state exactly once"
        );
        let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
        assert!(
            err.contains(&topic_str),
            "error must name the topic {topic_str}, got: {err}"
        );
        assert!(
            err.contains("32"),
            "error must name the 32-slot limit, got: {err}"
        );

        for s in subs {
            assert_eq!(rmw_destroy_subscription(node, s), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[serial]
fn thirty_third_parameter_event_publisher_fails_with_topic_and_limit_in_rmw_error() {
    unsafe {
        let suffix = unique_suffix();
        let (_, node) = setup_node(&format!("pe_pub33_{suffix}"));
        let ts = parameter_event_ts();
        let topic_str = format!("/rmw_pe/pub33_{suffix}/parameter_events");
        let topic = CString::new(topic_str.clone()).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();

        let mut pubs = Vec::with_capacity(32);
        for idx in 0..32 {
            let p = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
            assert!(
                !p.is_null(),
                "publisher {idx} of 32 must succeed, got error: {:?}",
                ffi::last_rcl_error_text()
            );
            pubs.push(p);
        }

        let asks_before = ffi::rcl_error_asks();
        let extra = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(extra.is_null(), "33rd publisher must be refused");
        assert_eq!(
            ffi::rcl_error_asks(),
            asks_before + 1,
            "failed rmw_create_publisher must set rmw error state exactly once"
        );
        let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
        assert!(
            err.contains(&topic_str),
            "error must name the topic {topic_str}, got: {err}"
        );
        assert!(
            err.contains("32"),
            "error must name the 32-slot limit, got: {err}"
        );

        for p in pubs {
            assert_eq!(rmw_destroy_publisher(node, p), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

fn twelve_subscribers_on(
    label: &str,
    topic_str: String,
    ts: *const ffi::rosidl_message_type_support_t,
) {
    unsafe {
        let (_, node) = setup_node(&format!("pe_sys_{label}_{}", unique_suffix()));
        let qos = default_qos();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let topic = CString::new(topic_str).expect("topic");
        let mut subs = Vec::with_capacity(12);
        for idx in 0..12 {
            let s = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
            assert!(
                !s.is_null(),
                "{label}: subscriber {idx} of 12 must succeed, got error: {:?}",
                ffi::last_rcl_error_text()
            );
            subs.push(s);
        }
        for s in subs {
            assert_eq!(rmw_destroy_subscription(node, s), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[serial]
fn rosout_accepts_more_than_eight_subscribers() {
    let suffix = unique_suffix();
    twelve_subscribers_on("rosout", format!("/rmw_pe/rosout_{suffix}"), log_ts());
}

#[test]
#[serial]
fn bond_accepts_more_than_eight_subscribers() {
    let suffix = unique_suffix();
    twelve_subscribers_on("bond", format!("/rmw_pe/bond_{suffix}"), bond_status_ts());
}

#[test]
#[serial]
fn lifecycle_transition_event_accepts_more_than_eight_subscribers() {
    let suffix = unique_suffix();
    twelve_subscribers_on(
        "lifecycle",
        format!("/rmw_pe/lifecycle_{suffix}"),
        transition_event_ts(),
    );
}

#[test]
#[serial]
fn create_publisher_and_subscription_set_rmw_error_once_on_every_validation_failure() {
    unsafe {
        let suffix = unique_suffix();
        let (_, node) = setup_node(&format!("pe_err_{suffix}"));
        let ts = parameter_event_ts();
        let valid_topic = CString::new(format!("/rmw_pe/err_{suffix}")).expect("valid topic");
        let relative_topic = CString::new("relative/topic").expect("relative topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let mut foreign_node: ffi::rmw_node_t = std::mem::zeroed();
        foreign_node.implementation_identifier = cstr("rmw_other_impl");

        let assert_one_error = |label: &str, before: u64, must_contain: &str| {
            assert_eq!(
                ffi::rcl_error_asks(),
                before + 1,
                "{label}: expected exactly one rmw error-state write"
            );
            let err = ffi::last_rcl_error_text().expect("error text set");
            assert!(
                err.contains(must_contain),
                "{label}: expected error containing {must_contain:?}, got: {err}"
            );
        };

        // Publisher validation failures
        let before = ffi::rcl_error_asks();
        assert!(
            rmw_create_publisher(std::ptr::null(), ts, valid_topic.as_ptr(), &qos, &pub_opts)
                .is_null()
        );
        assert_one_error("pub null node", before, "null");

        let before = ffi::rcl_error_asks();
        assert!(
            rmw_create_publisher(&foreign_node, ts, valid_topic.as_ptr(), &qos, &pub_opts)
                .is_null()
        );
        assert_one_error("pub wrong impl", before, "implementation");

        let before = ffi::rcl_error_asks();
        assert!(rmw_create_publisher(node, ts, std::ptr::null(), &qos, &pub_opts).is_null());
        assert_one_error("pub null topic", before, "topic");

        let before = ffi::rcl_error_asks();
        assert!(rmw_create_publisher(
            node,
            std::ptr::null(),
            valid_topic.as_ptr(),
            &qos,
            &pub_opts
        )
        .is_null());
        assert_one_error("pub null typesupport", before, "type support");

        let before = ffi::rcl_error_asks();
        assert!(rmw_create_publisher(node, ts, relative_topic.as_ptr(), &qos, &pub_opts).is_null());
        assert_one_error("pub relative topic", before, "relative/topic");

        // Subscription validation failures
        let before = ffi::rcl_error_asks();
        assert!(rmw_create_subscription(
            std::ptr::null(),
            ts,
            valid_topic.as_ptr(),
            &qos,
            &sub_opts
        )
        .is_null());
        assert_one_error("sub null node", before, "null");

        let before = ffi::rcl_error_asks();
        assert!(
            rmw_create_subscription(&foreign_node, ts, valid_topic.as_ptr(), &qos, &sub_opts)
                .is_null()
        );
        assert_one_error("sub wrong impl", before, "implementation");

        let before = ffi::rcl_error_asks();
        assert!(rmw_create_subscription(node, ts, std::ptr::null(), &qos, &sub_opts).is_null());
        assert_one_error("sub null topic", before, "topic");

        let before = ffi::rcl_error_asks();
        assert!(rmw_create_subscription(
            node,
            std::ptr::null(),
            valid_topic.as_ptr(),
            &qos,
            &sub_opts
        )
        .is_null());
        assert_one_error("sub null typesupport", before, "type support");

        let before = ffi::rcl_error_asks();
        assert!(
            rmw_create_subscription(node, ts, relative_topic.as_ptr(), &qos, &sub_opts).is_null()
        );
        assert_one_error("sub relative topic", before, "relative/topic");

        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

const MIB: usize = 1024 * 1024;

impl CRosString {
    /// A string of len bytes, byte i equal to (i % 251), so a delivered copy
    /// can be checked byte for byte.
    unsafe fn pattern(len: usize) -> Self {
        let ptr = malloc(len + 1) as *mut u8;
        assert!(!ptr.is_null(), "malloc failed");
        for i in 0..len {
            *ptr.add(i) = (i % 251) as u8;
        }
        *ptr.add(len) = 0;
        Self {
            data: ptr,
            size: len,
            capacity: len + 1,
        }
    }

    unsafe fn matches_pattern(&self) -> bool {
        if self.data.is_null() {
            return false;
        }
        (0..self.size).all(|i| *self.data.add(i) == (i % 251) as u8)
    }
}

unsafe fn transient_local_qos() -> ffi::rmw_qos_profile_t {
    let mut qos = default_qos();
    qos.durability = ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    qos
}

/// Publish msg, then wait up to 5 s for one message on sub.
unsafe fn publish_and_take<M>(
    publisher: *const ffi::rmw_publisher_t,
    msg: &M,
    sub: *const ffi::rmw_subscription_t,
    out: &mut M,
) -> (ffi::rmw_ret_t, bool) {
    let ret = rmw_publish(
        publisher,
        msg as *const M as *const c_void,
        std::ptr::null_mut(),
    );
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let mut taken = false;
        let take_ret = rmw_take(
            sub,
            out as *mut M as *mut c_void,
            &mut taken,
            std::ptr::null_mut(),
        );
        assert_eq!(take_ret, RMW_RET_OK, "rmw_take failed");
        if taken || Instant::now() >= deadline {
            return (ret, taken);
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// Drain whatever sub holds, so a refused message cannot be mistaken for a
/// later one.
unsafe fn drain<M>(sub: *const ffi::rmw_subscription_t, empty: impl Fn() -> M) -> usize {
    let mut n = 0;
    loop {
        let mut msg = empty();
        let mut taken = false;
        let ret = rmw_take(
            sub,
            &mut msg as *mut M as *mut c_void,
            &mut taken,
            std::ptr::null_mut(),
        );
        assert_eq!(ret, RMW_RET_OK, "rmw_take failed");
        if !taken {
            return n;
        }
        n += 1;
    }
}

fn oversized_log_is_refused_and_later_logs_arrive(transient_local: bool) {
    unsafe {
        let suffix = unique_suffix();
        let (_, node) = setup_node(&format!("pe_log_{suffix}"));
        let ts = log_ts();
        let topic_str = format!("/rmw_pe/log_{suffix}/rosout");
        let topic = CString::new(topic_str.clone()).expect("topic");
        let qos = if transient_local {
            transient_local_qos()
        } else {
            default_qos()
        };
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null(), "rosout publisher");
        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!sub.is_null(), "rosout subscription");
        std::thread::sleep(Duration::from_millis(300));

        let empty_log = || CLog {
            level: 0,
            name: CRosString::empty(),
        };

        // A log line whose frame is over the 1 MiB ceiling.
        let big = CLog {
            level: 20,
            name: CRosString::pattern(MIB + 4096),
        };
        let asks_before = ffi::rcl_error_asks();
        let ret = rmw_publish(
            publisher,
            &big as *const CLog as *const c_void,
            std::ptr::null_mut(),
        );
        assert_ne!(
            ret, RMW_RET_OK,
            "a /rosout message over 1 MiB must be refused"
        );
        assert_eq!(
            ffi::rcl_error_asks(),
            asks_before + 1,
            "the refusal must set the rmw error state exactly once"
        );
        let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
        eprintln!("OVERSIZED_ROSOUT_ERROR transient_local={transient_local}: {err}");
        assert!(err.contains(&topic_str), "error must name the topic: {err}");
        assert!(
            err.contains("rcl_interfaces/Log"),
            "error must name the type: {err}"
        );
        assert!(
            err.contains(&format!("slice ceiling of {} bytes", MIB)),
            "error must name the 1 MiB limit: {err}"
        );
        assert_eq!(drain(sub, empty_log), 0, "the refused log must not arrive");

        // The publisher still works: a normal log line arrives intact.
        let small = CLog {
            level: 20,
            name: CRosString::pattern(64),
        };
        let mut got = empty_log();
        let (ret, taken) = publish_and_take(publisher, &small, sub, &mut got);
        assert_eq!(ret, RMW_RET_OK, "a normal /rosout message must publish");
        assert!(
            taken,
            "a normal /rosout message must arrive after the refusal"
        );
        assert_eq!(got.name.size, 64);
        assert!(got.name.matches_pattern(), "normal log arrived damaged");

        // The same over-limit log, sent as a serialized frame the way bag
        // playback sends it, must be refused with the same error text.
        if !transient_local {
            let mut big_frame: ffi::rmw_serialized_message_t = std::mem::zeroed();
            big_frame.allocator = ffi::default_allocator();
            assert_eq!(
                rmw_serialize(&big as *const CLog as *const c_void, ts, &mut big_frame),
                RMW_RET_OK,
                "rmw_serialize of the over-limit log"
            );
            let frame_len = big_frame.buffer_length;
            assert!(frame_len > MIB, "serialized log frame must be over 1 MiB");
            // Count error-state sets, so the text left by the plain refusal
            // above cannot satisfy the check below.
            let asks_before = ffi::rcl_error_asks();
            let ret = rmw_publish_serialized_message(publisher, &big_frame, std::ptr::null_mut());
            assert_ne!(
                ret, RMW_RET_OK,
                "a serialized /rosout frame over 1 MiB must be refused"
            );
            assert_eq!(
                ffi::rcl_error_asks(),
                asks_before + 1,
                "the serialized refusal must set the rmw error state exactly once"
            );
            let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
            let want = format!(
                "message of {frame_len} bytes on topic '{topic_str}' (rcl_interfaces/Log) exceeds this publisher's slice ceiling of {MIB} bytes. Set CERULION_RMW_SLICE_CEILING=rcl_interfaces/Log:{frame_len} to at least {frame_len} bytes and restart the process."
            );
            assert_eq!(
                err, want,
                "serialized refusal must carry the over-limit text"
            );
            assert_eq!(
                drain(sub, empty_log),
                0,
                "the refused serialized log must not arrive"
            );
            if let Some(dealloc) = big_frame.allocator.deallocate {
                dealloc(big_frame.buffer as *mut c_void, big_frame.allocator.state);
            }

            let mut small_frame: ffi::rmw_serialized_message_t = std::mem::zeroed();
            small_frame.allocator = ffi::default_allocator();
            assert_eq!(
                rmw_serialize(&small as *const CLog as *const c_void, ts, &mut small_frame),
                RMW_RET_OK,
                "rmw_serialize of the normal log"
            );
            assert!(
                small_frame.buffer_length < MIB,
                "serialized normal log must be under 1 MiB"
            );
            assert_eq!(
                rmw_publish_serialized_message(publisher, &small_frame, std::ptr::null_mut()),
                RMW_RET_OK,
                "a serialized /rosout frame under 1 MiB must publish after the refusal"
            );
            let deadline = Instant::now() + Duration::from_secs(5);
            let mut got = empty_log();
            let mut taken = false;
            while !taken && Instant::now() < deadline {
                assert_eq!(
                    rmw_take(
                        sub,
                        &mut got as *mut CLog as *mut c_void,
                        &mut taken,
                        std::ptr::null_mut()
                    ),
                    RMW_RET_OK,
                    "rmw_take failed"
                );
                if !taken {
                    std::thread::sleep(Duration::from_millis(10));
                }
            }
            assert!(
                taken,
                "a serialized /rosout frame under 1 MiB must arrive after the refusal"
            );
            assert_eq!(got.name.size, 64);
            assert!(
                got.name.matches_pattern(),
                "serialized normal log arrived damaged"
            );
            if let Some(dealloc) = small_frame.allocator.deallocate {
                dealloc(
                    small_frame.buffer as *mut c_void,
                    small_frame.allocator.state,
                );
            }
        }

        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[serial]
fn oversized_rosout_message_is_refused_with_topic_and_limit_and_later_logs_arrive() {
    oversized_log_is_refused_and_later_logs_arrive(false);
    oversized_log_is_refused_and_later_logs_arrive(true);
}

#[test]
#[serial]
fn parameter_event_just_under_four_mib_arrives_intact_and_just_over_is_refused() {
    unsafe {
        let suffix = unique_suffix();
        let (_, node) = setup_node(&format!("pe_size_{suffix}"));
        let ts = parameter_event_ts();
        let topic_str = format!("/rmw_pe/size_{suffix}/parameter_events");
        let topic = CString::new(topic_str.clone()).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null(), "parameter_events publisher");
        let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!sub.is_null(), "parameter_events subscription");
        std::thread::sleep(Duration::from_millis(300));

        let empty_event = || CParameterEvent {
            sec: 0,
            nanosec: 0,
            node: CRosString::empty(),
        };

        // Frame overhead is well under 1 KiB, so 4 MiB - 1 KiB of payload is
        // just under the ceiling and 4 MiB + 1 KiB is just over it.
        let under_len = 4 * MIB - 1024;
        let under = CParameterEvent {
            sec: 1,
            nanosec: 0,
            node: CRosString::pattern(under_len),
        };
        let mut got = empty_event();
        let (ret, taken) = publish_and_take(publisher, &under, sub, &mut got);
        assert_eq!(ret, RMW_RET_OK, "an event just under 4 MiB must publish");
        assert!(taken, "an event just under 4 MiB must arrive");
        assert_eq!(
            got.node.size, under_len,
            "event just under 4 MiB changed size"
        );
        assert!(
            got.node.matches_pattern(),
            "event just under 4 MiB arrived damaged"
        );

        let over_len = 4 * MIB + 1024;
        let over = CParameterEvent {
            sec: 2,
            nanosec: 0,
            node: CRosString::pattern(over_len),
        };
        let asks_before = ffi::rcl_error_asks();
        let ret = rmw_publish(
            publisher,
            &over as *const CParameterEvent as *const c_void,
            std::ptr::null_mut(),
        );
        assert_ne!(ret, RMW_RET_OK, "an event just over 4 MiB must be refused");
        assert_eq!(
            ffi::rcl_error_asks(),
            asks_before + 1,
            "one error state write"
        );
        let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
        eprintln!("OVERSIZED_PARAMETER_EVENT_ERROR: {err}");
        assert!(err.contains(&topic_str), "error must name the topic: {err}");
        assert!(
            err.contains(&format!("slice ceiling of {} bytes", 4 * MIB)),
            "error must name the 4 MiB limit: {err}"
        );
        assert_eq!(
            drain(sub, empty_event),
            0,
            "the refused event must not arrive"
        );

        let small = CParameterEvent {
            sec: 3,
            nanosec: 0,
            node: CRosString::pattern(32),
        };
        let mut got = empty_event();
        let (ret, taken) = publish_and_take(publisher, &small, sub, &mut got);
        assert_eq!(ret, RMW_RET_OK);
        assert!(taken, "a normal event must arrive after the refusal");
        assert_eq!(got.node.size, 32);

        assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[test]
#[serial]
fn thirty_third_rosout_publisher_fails_with_topic_and_limit_in_rmw_error() {
    unsafe {
        let suffix = unique_suffix();
        let (_, node) = setup_node(&format!("pe_rosout33_{suffix}"));
        let ts = log_ts();
        let topic_str = format!("/rmw_pe/rosout33_{suffix}/rosout");
        let topic = CString::new(topic_str.clone()).expect("topic");
        let qos = transient_local_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();

        let mut pubs = Vec::with_capacity(32);
        for idx in 0..32 {
            let p = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
            assert!(
                !p.is_null(),
                "/rosout publisher {idx} of 32 must succeed, got error: {:?}",
                ffi::last_rcl_error_text()
            );
            pubs.push(p);
        }

        let asks_before = ffi::rcl_error_asks();
        let extra = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(extra.is_null(), "33rd /rosout publisher must be refused");
        assert_eq!(
            ffi::rcl_error_asks(),
            asks_before + 1,
            "failed rmw_create_publisher must set rmw error state exactly once"
        );
        let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
        eprintln!("THIRTY_THIRD_ROSOUT_PUBLISHER_ERROR: {err}");
        assert!(
            err.contains(&topic_str),
            "error must name the topic {topic_str}, got: {err}"
        );
        assert!(
            err.contains("all 32 of the topic's publisher slots are attached"),
            "error must name the 32-slot limit, got: {err}"
        );

        for p in pubs {
            assert_eq!(rmw_destroy_publisher(node, p), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =====================================================================
// Opening a service that 2.2.0 created.
//
// 2.2.0 treats rcl_interfaces/Log, rcl_interfaces/ParameterEvent and the
// other newly listed types as unlisted (128 MiB slices), so an rmw
// endpoint in 2.2.0 creates their topics with history 12 and a subscriber
// buffer ceiling of 16 (and iceoryx2's default 8 subscriber slots). A
// process running this build must still open such a service.
// =====================================================================

/// The history and buffer ceiling 2.2.0 creates for an unlisted type.
const V220_UNLISTED_HISTORY: usize = 12;
const V220_UNLISTED_BUFFER: usize = 16;
const V220_UNLISTED_SLICE: u32 = 128 * 1024 * 1024;

unsafe fn transient_local_depth_1000_qos() -> ffi::rmw_qos_profile_t {
    let mut qos = default_qos();
    qos.depth = 1000;
    qos.durability = ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    qos
}

/// Creates the topic the way a 2.2.0 rmw endpoint creates a topic of an
/// unlisted type, and keeps the service alive through a holder.
unsafe fn create_v220_unlisted_service(
    topic: &str,
) -> (
    cerulion_core::transport::publisher::CerulionPublisher,
    cerulion_core::transport::subscriber::CerulionSubscriber,
) {
    let rt = rmw_cerulion::runtime::runtime().expect("runtime");
    let mut cfg = rt.transport.default_topic_config();
    cfg.subscriber_max_buffer_size = V220_UNLISTED_BUFFER;
    cfg.create_publisher_floor = Some(32);
    cfg.create_subscriber_floor = Some(8);
    cfg.create_history_floor = Some(V220_UNLISTED_HISTORY);
    let msl = cerulion_core::wire::MaxSliceLen::try_new(V220_UNLISTED_SLICE).expect("slice len");
    let creator = rt
        .transport
        .create_publisher_with_topic_config(topic, msl, 0, cfg)
        .expect("create the 2.2.0-shaped service");
    let holder = rt
        .transport
        .create_subscriber_open_only(topic)
        .expect("service holder");
    (creator, holder)
}

unsafe fn assert_publisher_opens_v220_service(
    topic: &str,
    ts: *const ffi::rosidl_message_type_support_t,
) {
    let suffix = unique_suffix();
    let (_, node) = setup_node(&format!("v220_pub_{suffix}"));
    let (_creator, _holder) = create_v220_unlisted_service(topic);
    let qos = transient_local_depth_1000_qos();
    let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
    let ctopic = CString::new(topic).expect("topic");
    let publisher = rmw_create_publisher(node, ts, ctopic.as_ptr(), &qos, &opts);
    let err = ffi::last_rcl_error_text();
    eprintln!(
        "V220_OPEN publisher {topic}: created={} error={err:?}",
        !publisher.is_null()
    );
    assert!(
        !publisher.is_null(),
        "a TRANSIENT_LOCAL depth-1000 publisher must open {topic} created by 2.2.0 (history {V220_UNLISTED_HISTORY}, buffer {V220_UNLISTED_BUFFER}); error: {err:?}"
    );
    assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

unsafe fn assert_subscription_opens_v220_service(
    topic: &str,
    ts: *const ffi::rosidl_message_type_support_t,
) {
    let suffix = unique_suffix();
    let (_, node) = setup_node(&format!("v220_sub_{suffix}"));
    let (_creator, _holder) = create_v220_unlisted_service(topic);
    let qos = transient_local_depth_1000_qos();
    let opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
    let ctopic = CString::new(topic).expect("topic");
    let subscription = rmw_create_subscription(node, ts, ctopic.as_ptr(), &qos, &opts);
    let err = ffi::last_rcl_error_text();
    eprintln!(
        "V220_OPEN subscription {topic}: created={} error={err:?}",
        !subscription.is_null()
    );
    assert!(
        !subscription.is_null(),
        "a TRANSIENT_LOCAL depth-1000 subscription must open {topic} created by 2.2.0 (history {V220_UNLISTED_HISTORY}, buffer {V220_UNLISTED_BUFFER}); error: {err:?}"
    );
    assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

#[test]
#[serial]
fn rosout_publisher_opens_a_service_created_by_220() {
    unsafe { assert_publisher_opens_v220_service("/rosout", log_ts()) }
}

#[test]
#[serial]
fn rosout_subscription_opens_a_service_created_by_220() {
    unsafe { assert_subscription_opens_v220_service("/rosout", log_ts()) }
}

#[test]
#[serial]
fn parameter_events_publisher_opens_a_service_created_by_220() {
    unsafe { assert_publisher_opens_v220_service("/parameter_events", parameter_event_ts()) }
}

#[test]
#[serial]
fn parameter_events_subscription_opens_a_service_created_by_220() {
    unsafe { assert_subscription_opens_v220_service("/parameter_events", parameter_event_ts()) }
}

const ENV_OVER_LIMIT_CASE: &str = "CER_RMW_OVER_LIMIT_CASE";
/// Marker carried by every over-limit /rosout refusal line.
const OVER_LIMIT: &str = "exceeds this publisher's slice ceiling of 1048576 bytes";

/// The approved refusal text, written out here; `frame` is the refused frame length.
fn over_limit_text(frame: usize, topic: &str) -> String {
    format!(
        "message of {frame} bytes on topic '{topic}' (rcl_interfaces/Log) exceeds this publisher's slice ceiling of {MIB} bytes. Set CERULION_RMW_SLICE_CEILING=rcl_interfaces/Log:{frame} to at least {frame} bytes and restart the process."
    )
}

/// Level token of a tracing line written to stderr, if any.
const LEVELS: [&str; 5] = ["ERROR", "WARN", "INFO", "DEBUG", "TRACE"];

fn log_level(line: &str) -> Option<&'static str> {
    let header = line.split(": ").next().unwrap_or(line);
    header
        .split_whitespace()
        .find_map(|token| LEVELS.into_iter().find(|level| *level == token))
}

fn has_field(line: &str, key: &str, value: &str) -> bool {
    let needle = format!("{key}={value}");
    line.split_whitespace().any(|t| t == needle)
}

/// Run one over-limit child case in its own process, with debug logs on,
/// and return its stderr. The child checks the refusals and delivery;
/// the parent checks the log lines.
fn run_over_limit_child(case: &str) -> String {
    let exe = std::env::current_exe().expect("current test binary");
    let output = Command::new(exe)
        .args([
            "--exact",
            "rosout_override_join_child",
            "--ignored",
            "--nocapture",
        ])
        .env(ENV_CHILD, "1")
        .env(ENV_TOPIC, "/rmw_over_limit/unused/rosout")
        .env(ENV_OVER_LIMIT_CASE, case)
        .env("RUST_LOG", "rmw_cerulion=debug,cerulion_core=debug")
        .output()
        .expect("spawn over-limit child");
    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    assert!(
        output.status.success(),
        "over-limit child {case} failed ({}):\nstdout:\n{stdout}\nstderr:\n{stderr}",
        output.status
    );
    stderr
}

fn over_limit_lines<'a>(stderr: &'a str, level: &str) -> Vec<&'a str> {
    stderr
        .lines()
        .filter(|l| log_level(l) == Some(level) && l.contains(OVER_LIMIT))
        .collect()
}

#[test]
#[ignore = "subprocess helper invoked by rosout_override_publisher_opens_existing_topic"]
fn rosout_override_join_child() {
    if std::env::var(ENV_CHILD).as_deref() != Ok("1") {
        return;
    }
    let topic_str = std::env::var(ENV_TOPIC).expect("topic env");
    unsafe {
        // Over-limit refusal latch cases run in this child process, where
        // nothing has set the ROS error text before the first refusal.
        if let Ok(case) = std::env::var(ENV_OVER_LIMIT_CASE) {
            let suffix = unique_suffix();
            let ts = log_ts();
            let (_, node) = setup_node(&format!("over_limit_child_{suffix}"));
            let topic_str = format!("/rmw_over_limit/{case}/{suffix}/rosout");
            let topic = CString::new(topic_str.clone()).expect("topic");
            let qos = default_qos();
            let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
            let big = CLog {
                level: 20,
                name: CRosString::pattern(MIB + 4096),
            };
            let small = CLog {
                level: 20,
                name: CRosString::pattern(64),
            };
            match case.as_str() {
                "thousand" => {
                    let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
                    let sub = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
                    assert!(!sub.is_null(), "rosout subscription");
                    let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &opts);
                    assert!(!publisher.is_null(), "rosout publisher");
                    std::thread::sleep(Duration::from_millis(300));
                    for i in 1..=1000usize {
                        let serialized = i % 2 == 0;
                        let asks_before = ffi::rcl_error_asks();
                        let (ret, frame_len) = if serialized {
                            let mut frame: ffi::rmw_serialized_message_t = std::mem::zeroed();
                            frame.allocator = ffi::default_allocator();
                            assert_eq!(
                                rmw_serialize(&big as *const CLog as *const c_void, ts, &mut frame),
                                RMW_RET_OK,
                                "rmw_serialize of a log"
                            );
                            let len = frame.buffer_length;
                            let ret = rmw_publish_serialized_message(
                                publisher,
                                &frame,
                                std::ptr::null_mut(),
                            );
                            if let Some(dealloc) = frame.allocator.deallocate {
                                dealloc(frame.buffer as *mut c_void, frame.allocator.state);
                            }
                            (ret, Some(len))
                        } else {
                            let ret = rmw_publish(
                                publisher,
                                &big as *const CLog as *const c_void,
                                std::ptr::null_mut(),
                            );
                            (ret, None)
                        };
                        assert_ne!(ret, RMW_RET_OK, "an over-limit /rosout log must be refused");
                        assert_eq!(
                            ffi::rcl_error_asks(),
                            asks_before + 1,
                            "every refusal must set the rmw error state exactly once (serialized={serialized})"
                        );
                        let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
                        let frame = match frame_len {
                            Some(len) => len,
                            None => err
                                .strip_prefix("message of ")
                                .and_then(|s| s.split(' ').next())
                                .and_then(|s| s.parse().ok())
                                .unwrap_or_else(|| {
                                    panic!("refusal text must start with the frame size: {err}")
                                }),
                        };
                        assert!(frame > MIB, "refused frame must be over 1 MiB");
                        assert_eq!(err, over_limit_text(frame, &topic_str), "refusal text");
                        let ret = if serialized {
                            let mut frame: ffi::rmw_serialized_message_t = std::mem::zeroed();
                            frame.allocator = ffi::default_allocator();
                            assert_eq!(
                                rmw_serialize(
                                    &small as *const CLog as *const c_void,
                                    ts,
                                    &mut frame
                                ),
                                RMW_RET_OK,
                                "rmw_serialize of a log"
                            );
                            let _len = frame.buffer_length;
                            let ret = rmw_publish_serialized_message(
                                publisher,
                                &frame,
                                std::ptr::null_mut(),
                            );
                            if let Some(dealloc) = frame.allocator.deallocate {
                                dealloc(frame.buffer as *mut c_void, frame.allocator.state);
                            }
                            ret
                        } else {
                            rmw_publish(
                                publisher,
                                &small as *const CLog as *const c_void,
                                std::ptr::null_mut(),
                            )
                        };
                        assert_eq!(
                            ret, RMW_RET_OK,
                            "a small /rosout log must publish after refusal {i}"
                        );
                        let deadline = Instant::now() + Duration::from_secs(5);
                        let mut got = CLog {
                            level: 0,
                            name: CRosString::empty(),
                        };
                        let mut taken = false;
                        while !taken && Instant::now() < deadline {
                            assert_eq!(
                                rmw_take(
                                    sub,
                                    &mut got as *mut CLog as *mut c_void,
                                    &mut taken,
                                    std::ptr::null_mut()
                                ),
                                RMW_RET_OK,
                                "rmw_take failed"
                            );
                            if !taken {
                                std::thread::sleep(Duration::from_millis(5));
                            }
                        }
                        assert!(taken, "the small log after refusal {i} must arrive");
                        assert_eq!(got.name.size, 64, "small log {i} arrived with another size");
                        assert!(got.name.matches_pattern(), "small log {i} arrived damaged");
                    }
                    assert_eq!(
                        drain(sub, || CLog {
                            level: 0,
                            name: CRosString::empty()
                        }),
                        0
                    );
                    assert_eq!(rmw_destroy_subscription(node, sub), RMW_RET_OK);
                    assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
                }
                "two" => {
                    let a = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &opts);
                    let b = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &opts);
                    assert!(!a.is_null() && !b.is_null(), "two rosout publishers");
                    for (publisher, serialized) in [(a, false), (b, true), (a, true), (b, false)] {
                        let asks_before = ffi::rcl_error_asks();
                        let (ret, frame_len) = if serialized {
                            let mut frame: ffi::rmw_serialized_message_t = std::mem::zeroed();
                            frame.allocator = ffi::default_allocator();
                            assert_eq!(
                                rmw_serialize(&big as *const CLog as *const c_void, ts, &mut frame),
                                RMW_RET_OK,
                                "rmw_serialize of a log"
                            );
                            let len = frame.buffer_length;
                            let ret = rmw_publish_serialized_message(
                                publisher,
                                &frame,
                                std::ptr::null_mut(),
                            );
                            if let Some(dealloc) = frame.allocator.deallocate {
                                dealloc(frame.buffer as *mut c_void, frame.allocator.state);
                            }
                            (ret, Some(len))
                        } else {
                            let ret = rmw_publish(
                                publisher,
                                &big as *const CLog as *const c_void,
                                std::ptr::null_mut(),
                            );
                            (ret, None)
                        };
                        assert_ne!(ret, RMW_RET_OK, "an over-limit /rosout log must be refused");
                        assert_eq!(
                            ffi::rcl_error_asks(),
                            asks_before + 1,
                            "every refusal must set the rmw error state exactly once (serialized={serialized})"
                        );
                        let err = ffi::last_rcl_error_text().expect("rmw error text must be set");
                        let frame = match frame_len {
                            Some(len) => len,
                            None => err
                                .strip_prefix("message of ")
                                .and_then(|s| s.split(' ').next())
                                .and_then(|s| s.parse().ok())
                                .unwrap_or_else(|| {
                                    panic!("refusal text must start with the frame size: {err}")
                                }),
                        };
                        assert!(frame > MIB, "refused frame must be over 1 MiB");
                        assert_eq!(err, over_limit_text(frame, &topic_str), "refusal text");
                    }
                    assert_eq!(rmw_destroy_publisher(node, a), RMW_RET_OK);
                    assert_eq!(rmw_destroy_publisher(node, b), RMW_RET_OK);
                }
                other => panic!("unknown over-limit case {other}"),
            }
            assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
            return;
        }

        let (_, node) = setup_node("rosout_override_child");
        let qos = transient_local_depth_1000_qos();
        let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let ctopic = CString::new(topic_str.as_str()).expect("topic");
        let publisher = rmw_create_publisher(node, log_ts(), ctopic.as_ptr(), &qos, &opts);
        let err = ffi::last_rcl_error_text();
        eprintln!(
            "OVERRIDE_JOIN publisher {topic_str}: created={} error={err:?}",
            !publisher.is_null()
        );
        assert!(
            !publisher.is_null(),
            "a TRANSIENT_LOCAL depth-1000 /rosout publisher with CERULION_RMW_SLICE_CEILING=rcl_interfaces/Log:2097152 must open {topic_str} created without the override; error: {err:?}"
        );
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A process with CERULION_RMW_SLICE_CEILING=rcl_interfaces/Log:2097152 must
/// be able to create a TRANSIENT_LOCAL publisher on a /rosout topic that
/// normal processes already hold open (history 12, buffer ceiling 16).
/// Fails on e8264a2d, where the override raised history to 16 and buffer to 22.
#[test]
#[serial]
fn rosout_override_publisher_opens_existing_topic() {
    let suffix = unique_suffix();
    let topic = format!("/rmw_override_join/{suffix}/rosout");
    unsafe {
        let (_, node) = setup_node(&format!("rosout_holder_{suffix}"));
        let qos = transient_local_depth_1000_qos();
        let opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let ctopic = CString::new(topic.as_str()).expect("topic");
        let holder = rmw_create_publisher(node, log_ts(), ctopic.as_ptr(), &qos, &opts);
        assert!(!holder.is_null(), "holder publisher must be created");

        let exe = std::env::current_exe().expect("current test binary");
        let output = Command::new(exe)
            .arg("--exact")
            .arg("rosout_override_join_child")
            .arg("--ignored")
            .arg("--nocapture")
            .env(ENV_CHILD, "1")
            .env(ENV_TOPIC, &topic)
            .env("CERULION_RMW_SLICE_CEILING", "rcl_interfaces/Log:2097152")
            .output()
            .expect("spawn rosout_override_join_child");
        let stdout = String::from_utf8_lossy(&output.stdout);
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(
            output.status.success(),
            "override child failed ({}):
stdout:
{stdout}
stderr:
{stderr}",
            output.status
        );

        assert_eq!(rmw_destroy_publisher(node, holder), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// 1,000 over-limit refusals on one /rosout publisher, alternating plain and
/// serialized, with a small log between each pair. Exactly four lines are
/// logged at error level (the 1st, 10th, 100th and 1,000th refusal), the
/// refusals in between are logged at debug level, no recovery line is
/// logged, the small logs arrive, and every refusal sets the error text.
#[test]
#[serial]
fn thousand_over_limit_refusals_log_four_error_lines_and_small_logs_arrive() {
    let stderr = run_over_limit_child("thousand");
    let loud = over_limit_lines(&stderr, "ERROR");
    assert_eq!(
        loud.len(),
        4,
        "1,000 refusals must log exactly 4 error lines (1st, 10th, 100th, 1,000th): {loud:#?}\n{stderr}"
    );
    let debug = over_limit_lines(&stderr, "DEBUG");
    // Release-safe: debug! is compiled out where the static max level is
    // info, so the expectation is 996 where DEBUG is compiled in and 0 where
    // it is not. The WARN/INFO sweep below is the level-free twin.
    let want_debug = cerulion_core::testing::debug_lines_expected(996);
    assert_eq!(
        debug.len(),
        want_debug,
        "the other 996 refusals must be logged at debug level\n{stderr}"
    );
    for level in ["WARN", "INFO"] {
        let quiet = over_limit_lines(&stderr, level);
        assert!(
            quiet.is_empty(),
            "no over-limit refusal may be logged at {level}: {quiet:#?}\n{stderr}"
        );
    }
    assert!(
        !loud[0].contains("total_failures="),
        "the first line stays as before, without counts: {}",
        loud[0]
    );
    for (line, total, suppressed) in [
        (loud[1], "10", "8"),
        (loud[2], "100", "97"),
        (loud[3], "1000", "996"),
    ] {
        assert!(
            has_field(line, "total_failures", total) && has_field(line, "suppressed", suppressed),
            "decade line must carry total_failures={total} and suppressed={suppressed}: {line}"
        );
    }
    let recovery = stderr
        .lines()
        .filter(|l| {
            log_level(l) == Some("INFO")
                && l.contains("/rmw_over_limit/thousand/")
                && !l.contains("created")
        })
        .count();
    assert_eq!(recovery, 0, "no recovery line may be logged\n{stderr}");
    for (n, line) in [
        (1, Some(loud[0])),
        (2, debug.first().copied()),
        (10, Some(loud[1])),
    ] {
        if let Some(line) = line {
            eprintln!("OVER_LIMIT_LOG refusal {n}: {line}");
        }
    }
}

/// Two publishers on one /rosout topic each log their own first over-limit
/// refusal at error level.
#[test]
#[serial]
fn two_publishers_on_one_topic_each_log_their_first_over_limit_refusal() {
    let stderr = run_over_limit_child("two");
    let loud = over_limit_lines(&stderr, "ERROR");
    assert_eq!(
        loud.len(),
        2,
        "two publishers must each log their own first refusal: {loud:#?}\n{stderr}"
    );
}
