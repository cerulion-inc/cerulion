// SPDX-License-Identifier: AGPL-3.0-only
// The crate root is `#![cfg(unix)]`, so on a non-unix target this test
// file must compile to NOTHING or its `use rmw_cerulion::…` items vanish.
#![cfg(unix)]
//! `rmw_publisher_count_matched_subscriptions` must count the subscriptions a
//! publish from that publisher reaches.
//!
//! `rclcpp`'s `get_subscription_count()` loops, `rclpy`'s, and
//! `ros2 topic pub --once` all do the same thing: read the count, see it turn
//! nonzero, publish once. The topic's own subscriber count turns nonzero when a
//! subscription claims its slot, a moment before a publisher that already
//! exists can send to it, so that one publish could reach nobody and the frame
//! was lost. The count the entry point reports is the publisher's own: the
//! subscriptions it is connected to.
//!
//! The fresh-publisher shape is the one `ros2 topic pub --once` has: every round
//! builds a NEW publisher, the subscription is created on another thread while
//! the publisher polls the count, and the publisher publishes exactly one
//! message. A round that loses its message is one whose subscription never took
//! it. The window is a race, so on a quiet machine it rarely opens; the
//! subscription is created on a thread at the lowest priority, which is what a
//! busy host does to it (see [`deprioritize_this_thread`]), with no load
//! generator and no busy loop. Against the topic-wide count the loaded test
//! [`a_fresh_publisher_that_waits_on_the_count_and_publishes_once_loses_no_message_under_load`]
//! loses messages; against the publisher's own count it loses none. Two tests
//! fail against the topic-wide count: the loaded test, and the wedged-publisher
//! arm (the topic-wide count answers where the publisher's count must refuse).
//! The others pin what the count means (it follows subscriptions coming and
//! going, it equals the subscriptions a publish reaches, it is the same on every
//! run, the other error arms, a TRANSIENT_LOCAL read) and give the same values
//! in a quiet run with either count.
//!
//! Shares the iceoryx2 SHM singleton, so run serial:
//!
//! ```bash
//! cargo test -p rmw_cerulion --test rmw_matched_count_test -- --test-threads=1
//! ```

use serial_test::serial;
use std::ffi::CString;
use std::mem::ManuallyDrop;
use std::os::raw::{c_char, c_void};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::runtime::PublisherData;
use rmw_cerulion::*;

/// Rounds one worker runs in the loaded test. Each round builds a topic, a
/// publisher and a subscription, and publishes once.
const ROUNDS_PER_WORKER: u64 = 2500;

/// Workers that run side by side in the loaded test, each on its own topics.
const WORKERS: u64 = 2;

/// How long one round may wait for the count to turn nonzero or a message to
/// arrive before the test fails it. Never reached in a passing run.
const ROUND_BOUND: Duration = Duration::from_secs(10);

/// How many empty polls, after the publisher has sent, mean the message is lost.
const POLLS_BEFORE_LOST: u64 = 100_000;

const ROS_TYPE_DOUBLE: u8 = 2;

fn cstr(s: &str) -> *const c_char {
    CString::new(s).expect("cstr").into_raw()
}

fn member(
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

#[repr(C)]
#[derive(Default, Clone, Copy, PartialEq, Debug)]
struct CPoint {
    x: f64,
    y: f64,
    z: f64,
}

fn point_ts(unique: &str) -> *const ffi::rosidl_message_type_support_t {
    let members = Box::leak(
        vec![
            member("x", ROS_TYPE_DOUBLE, 0),
            member("y", ROS_TYPE_DOUBLE, 8),
            member("z", ROS_TYPE_DOUBLE, 16),
        ]
        .into_boxed_slice(),
    );
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("rmw_matched_count__msg"),
            message_name_: cstr(unique),
            member_count_: members.len() as u32,
            size_of_: std::mem::size_of::<CPoint>(),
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

static UNIQUE: AtomicU64 = AtomicU64::new(0);

fn unique_suffix() -> u64 {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::SystemTime::UNIX_EPOCH)
        .expect("clock")
        .as_nanos() as u64;
    nanos ^ UNIQUE.fetch_add(1, Ordering::Relaxed)
}

unsafe fn setup_node(name: &str) -> (*mut ffi::rmw_context_t, *mut ffi::rmw_node_t) {
    let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
    let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
    assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
    let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
    assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
    Box::leak(options);
    let node = rmw_create_node(context, cstr(name), cstr("/"));
    assert!(!node.is_null(), "node creation failed");
    (context, node)
}

/// Asserts an `rmw_destroy_*` result, except while a failed assert is already
/// unwinding: a second panic there would abort the whole test binary.
fn assert_destroyed(what: &str, ret: ffi::rmw_ret_t) {
    if !std::thread::panicking() {
        assert_eq!(ret, RMW_RET_OK, "{what} did not destroy cleanly");
    }
}

/// A node that destroys itself on drop. A test that fails an assert halfway
/// still frees the node's iceoryx2 ports before the next test in the binary
/// opens its own; a call written at the end of the body would never run.
struct Node(*mut ffi::rmw_node_t);

impl Drop for Node {
    fn drop(&mut self) {
        // SAFETY: `self.0` came from `rmw_create_node` and is destroyed once.
        assert_destroyed("node", unsafe { rmw_destroy_node(self.0) });
    }
}

/// A publisher that destroys itself on drop. Declare it after its [`Node`], so
/// it drops first.
struct Publisher {
    node: *mut ffi::rmw_node_t,
    ptr: *mut ffi::rmw_publisher_t,
}

impl Drop for Publisher {
    fn drop(&mut self) {
        // SAFETY: both came from the rmw create calls and are destroyed once.
        assert_destroyed("publisher", unsafe {
            rmw_destroy_publisher(self.node, self.ptr)
        });
    }
}

/// A subscription that destroys itself on drop. Declare it after its [`Node`].
struct Subscription {
    node: *mut ffi::rmw_node_t,
    ptr: *mut ffi::rmw_subscription_t,
}

impl Drop for Subscription {
    fn drop(&mut self) {
        // SAFETY: both came from the rmw create calls and are destroyed once.
        assert_destroyed("subscription", unsafe {
            rmw_destroy_subscription(self.node, self.ptr)
        });
    }
}

/// [`setup_node`], with the node owned by a guard.
unsafe fn setup_owned_node(name: &str) -> (*mut ffi::rmw_context_t, Node) {
    let (context, node) = setup_node(name);
    (context, Node(node))
}

fn qos(durability: u32, depth: usize) -> ffi::rmw_qos_profile_t {
    ffi::rmw_qos_profile_t {
        history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        depth,
        reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        durability: durability as _,
        deadline: ffi::rmw_time_t { sec: 0, nsec: 0 },
        lifespan: ffi::rmw_time_t { sec: 0, nsec: 0 },
        liveliness: ffi::RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
        liveliness_lease_duration: ffi::rmw_time_t { sec: 0, nsec: 0 },
        avoid_ros_namespace_conventions: false,
    }
}

fn volatile(depth: usize) -> ffi::rmw_qos_profile_t {
    qos(ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE, depth)
}

fn transient_local(depth: usize) -> ffi::rmw_qos_profile_t {
    qos(ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL, depth)
}

unsafe fn create_publisher(
    node: *mut ffi::rmw_node_t,
    ts: *const ffi::rosidl_message_type_support_t,
    topic: &CString,
    profile: &ffi::rmw_qos_profile_t,
) -> Publisher {
    let options: ffi::rmw_publisher_options_t = std::mem::zeroed();
    let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), profile, &options);
    assert!(!publisher.is_null(), "publisher creation failed");
    Publisher {
        node,
        ptr: publisher,
    }
}

unsafe fn create_subscription(
    node: *mut ffi::rmw_node_t,
    ts: *const ffi::rosidl_message_type_support_t,
    topic: &CString,
    profile: &ffi::rmw_qos_profile_t,
) -> Subscription {
    let options: ffi::rmw_subscription_options_t = std::mem::zeroed();
    let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), profile, &options);
    assert!(!subscription.is_null(), "subscription creation failed");
    Subscription {
        node,
        ptr: subscription,
    }
}

/// What `rmw_publisher_count_matched_subscriptions` reports for `publisher`.
unsafe fn matched(publisher: &Publisher) -> usize {
    let mut count = usize::MAX;
    assert_eq!(
        rmw_publisher_count_matched_subscriptions(publisher.ptr, &mut count),
        RMW_RET_OK
    );
    count
}

/// What `rmw_subscription_count_matched_publishers` reports for `subscription`.
unsafe fn matched_publishers(subscription: &Subscription) -> usize {
    let mut count = usize::MAX;
    assert_eq!(
        rmw_subscription_count_matched_publishers(subscription.ptr, &mut count),
        RMW_RET_OK
    );
    count
}

unsafe fn publish(publisher: &Publisher, message: CPoint) {
    assert_eq!(
        rmw_publish(
            publisher.ptr,
            &message as *const _ as *const c_void,
            std::ptr::null_mut()
        ),
        RMW_RET_OK
    );
}

/// One take from `subscription`: the message, or `None` when nothing was there.
unsafe fn take(subscription: &Subscription) -> Option<CPoint> {
    let mut out = CPoint::default();
    let mut taken = false;
    assert_eq!(
        rmw_take(
            subscription.ptr,
            &mut out as *mut _ as *mut c_void,
            &mut taken,
            std::ptr::null_mut()
        ),
        RMW_RET_OK
    );
    taken.then_some(out)
}

/// Gives the calling thread the lowest scheduling priority, so it is the one a
/// busy machine preempts. The subscription is created on such a thread: that is
/// how a loaded host widens the gap between a subscription claiming its slot
/// and a publisher being able to send to it. A no-op where the platform has no
/// per-thread priority.
fn deprioritize_this_thread() {
    #[cfg(target_os = "macos")]
    // SAFETY: sets the QoS class of the calling thread; no pointers are passed.
    unsafe {
        libc::pthread_set_qos_class_self_np(libc::qos_class_t::QOS_CLASS_BACKGROUND, 0);
    }
    #[cfg(target_os = "linux")]
    // SAFETY: `gettid` and `setpriority` take and return plain integers; the
    // nice value applies to the calling thread only.
    unsafe {
        libc::setpriority(
            libc::PRIO_PROCESS,
            libc::syscall(libc::SYS_gettid) as libc::id_t,
            19,
        );
    }
}

/// What one worker counted over its rounds.
#[derive(Debug, Default, PartialEq, Eq)]
struct Tally {
    rounds: u64,
    /// Rounds whose subscription never took the message the publisher sent.
    never_received: u64,
}

/// The message round `round` publishes: written here, not read back from the
/// code under test.
fn round_message(round: u64) -> CPoint {
    CPoint {
        x: (round + 1) as f64,
        y: -2.5,
        z: 0.125,
    }
}

/// The `ros2 topic pub --once` shape, `rounds` times: a fresh publisher per
/// round polls the count while a subscription comes up on a lowest-priority
/// thread, then publishes once.
unsafe fn fresh_publisher_shape(
    node: usize,
    ts: usize,
    tag: &str,
    rounds: u64,
    suffix: u64,
) -> Tally {
    let node = node as *mut ffi::rmw_node_t;
    let ts = ts as *const ffi::rosidl_message_type_support_t;
    let mut tally = Tally::default();
    for round in 0..rounds {
        let topic = CString::new(format!("/rmw_matched_count/{tag}/{suffix}/{round}")).expect("t");
        let publisher = create_publisher(node, ts, &topic, &volatile(8));
        let sent = AtomicBool::new(false);
        let (node_addr, ts_addr) = (node as usize, ts as usize);
        let received = std::thread::scope(|s| {
            let subscriber_thread = s.spawn(|| {
                deprioritize_this_thread();
                let subscription = create_subscription(
                    node_addr as *mut _,
                    ts_addr as *const _,
                    &topic,
                    &volatile(8),
                );
                let deadline = Instant::now() + ROUND_BOUND;
                let mut polls_after_sent = 0_u64;
                let mut got = None;
                while got.is_none() && Instant::now() < deadline {
                    got = take(&subscription);
                    if got.is_none() && sent.load(Ordering::Acquire) {
                        // Counted in polls, not milliseconds: a stalled runner stops
                        // the polls too, so it cannot turn a delivered message into a
                        // lost one, while a message that never comes still ends here.
                        polls_after_sent += 1;
                        if polls_after_sent > POLLS_BEFORE_LOST {
                            break;
                        }
                    }
                    std::thread::yield_now();
                }
                got
            });
            let deadline = Instant::now() + ROUND_BOUND;
            while matched(&publisher) == 0 {
                assert!(
                    Instant::now() < deadline,
                    "round {round}: the count did not turn nonzero within {ROUND_BOUND:?}"
                );
                std::thread::yield_now();
            }
            publish(&publisher, round_message(round));
            sent.store(true, Ordering::Release);
            subscriber_thread.join().expect("subscriber thread")
        });
        tally.rounds += 1;
        if received != Some(round_message(round)) {
            tally.never_received += 1;
        }
    }
    tally
}

/// Two fresh-publisher workers side by side, each with its subscription on a
/// lowest-priority thread. No round may lose its message.
#[test]
#[serial]
fn a_fresh_publisher_that_waits_on_the_count_and_publishes_once_loses_no_message_under_load() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("Mc{suffix}")) as usize;
        let (_, node) = setup_owned_node(&format!("matched_load_{suffix}"));
        let node_addr = node.0 as usize;
        let tallies: Vec<Tally> = std::thread::scope(|s| {
            let workers: Vec<_> = (0..WORKERS)
                .map(|w| {
                    s.spawn(move || {
                        fresh_publisher_shape(node_addr, ts, "load", ROUNDS_PER_WORKER, suffix + w)
                    })
                })
                .collect();
            workers
                .into_iter()
                .map(|w| w.join().expect("worker"))
                .collect()
        });
        let expected = Tally {
            rounds: ROUNDS_PER_WORKER,
            never_received: 0,
        };
        assert_eq!(
            tallies.iter().collect::<Vec<_>>(),
            vec![&expected; WORKERS as usize],
            "one tally per worker"
        );
    }
}

/// What one scripted publisher saw as subscriptions came and went: the count it
/// read, then the number of subscriptions that took the one message it
/// published, at each step. A subscription that took a message took exactly the
/// message published at that step.
#[derive(Debug, PartialEq, Eq)]
struct Script {
    counts: Vec<usize>,
    reached: Vec<usize>,
}

/// Zero subscriptions, one, two, one, zero: after each step the publisher reads
/// its count and publishes one message.
unsafe fn scripted_counts() -> Script {
    let suffix = unique_suffix();
    let ts = point_ts(&format!("Ms{suffix}"));
    let (_, node) = setup_owned_node(&format!("matched_script_{suffix}"));
    let topic = CString::new(format!("/rmw_matched_count/script/{suffix}")).expect("topic");
    let publisher = create_publisher(node.0, ts, &topic, &volatile(8));
    let mut subscriptions: Vec<Subscription> = Vec::new();
    let mut script = Script {
        counts: Vec::new(),
        reached: Vec::new(),
    };
    let mut observe = |subscriptions: &[Subscription], step: u64| {
        script.counts.push(matched(&publisher));
        let message = round_message(step);
        publish(&publisher, message);
        let mut reached = 0;
        for subscription in subscriptions {
            if let Some(taken) = take(subscription) {
                assert_eq!(
                    taken, message,
                    "step {step}: a subscription took a stranger"
                );
                reached += 1;
            }
        }
        script.reached.push(reached);
    };
    observe(&subscriptions, 1);
    subscriptions.push(create_subscription(node.0, ts, &topic, &volatile(8)));
    observe(&subscriptions, 2);
    subscriptions.push(create_subscription(node.0, ts, &topic, &volatile(8)));
    observe(&subscriptions, 3);
    drop(subscriptions.pop().expect("second"));
    observe(&subscriptions, 4);
    drop(subscriptions.pop().expect("first"));
    observe(&subscriptions, 5);
    script
}

/// A subscription created before the read is counted by it, the publish that
/// follows reaches it with the bytes that were sent, and a subscription that
/// leaves is not counted again.
#[test]
#[serial]
fn the_matched_count_equals_the_subscriptions_a_publish_reaches() {
    let script = unsafe { scripted_counts() };
    assert_eq!(script.counts, [0, 1, 2, 1, 0]);
    assert_eq!(script.reached, [0, 1, 2, 1, 0]);
}

/// Two runs of the same script read the same counts and reach the same
/// subscriptions: the count carries no timing.
#[test]
#[serial]
fn the_matched_count_is_the_same_on_every_run() {
    let (first, second) = unsafe { (scripted_counts(), scripted_counts()) };
    assert_eq!(first, second);
}

/// A publisher created after its subscription counts it at once, and the
/// publish that follows reaches it.
#[test]
#[serial]
fn a_publisher_created_after_its_subscription_counts_it_at_once() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("Ma{suffix}"));
        let (_, node) = setup_owned_node(&format!("matched_after_{suffix}"));
        let topic = CString::new(format!("/rmw_matched_count/after/{suffix}")).expect("topic");
        let subscription = create_subscription(node.0, ts, &topic, &volatile(8));
        let publisher = create_publisher(node.0, ts, &topic, &volatile(8));
        assert_eq!(matched(&publisher), 1);
        let message = CPoint {
            x: 7.0,
            y: -1.0,
            z: 0.5,
        };
        publish(&publisher, message);
        assert_eq!(take(&subscription), Some(message));
    }
}

#[test]
#[serial]
fn ack_wait_uses_each_publishers_reliability_even_after_a_match_and_take() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("Ack{suffix}"));
        let (_, node) = setup_owned_node(&format!("ack_wait_{suffix}"));
        let topic = CString::new(format!("/ack_wait/{suffix}")).expect("topic");
        let mut profile = volatile(8);
        profile.reliability = ffi::RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
        let subscription = create_subscription(node.0, ts, &topic, &profile);
        let best_effort = create_publisher(node.0, ts, &topic, &profile);
        profile.reliability = ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE;
        let reliable = create_publisher(node.0, ts, &topic, &profile);
        profile.reliability = ffi::RMW_QOS_POLICY_RELIABILITY_SYSTEM_DEFAULT;
        let system_default = create_publisher(node.0, ts, &topic, &profile);

        for (publisher, expected, message) in [
            (&best_effort, RMW_RET_OK, round_message(0)),
            (&reliable, ffi::RMW_RET_UNSUPPORTED, round_message(1)),
            (&system_default, ffi::RMW_RET_UNSUPPORTED, round_message(2)),
        ] {
            assert_eq!(matched(publisher), 1);
            publish(publisher, message);
            let check_wait = |sec| {
                let timeout = ffi::rmw_time_t { sec, nsec: 0 };
                let before = ffi::rcl_error_asks();
                let result = rmw_publisher_wait_for_all_acked(publisher.ptr, timeout);
                let after = ffi::rcl_error_asks();
                assert_eq!(result, expected);
                if expected == ffi::RMW_RET_UNSUPPORTED {
                    assert_eq!(after, before + 1);
                    assert_eq!(
                        ffi::last_rcl_error_text().as_deref(),
                        Some("rmw_cerulion does not support waiting for publisher acknowledgments")
                    );
                } else {
                    assert_eq!(after, before);
                }
            };
            check_wait(1);
            assert_eq!(take(&subscription), Some(message));
            check_wait(0);
        }
    }
}

#[test]
#[serial]
fn ack_wait_rejects_invalid_publishers_before_reading_their_data() {
    unsafe {
        let poll = ffi::rmw_time_t { sec: 0, nsec: 0 };
        assert_eq!(
            rmw_publisher_wait_for_all_acked(std::ptr::null(), poll),
            ffi::RMW_RET_INVALID_ARGUMENT
        );
        let mut handle: ffi::rmw_publisher_t = std::mem::zeroed();
        handle.implementation_identifier = c"other_rmw".as_ptr();
        assert_eq!(
            rmw_publisher_wait_for_all_acked(&handle, poll),
            ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION
        );
        handle.implementation_identifier = ffi::implementation_identifier_ptr();
        assert_eq!(
            rmw_publisher_wait_for_all_acked(&handle, poll),
            ffi::RMW_RET_INVALID_ARGUMENT
        );
    }
}

/// Two publishers on one topic each count both subscriptions, whichever
/// endpoints were created first.
#[test]
#[serial]
fn every_publisher_on_a_topic_counts_every_subscription() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("Mp{suffix}"));
        let (_, node) = setup_owned_node(&format!("matched_pubs_{suffix}"));
        let topic = CString::new(format!("/rmw_matched_count/pubs/{suffix}")).expect("topic");
        let early = create_publisher(node.0, ts, &topic, &volatile(8));
        let first = create_subscription(node.0, ts, &topic, &volatile(8));
        let late = create_publisher(node.0, ts, &topic, &volatile(8));
        let second = create_subscription(node.0, ts, &topic, &volatile(8));
        assert_eq!((matched(&early), matched(&late)), (2, 2));
        drop(first);
        drop(second);
        assert_eq!((matched(&early), matched(&late)), (0, 0));
    }
}

/// The three refusals before the count is read (a null publisher, a null out
/// pointer, a foreign publisher), and the wedged-entity arm. A refusal answers with its code and leaves everything else as it was: the
/// caller's count is not written, and the live publisher still reads the count
/// it read before and still counts a subscription that comes after.
#[test]
#[serial]
fn the_matched_count_refuses_what_it_cannot_answer() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("Mr{suffix}"));
        let (_, node) = setup_owned_node(&format!("matched_refuse_{suffix}"));
        let topic = CString::new(format!("/rmw_matched_count/refuse/{suffix}")).expect("topic");
        let publisher = create_publisher(node.0, ts, &topic, &volatile(8));
        assert_eq!(matched(&publisher), 0);
        let mut count = usize::MAX;

        assert_eq!(
            rmw_publisher_count_matched_subscriptions(std::ptr::null(), &mut count),
            ffi::RMW_RET_INVALID_ARGUMENT
        );
        assert_eq!(count, usize::MAX, "a null publisher leaves the count alone");
        assert_eq!(
            rmw_publisher_count_matched_subscriptions(publisher.ptr, std::ptr::null_mut()),
            ffi::RMW_RET_INVALID_ARGUMENT
        );
        let foreign = rmw_publisher_allocate();
        (*foreign).implementation_identifier = cstr("rmw_some_other_implementation");
        assert_eq!(
            rmw_publisher_count_matched_subscriptions(foreign, &mut count),
            ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION
        );
        rmw_publisher_free(foreign);
        assert_eq!(
            count,
            usize::MAX,
            "a foreign publisher leaves the count alone"
        );

        // A panic that held the publisher's lock wedges the entity: the count
        // fails like every other call on it, never reports a number read from
        // torn state, and does not write the caller's count. The wedged
        // publisher and its node leak by design (their state is torn), so
        // neither has a guard.
        let (_, wedged_node) = setup_node(&format!("matched_wedged_{suffix}"));
        let wedged_topic =
            CString::new(format!("/rmw_matched_count/wedged/{suffix}")).expect("topic");
        let wedged = ManuallyDrop::new(create_publisher(
            wedged_node,
            ts,
            &wedged_topic,
            &volatile(8),
        ));
        let data = &*((*wedged.ptr).data as *const PublisherData);
        let panicked = std::thread::scope(|s| {
            s.spawn(|| {
                let _held = data.inner.lock().expect("lock");
                panic!("poisoning the publisher on purpose");
            })
            .join()
        });
        assert!(panicked.is_err());
        assert_eq!(
            rmw_publisher_count_matched_subscriptions(wedged.ptr, &mut count),
            ffi::RMW_RET_ERROR
        );
        assert_eq!(
            count,
            usize::MAX,
            "a wedged publisher leaves the count alone"
        );

        // None of the refusals touched the live publisher: it still counts
        // nothing, and the first subscription after them is counted and reached.
        assert_eq!(matched(&publisher), 0);
        let subscription = create_subscription(node.0, ts, &topic, &volatile(8));
        assert_eq!(matched(&publisher), 1);
        publish(&publisher, round_message(0));
        assert_eq!(take(&subscription), Some(round_message(0)));
    }
}

/// A test body that fails an assert still frees its endpoints: the guards
/// destroy them while the panic unwinds, so a later publisher on the same topic
/// counts no leftover subscription and a later subscription counts no leftover
/// publisher.
#[test]
#[serial]
fn a_failed_assert_still_frees_the_endpoints_it_created() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("Mg{suffix}"));
        let topic = CString::new(format!("/rmw_matched_count/guard/{suffix}")).expect("topic");
        let failed = catch_unwind(AssertUnwindSafe(|| {
            let (_, node) = setup_owned_node(&format!("matched_guard_a_{suffix}"));
            let _publisher = create_publisher(node.0, ts, &topic, &volatile(8));
            let _subscription = create_subscription(node.0, ts, &topic, &volatile(8));
            panic!("a test body failing an assert with endpoints open");
        }));
        assert!(failed.is_err());

        let (_, node) = setup_owned_node(&format!("matched_guard_b_{suffix}"));
        let publisher = create_publisher(node.0, ts, &topic, &volatile(8));
        assert_eq!(matched(&publisher), 0);
        let subscription = create_subscription(node.0, ts, &topic, &volatile(8));
        assert_eq!(
            matched_publishers(&subscription),
            1,
            "only the new publisher counts"
        );
    }
}

/// How long a drain keeps taking after it has what it expects, so a duplicate
/// that arrives late still fails the test.
const DRAIN_TAIL: Duration = Duration::from_millis(250);

/// Takes from `subscription` until `want` messages arrived (or [`ROUND_BOUND`]
/// passed), then for [`DRAIN_TAIL`] more. Each pass waits up to 20 ms in
/// `rmw_wait`, which runs this process's publisher history pump as an executor
/// does.
unsafe fn drain(
    context: *mut ffi::rmw_context_t,
    subscription: &Subscription,
    want: usize,
) -> Vec<f64> {
    let ws = rmw_create_wait_set(context, 8);
    assert!(!ws.is_null(), "wait set");
    let mut xs = Vec::new();
    let ceiling = Instant::now() + ROUND_BOUND;
    let mut tail_end = None;
    loop {
        let mut sub_ptrs = [(*subscription.ptr).data];
        let mut subs = ffi::rmw_subscriptions_t {
            subscriber_count: 1,
            subscribers: sub_ptrs.as_mut_ptr(),
        };
        let timeout = ffi::rmw_time_t {
            sec: 0,
            nsec: 20_000_000,
        };
        let _ = rmw_wait(
            &mut subs,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &timeout,
        );
        while let Some(message) = take(subscription) {
            xs.push(message.x);
        }
        if xs.len() >= want && tail_end.is_none() {
            tail_end = Some(Instant::now() + DRAIN_TAIL);
        }
        match tail_end {
            Some(end) if Instant::now() >= end => break,
            None if Instant::now() >= ceiling => break,
            _ => {}
        }
    }
    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    xs
}

/// Reading the count of a TRANSIENT_LOCAL publisher connects it to a late
/// subscription, and the history that connection delivers arrives once: the
/// retained messages in order, none twice, then the live message.
#[test]
#[serial]
fn reading_the_count_of_a_transient_local_publisher_delivers_its_history_once() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("Mt{suffix}"));
        let (context, node) = setup_owned_node(&format!("matched_history_{suffix}"));
        let topic = CString::new(format!("/rmw_matched_count/history/{suffix}")).expect("topic");
        let publisher = create_publisher(node.0, ts, &topic, &transient_local(3));
        for x in [10.0, 20.0, 30.0] {
            publish(&publisher, CPoint { x, y: 0.0, z: 0.0 });
        }
        let late = create_subscription(node.0, ts, &topic, &transient_local(3));

        assert_eq!(matched(&publisher), 1);
        assert_eq!(matched(&publisher), 1, "a second read changes nothing");

        let retained = drain(context, &late, 3);
        assert_eq!(retained, [10.0, 20.0, 30.0]);
        publish(
            &publisher,
            CPoint {
                x: 40.0,
                y: 0.0,
                z: 0.0,
            },
        );
        assert_eq!(drain(context, &late, 1), [40.0]);
    }
}
