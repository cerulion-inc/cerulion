// SPDX-License-Identifier: AGPL-3.0-only
//! The event-driven `rmw_wait` — blocking waits over the
//! subscriptions' existing iceoryx2 event listeners + the guard-condition
//! fd doorbells, over REAL iceoryx2 shared memory.
//!
//! What is pinned (hand oracles; wall assertions are GENEROUS — lower
//! bounds where a spin would return early, multi-second ceilings where
//! load can only delay):
//!
//! * a publish WAKES a blocked wait (functional round trip) and the wake
//!   really rides the fd path (`WaitSetData::fd_wakes` accumulated over
//!   rounds — a sleep-poll implementation scores 0);
//! * the ready set is EXACT across multiple subscriptions;
//! * a guard trigger wakes a blocked wait, is consumed exactly once, and
//!   its doorbell is DRAINED — the second wait times out with ZERO fd
//!   wakes (THE re-fire pin: skip any drain and the residual doorbell
//!   byte fires the block instantly, deterministically failing the
//!   zero-delta assert);
//! * zero-timeout waits NEVER block (`fd_blocks == 0` across 100 calls —
//!   the rcl `spin_some` / timer-ready shape);
//! * services and clients wake through their own request/reply listeners
//!   (the same fd path — a wait implementation that left them polling at
//!   the pump cap scores 0 fd wakes on their wait sets);
//! * the TRANSIENT_LOCAL pump keeps its ≤20ms cadence while a taker is
//!   PARKED (an uncapped block starves the late joiner — deterministic);
//! * that pump drives the IDLE driver, so a latched publisher still reaches a
//!   replacement joiner across a net zero listener swap (the publish-path
//!   drain's count edge and call budget both miss it);
//! * `CERULION_RMW_EVENT_WAIT=off` restores the sleep-poll
//!   (`fd_blocks == 0` while the functional round trip still works);
//! * a wait with no entities spends its timeout (bounded sleep, no spin);
//! * a wake's listener notification, left by the ready return and by the
//!   take, is drained by the next wait's entry pass: with the publisher-event
//!   pump held off through each round, every round wakes on its publish, no
//!   notification fires a later block, and an idle wait after the last round
//!   times out with no fd wake;
//! * a woken pass on which the publisher-event pump runs drains the woken
//!   listener before it probes every attached entity, and still returns the
//!   message: exactly that subscription is ready, the listener holds no
//!   notification after the return, so the next wait's entry pass finds nothing
//!   to drain, and the next publish still wakes a block;
//! * the PARK tier: on Linux a publish wakes a parked wait through the
//!   topic DOORBELL (`park_blocks`/`park_wakes_doorbell`; a call's FIRST
//!   block parks while a bell is mapped, and every later block of the call
//!   takes the fd tier), off Linux no ring wakes this park
//!   and the same rounds pin the fd tier, and
//!   `CERULION_MONITOR_WAIT=0` forces the fd tier EVERYWHERE, which is
//!   why the fd-counter pins below run under it (they pin the SAME tier
//!   on every platform).
//!
//! ⚠️ iceoryx2 shared memory is a process singleton — run with
//! `--test-threads=1`:
//!
//! ```bash
//! cargo test -p rmw_cerulion --test rmw_wait_event_test -- --test-threads=1
//! ```

#![cfg(unix)]

use serial_test::serial;
use std::ffi::CString;
use std::os::raw::{c_char, c_void};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::*;

// =====================================================================
// Fixtures (cribbed from rmw_e2e_test.rs)
// =====================================================================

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

#[repr(C)]
#[derive(Default, Clone, Copy, PartialEq, Debug)]
struct CPoint {
    x: f64,
    y: f64,
    z: f64,
}

fn point_ts(unique: &str) -> *const ffi::rosidl_message_type_support_t {
    make_message_ts(
        "rmw_wev__msg",
        unique,
        std::mem::size_of::<CPoint>(),
        vec![
            member("x", ROS_TYPE_DOUBLE, 0),
            member("y", ROS_TYPE_DOUBLE, 8),
            member("z", ROS_TYPE_DOUBLE, 16),
        ],
    )
}

/// Request { a: f64 } / Response { sum: f64 } — both plain f64 so the
/// take-side oracle needs no string plumbing.
fn service_ts(unique: &str) -> *const ffi::rosidl_service_type_support_t {
    let req = make_message_ts(
        "rmw_wev__srv",
        &format!("{unique}_Request"),
        std::mem::size_of::<f64>(),
        vec![member("a", ROS_TYPE_DOUBLE, 0)],
    );
    let resp = make_message_ts(
        "rmw_wev__srv",
        &format!("{unique}_Response"),
        std::mem::size_of::<f64>(),
        vec![member("sum", ROS_TYPE_DOUBLE, 0)],
    );
    let req_members =
        unsafe { (*req).data } as *const ffi::rosidl_typesupport_introspection_c__MessageMembers;
    let resp_members =
        unsafe { (*resp).data } as *const ffi::rosidl_typesupport_introspection_c__MessageMembers;
    let sm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__ServiceMembers {
            service_namespace_: cstr("rmw_wev__srv"),
            service_name_: cstr(unique),
            request_members_: req_members,
            response_members_: resp_members,
            ..Default::default()
        },
    ));
    let ts = ffi::rosidl_service_type_support_t {
        typesupport_identifier: cstr("rosidl_typesupport_introspection_c"),
        data: sm as *const _ as *const c_void,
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
    // The pid term is LOAD-BEARING, not decoration: doorbell pages are
    // a pure function of the namespace and the topic under the SHARED
    // `default_namespace()`,
    // and under nextest each test is its own concurrent PROCESS — so
    // cross-process page uniqueness rides the TOPIC, which this suffix
    // makes pid-scoped by construction (the serial-discipline walk's
    // requirement, carried here rather than in the namespace).
    nanos ^ (u64::from(std::process::id()) << 40) ^ UNIQUE.fetch_add(1, Ordering::Relaxed)
}

unsafe fn setup_node(
    name: &str,
) -> (
    *mut ffi::rmw_context_t,
    *mut ffi::rmw_node_t,
    Box<ffi::rmw_init_options_t>,
) {
    let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
    let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
    assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
    let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
    assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
    let node = rmw_create_node(context, cstr(name), cstr("/"));
    assert!(!node.is_null(), "node creation failed");
    (context, node, options)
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

/// Panic-safe env manipulation (the repository's `EnvVarGuard` pattern):
/// removes the var on drop, panicking test or not.
struct EnvVarGuard {
    key: &'static str,
}

impl EnvVarGuard {
    fn set(key: &'static str, value: &str) -> Self {
        std::env::set_var(key, value);
        Self { key }
    }
}

impl Drop for EnvVarGuard {
    fn drop(&mut self) {
        std::env::remove_var(self.key);
    }
}

/// Unsets `CERULION_MONITOR_WAIT` for the test and restores the caller's
/// value on drop.
struct MonitorWaitUnset {
    prior: Option<std::ffi::OsString>,
}

impl MonitorWaitUnset {
    fn new() -> Self {
        let prior = std::env::var_os("CERULION_MONITOR_WAIT");
        std::env::remove_var("CERULION_MONITOR_WAIT");
        Self { prior }
    }
}

impl Drop for MonitorWaitUnset {
    fn drop(&mut self) {
        if let Some(v) = self.prior.take() {
            std::env::set_var("CERULION_MONITOR_WAIT", v);
        }
    }
}

/// Unsets `CERULION_RMW_PERIOD_PARK` for the test and restores the caller's value on drop,
/// so a run that sets it for the whole binary (a CI step turning the learned park off)
/// still drives every arm.
#[cfg(cerulion_period_park)]
struct PeriodParkUnset {
    prior: Option<std::ffi::OsString>,
}

#[cfg(cerulion_period_park)]
impl PeriodParkUnset {
    fn new() -> Self {
        let prior = std::env::var_os("CERULION_RMW_PERIOD_PARK");
        std::env::remove_var("CERULION_RMW_PERIOD_PARK");
        Self { prior }
    }
}

#[cfg(cerulion_period_park)]
impl Drop for PeriodParkUnset {
    fn drop(&mut self) {
        if let Some(v) = self.prior.take() {
            std::env::set_var("CERULION_RMW_PERIOD_PARK", v);
        }
    }
}

/// Counter snapshot off the opaque wait-set data pointer. ONLY sound when
/// no `rmw_wait` on this wait set is in flight (read-after-join in every
/// test below).
unsafe fn wait_counters(ws: *mut ffi::rmw_wait_set_t) -> (u64, u64, u64) {
    let data = &*((*ws).data as *const WaitSetData);
    (
        data.fd_blocks.load(Ordering::Relaxed),
        data.fd_wakes.load(Ordering::Relaxed),
        data.timeout_wakes.load(Ordering::Relaxed),
    )
}

/// The blocks-entered observable: `fd_blocks + park_blocks` (each
/// increments right before its tier's block is armed), so the sync below
/// works on whichever tier this platform/env runs.
unsafe fn blocks_entered(ws: *mut ffi::rmw_wait_set_t) -> u64 {
    let data = &*((*ws).data as *const WaitSetData);
    data.fd_blocks.load(Ordering::Relaxed) + data.park_blocks.load(Ordering::Relaxed)
}

/// The park-tier counter oracle after `calls` forced-park wait calls that
/// each entered at least one block (`await_fresh_block` guarantees that).
///
/// The horizon a FORCED park (`CERULION_MONITOR_WAIT=1`) resolves to is a
/// HAND restatement of the platform table, written from the horizon
/// definitions rather than read back from the production resolver: every
/// Linux target, aarch64 included, takes the bounded one-rung shape,
/// `FirstRungOnce`.
///
/// What that horizon PROMISES, and therefore what may be asserted:
///
/// * `FirstRungOnce` SPENDS the allowance on the call's FIRST block BY
///   DESIGN (`guard_wait::block_parks`, pinned by a hand oracle in the lib
///   tests), so every LATER block of the same call takes the kernel fd
///   block. A publish that commits after the one-rung park horizon expires
///   therefore finishes its call on the fd tier, with the frame and the
///   wake intact. `fd_blocks == 0` is not a promise on that horizon, and
///   asserting it made this file fail on a slow container while every
///   delivery assertion passed.
///
/// So the bound sits on the counter the design DOES constrain: a call's
/// first block always parks when a bell is mapped, hence
/// `park_blocks >= calls`. That is what fails if the park tier stops
/// engaging (a bell that never maps, or an allowance that never arms),
/// which is the regression `fd_blocks == 0` was reaching for. The callers
/// assert `doorbell_topics()`, so an fd block can never be blamed on a
/// missing bell either.
unsafe fn assert_park_tier_engaged(ws: *mut ffi::rmw_wait_set_t, calls: u64) {
    let data = &*((*ws).data as *const WaitSetData);
    let park_blocks = data.park_blocks.load(Ordering::Relaxed);
    let fd_blocks = data.fd_blocks.load(Ordering::Relaxed);
    assert!(
        park_blocks >= calls,
        "every one of the {calls} calls must park its FIRST block (a mapped bell \
         arms the allowance, block_parks spends it there): park_blocks={park_blocks} \
         fd_blocks={fd_blocks}"
    );
}

/// Block until the waiter on `ws` has entered a FRESH kernel block —
/// [`blocks_entered`] moved past `seen`. A ring/trigger/publish issued right after this lands INSIDE that
/// block and wakes it through the fd, rather than in the loop-head window
/// between blocks where the drain would eat the signal before the probe
/// serves it. A sleep cannot give that guarantee — on macOS the waiter's
/// poll timeout and a test sleep are timer-COALESCED onto the same tick,
/// so a sleep-timed signal lands in the head window far more often than a
/// random phase would (measured ~30 % here). Bounded so a waiter that
/// never blocks fails loudly.
unsafe fn await_fresh_block(ws: *mut ffi::rmw_wait_set_t, seen: u64) -> u64 {
    let deadline = Instant::now() + Duration::from_secs(10);
    loop {
        let now = blocks_entered(ws);
        if now > seen {
            return now;
        }
        assert!(
            Instant::now() < deadline,
            "the waiter never entered a fresh block"
        );
        std::hint::spin_loop();
    }
}

/// Block until the waiter's ladder has climbed to the 20 ms cap (bounded).
unsafe fn await_cap_rung(ws: *mut ffi::rmw_wait_set_t) {
    let data = &*((*ws).data as *const WaitSetData);
    let deadline = Instant::now() + Duration::from_secs(10);
    while data.block_rung_us() < 20_000 {
        assert!(
            Instant::now() < deadline,
            "the waiter never reached the cap rung"
        );
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// Run `rmw_wait` on an EXECUTOR-shaped set — one subscription, N guard
/// conditions, M services — in a thread; returns (ret, sub_ready).
unsafe fn wait_on_full_set_in_thread(
    sub_data: *mut c_void,
    guard_datas: Vec<usize>,
    service_datas: Vec<usize>,
    ws: *mut ffi::rmw_wait_set_t,
    timeout: Duration,
) -> std::thread::JoinHandle<(ffi::rmw_ret_t, bool)> {
    let sub_addr = sub_data as usize;
    let ws_addr = ws as usize;
    std::thread::spawn(move || unsafe {
        let mut sub_ptrs = [sub_addr as *mut c_void];
        let mut subs = ffi::rmw_subscriptions_t {
            subscriber_count: 1,
            subscribers: sub_ptrs.as_mut_ptr(),
        };
        let mut gc_ptrs: Vec<*mut c_void> = guard_datas.iter().map(|&a| a as *mut c_void).collect();
        let mut guards = ffi::rmw_guard_conditions_t {
            guard_condition_count: gc_ptrs.len(),
            guard_conditions: gc_ptrs.as_mut_ptr(),
        };
        let mut svc_ptrs: Vec<*mut c_void> =
            service_datas.iter().map(|&a| a as *mut c_void).collect();
        let mut svcs = ffi::rmw_services_t {
            service_count: svc_ptrs.len(),
            services: svc_ptrs.as_mut_ptr(),
        };
        let t = ffi::rmw_time_t {
            sec: timeout.as_secs(),
            nsec: u64::from(timeout.subsec_nanos()),
        };
        let ret = rmw_wait(
            &mut subs,
            &mut guards,
            &mut svcs,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws_addr as *mut ffi::rmw_wait_set_t,
            &t,
        );
        (ret, !sub_ptrs[0].is_null())
    })
}

/// Run `rmw_wait` on ONE subscription in a thread; returns (ret, ready).
unsafe fn wait_on_sub_in_thread(
    sub_data: *mut c_void,
    ws: *mut ffi::rmw_wait_set_t,
    timeout: Duration,
) -> std::thread::JoinHandle<(ffi::rmw_ret_t, bool)> {
    let sub_addr = sub_data as usize;
    let ws_addr = ws as usize;
    std::thread::spawn(move || unsafe {
        let mut sub_ptrs = [sub_addr as *mut c_void];
        let mut subs = ffi::rmw_subscriptions_t {
            subscriber_count: 1,
            subscribers: sub_ptrs.as_mut_ptr(),
        };
        let t = ffi::rmw_time_t {
            sec: timeout.as_secs(),
            nsec: u64::from(timeout.subsec_nanos()),
        };
        let ret = rmw_wait(
            &mut subs,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws_addr as *mut ffi::rmw_wait_set_t,
            &t,
        );
        (ret, !sub_ptrs[0].is_null())
    })
}

/// Run `rmw_wait` on TWO subscriptions in a thread; returns (ret, ready per
/// subscription).
unsafe fn wait_on_two_subs_in_thread(
    sub_datas: [*mut c_void; 2],
    ws: *mut ffi::rmw_wait_set_t,
    timeout: Duration,
) -> std::thread::JoinHandle<(ffi::rmw_ret_t, [bool; 2])> {
    let sub_addrs = sub_datas.map(|d| d as usize);
    let ws_addr = ws as usize;
    std::thread::spawn(move || unsafe {
        let mut sub_ptrs = sub_addrs.map(|a| a as *mut c_void);
        let mut subs = ffi::rmw_subscriptions_t {
            subscriber_count: 2,
            subscribers: sub_ptrs.as_mut_ptr(),
        };
        let t = ffi::rmw_time_t {
            sec: timeout.as_secs(),
            nsec: u64::from(timeout.subsec_nanos()),
        };
        let ret = rmw_wait(
            &mut subs,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws_addr as *mut ffi::rmw_wait_set_t,
            &t,
        );
        (ret, sub_ptrs.map(|p| !p.is_null()))
    })
}

// =====================================================================
// The pins
// =====================================================================

/// A blocked wait wakes on a publish, the take succeeds, and — across
/// rounds — at least one wake rode the fd path (a sleep-poll implementation, or
/// an fd snapshot that missed subscriptions, scores `fd_wakes == 0`).
/// Rounds accumulate because any single publish can land in the tiny
/// probe window between blocks (ready-return without an fd wake) —
/// legitimate, so the pin is cumulative, not per-round. Runs under
/// `CERULION_MONITOR_WAIT=0` and DOUBLES as that flag's disable pin: with
/// the park forced off, the doorbell tier must be fully inert on every
/// platform (Linux would otherwise park here — the park half lives in
/// `a_publish_wakes_a_parked_wait_through_the_topic_doorbell`).
#[test]
#[serial]
fn a_publish_wakes_a_blocked_wait_and_take_succeeds() {
    // Spin disabled: a spin-caught publish is a legitimate non-fd wake
    // that would dilute the cumulative counter for no coverage gain (the
    // default-spin path is exercised by every other test here).
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // Park disabled: this is the fd-tier pin (and the disable pin — see
    // the doc); the park tier has its own test below.
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevA{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_a_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/a/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        for round in 0..10u32 {
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
            std::thread::sleep(Duration::from_millis(30));
            let msg = CPoint {
                x: f64::from(round),
                y: -1.0,
                z: 0.25,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(ret, RMW_RET_OK, "round {round}: publish must wake the wait");
            assert!(
                ready,
                "round {round}: subscription must be in the ready set"
            );

            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken, "round {round}: take must succeed after the wake");
            assert_eq!(out, msg, "round {round}: payload oracle");
        }

        let (blocks, fd_wakes, _timeouts) = wait_counters(ws);
        assert!(
            blocks >= 1,
            "the waits must actually have blocked (got {blocks})"
        );
        assert!(
            fd_wakes >= 1,
            "across 10 blocked-publish rounds at least one wake must ride \
             the fd path — 0 means the block is not watching the \
             subscription's listener (sleep-poll regression)"
        );
        // The disable pin: with the park forced off the doorbell tier is
        // fully inert — on every platform, Linux included.
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(
            data.park_blocks.load(Ordering::Relaxed),
            0,
            "CERULION_MONITOR_WAIT=0 must disable the park tier"
        );
        assert_eq!(
            data.doorbell_topics(),
            0,
            "a park-disabled wait must not map doorbell pages"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Two subscriptions attached, one published: the ready set contains
/// EXACTLY the published one (the other slot is nulled per the rmw
/// contract).
#[test]
#[serial]
fn ready_set_is_exact_across_multiple_subscriptions() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevB{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_b_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();

        let topic1 = CString::new(format!("/rmw_wev/b1/{suffix}")).expect("topic");
        let topic2 = CString::new(format!("/rmw_wev/b2/{suffix}")).expect("topic");
        let sub1 = rmw_create_subscription(node, ts, topic1.as_ptr(), &qos, &sub_opts);
        let sub2 = rmw_create_subscription(node, ts, topic2.as_ptr(), &qos, &sub_opts);
        assert!(!sub1.is_null() && !sub2.is_null());
        let pub2 = rmw_create_publisher(node, ts, topic2.as_ptr(), &qos, &pub_opts);
        assert!(!pub2.is_null());

        let msg = CPoint {
            x: 4.0,
            y: 5.0,
            z: 6.0,
        };
        assert_eq!(
            rmw_publish(
                pub2,
                &msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );

        let ws = rmw_create_wait_set(context, 8);
        let mut sub_ptrs = [(*sub1).data, (*sub2).data];
        let mut subs = ffi::rmw_subscriptions_t {
            subscriber_count: 2,
            subscribers: sub_ptrs.as_mut_ptr(),
        };
        let timeout = ffi::rmw_time_t { sec: 2, nsec: 0 };
        let ret = rmw_wait(
            &mut subs,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &timeout,
        );
        assert_eq!(ret, RMW_RET_OK);
        assert!(sub_ptrs[0].is_null(), "unpublished sub1 must be nulled");
        assert!(!sub_ptrs[1].is_null(), "published sub2 must be ready");

        let mut out = CPoint::default();
        let mut taken = false;
        assert_eq!(
            rmw_take(
                sub2,
                &mut out as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(taken);
        assert_eq!(out, msg);

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, pub2), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub1), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub2), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// THE doorbell re-fire pin. A guard triggered from another thread wakes
/// the blocked wait and is consumed exactly once; the SECOND wait must
/// spend its full timeout with ZERO fd wakes — a skipped doorbell drain
/// leaves the ring byte level-readable, and the second wait's very first
/// block then fires instantly (deterministic `fd_wakes` delta ≥ 1).
#[test]
#[serial]
fn a_guard_trigger_wakes_a_blocked_wait_and_its_doorbell_is_drained() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_c_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        assert!(!gc.is_null());
        let ws = rmw_create_wait_set(context, 4);

        // Wait in a thread; trigger while it is (very probably) blocked.
        let gc_addr = (*gc).data as usize;
        let ws_addr = ws as usize;
        let handle = std::thread::spawn(move || {
            let mut gc_ptrs = [gc_addr as *mut c_void];
            let mut guards = ffi::rmw_guard_conditions_t {
                guard_condition_count: 1,
                guard_conditions: gc_ptrs.as_mut_ptr(),
            };
            let timeout = ffi::rmw_time_t { sec: 5, nsec: 0 };
            let ret = rmw_wait(
                std::ptr::null_mut(),
                &mut guards,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws_addr as *mut ffi::rmw_wait_set_t,
                &timeout,
            );
            (ret, !gc_ptrs[0].is_null())
        });
        // Trigger INSIDE a cap-rung block: wait for the ladder to reach the
        // 20 ms cap, then for the waiter to enter a fresh block, then ring —
        // the trigger's doorbell byte lands in a 20 ms poll, never in the
        // loop-head window (see `await_fresh_block`).
        await_cap_rung(ws);
        await_fresh_block(ws, blocks_entered(ws));
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let (ret, ready) = handle.join().expect("wait thread");
        assert_eq!(ret, RMW_RET_OK, "the trigger must wake the blocked wait");
        assert!(ready, "the guard must be in the ready set");
        // The wake must have ridden the guard's doorbell fd: a snapshot that
        // omits guard doorbells still returns here via the 20 ms pump-cap
        // timeout + probe, but scores no fd wake.
        let (_, fd_wakes_first, _) = wait_counters(ws);
        assert!(
            fd_wakes_first >= 1,
            "the guard trigger must wake the block through its doorbell fd \
             (0 = guard doorbells are not in the fd snapshot)"
        );

        // Second wait: trigger consumed AND doorbell drained — full
        // timeout, zero fd wakes.
        let (_, wakes_before, _) = wait_counters(ws);
        let mut gc_ptrs2 = [(*gc).data];
        let mut guards2 = ffi::rmw_guard_conditions_t {
            guard_condition_count: 1,
            guard_conditions: gc_ptrs2.as_mut_ptr(),
        };
        let timeout2 = ffi::rmw_time_t {
            sec: 0,
            nsec: 300_000_000,
        };
        let start = Instant::now();
        let ret2 = rmw_wait(
            std::ptr::null_mut(),
            &mut guards2,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &timeout2,
        );
        assert_eq!(ret2, ffi::RMW_RET_TIMEOUT, "consumed guard: must time out");
        assert!(gc_ptrs2[0].is_null(), "not-ready guard must be nulled");
        assert!(
            start.elapsed() >= Duration::from_millis(250),
            "the second wait must spend its timeout (generous lower bound)"
        );
        let (_, wakes_after, _) = wait_counters(ws);
        assert_eq!(
            wakes_after - wakes_before,
            0,
            "the consumed trigger's doorbell must be DRAINED — a residual \
             ring byte re-fires the block instantly"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        // The node registers its graph guard PROCESS-globally; leaving it
        // alive would let every later graph change ring a stale guard.
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Zero-timeout waits (rcl passes 0 whenever a timer is already ready;
/// `spin_some` polls with 0) must return after ONE probe — never spin,
/// never block. 100 calls with nothing ready: all TIMEOUT, zero kernel
/// blocks, seconds-generous total wall.
#[test]
#[serial]
fn zero_timeout_waits_never_block() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevD{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_d_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/d/{suffix}")).expect("topic");
        let qos = default_qos();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let ws = rmw_create_wait_set(context, 8);

        let start = Instant::now();
        for _ in 0..100 {
            let mut sub_ptrs = [(*subscription).data];
            let mut subs = ffi::rmw_subscriptions_t {
                subscriber_count: 1,
                subscribers: sub_ptrs.as_mut_ptr(),
            };
            let zero = ffi::rmw_time_t { sec: 0, nsec: 0 };
            assert_eq!(
                rmw_wait(
                    &mut subs,
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    ws,
                    &zero,
                ),
                ffi::RMW_RET_TIMEOUT
            );
            assert!(sub_ptrs[0].is_null());
        }
        assert!(
            start.elapsed() < Duration::from_secs(5),
            "100 zero-timeout waits must be prompt (bounded at seconds, not µs)"
        );
        let (blocks, _, _) = wait_counters(ws);
        assert_eq!(
            blocks, 0,
            "a zero-timeout wait must NEVER enter the kernel block"
        );
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(
            data.park_blocks.load(Ordering::Relaxed),
            0,
            "…nor the park tier (a park is a block too)"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Services and clients wake through their own request/reply listeners —
/// the SAME fd path as subscriptions. Cumulative `fd_wakes` on each side's
/// wait set pins that their fds are genuinely in the snapshot: an
/// implementation that left them polling at the 20ms pump cap still
/// passes the functional asserts but scores 0 fd wakes.
#[test]
#[serial]
fn services_and_clients_wake_through_their_listeners() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = service_ts(&format!("WevSum{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_e_{suffix}"));
        let service_name = CString::new(format!("/rmw_wev/sum/{suffix}")).expect("name");
        let qos = default_qos();
        let service = rmw_create_service(node, ts, service_name.as_ptr(), &qos);
        assert!(!service.is_null());
        let client = rmw_create_client(node, ts, service_name.as_ptr(), &qos);
        assert!(!client.is_null());

        let ws_svc = rmw_create_wait_set(context, 4);
        let ws_cli = rmw_create_wait_set(context, 4);

        for round in 0..5u32 {
            // --- Server side: park on the service, send a request. ---
            let svc_addr = (*service).data as usize;
            let ws_addr = ws_svc as usize;
            let handle = std::thread::spawn(move || {
                let mut svc_ptrs = [svc_addr as *mut c_void];
                let mut svcs = ffi::rmw_services_t {
                    service_count: 1,
                    services: svc_ptrs.as_mut_ptr(),
                };
                let timeout = ffi::rmw_time_t { sec: 5, nsec: 0 };
                let ret = rmw_wait(
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    &mut svcs,
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    ws_addr as *mut ffi::rmw_wait_set_t,
                    &timeout,
                );
                (ret, !svc_ptrs[0].is_null())
            });
            std::thread::sleep(Duration::from_millis(30));
            let request: f64 = f64::from(round) + 0.5;
            let mut sequence_id: i64 = 0;
            assert_eq!(
                rmw_send_request(
                    client,
                    &request as *const _ as *const c_void,
                    &mut sequence_id
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("service wait thread");
            assert_eq!(
                ret, RMW_RET_OK,
                "round {round}: request must wake the server"
            );
            assert!(ready, "round {round}: service must be in the ready set");

            let mut req_out: f64 = 0.0;
            let mut header: ffi::rmw_service_info_t = std::mem::zeroed();
            let mut taken = false;
            assert_eq!(
                rmw_take_request(
                    service,
                    &mut header,
                    &mut req_out as *mut _ as *mut c_void,
                    &mut taken
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(req_out, request, "round {round}: request oracle");

            // --- Client side: park on the client, send the response. ---
            let cli_addr = (*client).data as usize;
            let ws_addr = ws_cli as usize;
            let handle = std::thread::spawn(move || {
                let mut cli_ptrs = [cli_addr as *mut c_void];
                let mut cls = ffi::rmw_clients_t {
                    client_count: 1,
                    clients: cli_ptrs.as_mut_ptr(),
                };
                let timeout = ffi::rmw_time_t { sec: 5, nsec: 0 };
                let ret = rmw_wait(
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    &mut cls,
                    std::ptr::null_mut(),
                    ws_addr as *mut ffi::rmw_wait_set_t,
                    &timeout,
                );
                (ret, !cli_ptrs[0].is_null())
            });
            std::thread::sleep(Duration::from_millis(30));
            let mut response: f64 = request * 2.0;
            assert_eq!(
                rmw_send_response(
                    service,
                    &mut header.request_id,
                    &mut response as *mut _ as *mut c_void
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("client wait thread");
            assert_eq!(
                ret, RMW_RET_OK,
                "round {round}: response must wake the client"
            );
            assert!(ready, "round {round}: client must be in the ready set");

            let mut resp_out: f64 = 0.0;
            let mut resp_header: ffi::rmw_service_info_t = std::mem::zeroed();
            let mut resp_taken = false;
            assert_eq!(
                rmw_take_response(
                    client,
                    &mut resp_header,
                    &mut resp_out as *mut _ as *mut c_void,
                    &mut resp_taken
                ),
                RMW_RET_OK
            );
            assert!(resp_taken);
            assert_eq!(resp_out, request * 2.0, "round {round}: response oracle");
        }

        let (_, svc_wakes, _) = wait_counters(ws_svc);
        let (_, cli_wakes, _) = wait_counters(ws_cli);
        assert!(
            svc_wakes >= 1,
            "service waits must wake via the request listener's fd \
             (0 = services are silently unwaited, left to the pump cap)"
        );
        assert!(
            cli_wakes >= 1,
            "client waits must wake via the reply listener's fd \
             (0 = clients are silently unwaited, left to the pump cap)"
        );

        assert_eq!(rmw_destroy_wait_set(ws_svc), RMW_RET_OK);
        assert_eq!(rmw_destroy_wait_set(ws_cli), RMW_RET_OK);
        assert_eq!(rmw_destroy_client(node, client), RMW_RET_OK);
        assert_eq!(rmw_destroy_service(node, service), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The 20ms block-cap pin: TRANSIENT_LOCAL history must reach a late
/// joiner while the only rmw_wait in the process is PARKED on an
/// unrelated, silent topic. The parked thread's ≤20ms wakeups are the
/// ONLY pump in this test (the main thread never calls rmw_wait) — an
/// uncapped block starves the late joiner deterministically.
#[test]
#[serial]
fn transient_local_pump_still_delivers_while_a_taker_is_parked() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevF{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_f_{suffix}"));
        let qos_tl = {
            let mut q = default_qos();
            q.durability = ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
            q.depth = 4;
            q
        };
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();

        // Latched publisher, idle after one publish.
        let tl_topic = CString::new(format!("/rmw_wev/f_tl/{suffix}")).expect("topic");
        let publisher = rmw_create_publisher(node, ts, tl_topic.as_ptr(), &qos_tl, &pub_opts);
        assert!(!publisher.is_null());
        let msg = CPoint {
            x: 7.0,
            y: 8.0,
            z: 9.0,
        };
        assert_eq!(
            rmw_publish(
                publisher,
                &msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );

        // A silent, unrelated topic to park on.
        let quiet_topic = CString::new(format!("/rmw_wev/f_quiet/{suffix}")).expect("topic");
        let qos = default_qos();
        let quiet_sub = rmw_create_subscription(node, ts, quiet_topic.as_ptr(), &qos, &sub_opts);
        assert!(!quiet_sub.is_null());
        let quiet_pub = rmw_create_publisher(node, ts, quiet_topic.as_ptr(), &qos, &pub_opts);
        assert!(!quiet_pub.is_null());
        let ws = rmw_create_wait_set(context, 8);
        // A long timeout: the waiter is the only pump here, so it must still be
        // parked when the late joiner has been served, however long a stalled
        // runner takes to get there. The test ends it by publishing on its topic.
        let handle = wait_on_sub_in_thread((*quiet_sub).data, ws, Duration::from_secs(30));
        std::thread::sleep(Duration::from_millis(50)); // let it park

        // Late joiner on the latched topic. History delivery is driven by
        // the PARKED thread's pump — nothing here pumps.
        let late_sub = rmw_create_subscription(node, ts, tl_topic.as_ptr(), &qos_tl, &sub_opts);
        assert!(!late_sub.is_null());
        let deadline = Instant::now() + Duration::from_secs(30);
        let mut out = CPoint::default();
        let mut taken = false;
        while Instant::now() < deadline {
            assert_eq!(
                rmw_take(
                    late_sub,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            if taken {
                break;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        assert!(
            taken,
            "TRANSIENT_LOCAL history must reach the late joiner while the \
             only waiter is parked — the ≤20ms block cap is what keeps the \
             pump alive (an uncapped block starves this)"
        );
        assert_eq!(out, msg);

        // The quiet topic has not fired: the waiter is still parked on it.
        assert!(
            !handle.is_finished(),
            "the quiet topic never fires, so the parked waiter must still be waiting"
        );
        let quiet_msg = CPoint {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        };
        assert_eq!(
            rmw_publish(
                quiet_pub,
                &quiet_msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        let (ret, ready) = handle.join().expect("parked thread");
        assert_eq!(
            ret, RMW_RET_OK,
            "publishing on the quiet topic ends the wait"
        );
        assert!(ready);

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, quiet_pub), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, quiet_sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, late_sub), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A net zero listener swap on a LATCHED publisher still reaches the
/// REPLACEMENT joiner.
///
/// `rmw_wait`'s pump is the only thing that services a TRANSIENT_LOCAL
/// publisher which published its sample and went quiet, and it used to call
/// `check_subscriber_events`, the publish-path drain. That drain is armed by a
/// change in the listener COUNT and spent in CALLS, and this interleaving
/// defeats both:
///
/// 1. the first joiner attaches and is serviced by the pump;
/// 2. the arming is spent down to zero (asserted, so the stage is real) and the
///    joiner is destroyed while a replacement is created with no pump in
///    between, so the live count returns to the one the gate RECORDED
///    (asserted) and its edge never fires;
/// 3. the replacement's `SubscriberConnected` sits in the publisher's listener
///    with nothing armed to drain it.
///
/// A publisher that keeps sending does not care: iceoryx2's own `send_sample`
/// calls `update_connections`, which delivers the retained history to every
/// newly connected subscriber. A latched publisher never sends again, so the
/// pump is all there is, and with the publish-path drain the replacement was
/// stranded for the life of the process. The pump drives `pump_history_at`
/// instead, whose deadline covers exactly this case; restore the publish-path
/// drain at that call site and this arm fails.
#[test]
#[serial]
fn a_net_zero_listener_swap_on_a_latched_publisher_still_reaches_the_replacement() {
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevG{suffix}"));
        let (_context, node, _opts) = setup_node(&format!("wev_g_{suffix}"));
        let qos_tl = {
            let mut q = default_qos();
            q.durability = ffi::RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
            q.depth = 4;
            q
        };
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();

        // Latched publisher, idle after one publish.
        let topic = CString::new(format!("/rmw_wev/g_swap/{suffix}")).expect("topic");
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos_tl, &pub_opts);
        assert!(!publisher.is_null());
        let msg = CPoint {
            x: 11.0,
            y: 12.0,
            z: 13.0,
        };
        assert_eq!(
            rmw_publish(
                publisher,
                &msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );

        // The publisher's own gate state through the transport's `test-helpers`
        // seams: the arming, the LIVE listener count, and the count the gate last
        // RECORDED. The third is the one the edge compares against, so a stage
        // that means to hold the count still reads it rather than taking a second
        // live read and comparing two reads of the same thing.
        let data = &*((*publisher).data as *const rmw_cerulion::runtime::PublisherData);
        let gate = || {
            let inner = data.inner.lock().unwrap_or_else(|e| e.into_inner());
            (
                inner.publisher.self_drains_armed_for_test(),
                inner.publisher.event_listener_count_for_test(),
                inner.publisher.last_listener_count_for_test(),
            )
        };
        // Pump calls that really CLAIMED their interval. A loop whose every call
        // was refused by the 20ms throttle, or by an uninitialised runtime, would
        // otherwise read the same as one that pumped and delivered nothing. It
        // does not prove a publisher was reached: the pump `try_lock`s each one.
        let mut pumps = 0_u32;
        let mut pump = || {
            if rmw_cerulion::runtime::pump_publisher_events() {
                pumps += 1;
            }
        };

        // Stage 1: the first joiner is serviced BY THE PUMP.
        let first = rmw_create_subscription(node, ts, topic.as_ptr(), &qos_tl, &sub_opts);
        assert!(!first.is_null());
        let mut served_first = false;
        let deadline = Instant::now() + Duration::from_secs(30);
        while Instant::now() < deadline {
            pump();
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    first,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            if taken {
                assert_eq!(out, msg);
                served_first = true;
                break;
            }
            // Longer than the pump's own throttle, so every iteration really
            // pumps instead of being refused as too soon.
            std::thread::sleep(Duration::from_millis(25));
        }
        assert!(
            served_first,
            "the pump must deliver the latched sample to the FIRST joiner, or the \
             swap below is staged on a publisher that never worked"
        );

        // Wait for the arming to read zero, then swap IMMEDIATELY: the idle
        // deadline re-arms a small budget every interval, so zero is a state to
        // arrive at and use, not one to expect to find at an arbitrary moment. On
        // the fixed path this reads zero on the first check, because the drain
        // that served the first joiner observed its transition and zeroed the
        // budget there. Spendability itself is pinned in
        // `pump_history_quiescent_test`, not here.
        let mut spent = false;
        for _ in 0..200 {
            if gate().0 == 0 {
                spent = true;
                break;
            }
            pump();
            std::thread::sleep(Duration::from_millis(25));
        }
        assert!(
            spent,
            "the arming must read zero before the swap, or the budget left over \
             serves the replacement and nothing below tells the deadline apart \
             from a publisher that was still armed"
        );

        // Stage 2: the swap, with NO pump between the destroy and the create, so
        // the gate never observes the count dip. Microseconds pass here against a
        // quarter second deadline, so the arming cannot come back inside it.
        assert_eq!(rmw_destroy_subscription(node, first), RMW_RET_OK);
        let second = rmw_create_subscription(node, ts, topic.as_ptr(), &qos_tl, &sub_opts);
        assert!(!second.is_null());
        let (armed_after_swap, live_after_swap, recorded_after_swap) = gate();
        assert_eq!(
            live_after_swap, recorded_after_swap,
            "the swap must leave the live listener count equal to the one the gate \
             RECORDED, or its edge fires on the next pass and the deadline is \
             untested"
        );
        assert_eq!(
            armed_after_swap, 0,
            "the swap must leave nothing armed, or the budget serves the \
             replacement and the deadline is untested"
        );

        // Stage 3: only the idle deadline can serve the replacement now.
        let mut served_second = false;
        let mut out = CPoint::default();
        let deadline = Instant::now() + Duration::from_secs(30);
        while Instant::now() < deadline {
            pump();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    second,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            if taken {
                served_second = true;
                break;
            }
            std::thread::sleep(Duration::from_millis(25));
        }
        assert!(
            served_second,
            "the replacement joiner must receive the latched sample: the count \
             edge cannot fire on a net zero swap and the arming is spent, so the \
             pump's idle deadline is the only thing left to drain the queued \
             SubscriberConnected"
        );
        assert_eq!(out, msg);
        assert!(
            pumps > 0,
            "no pump call actually ran: every one was refused by the throttle or \
             by an uninitialised runtime, so the delivery above came from \
             something this arm does not name"
        );

        assert_eq!(rmw_destroy_subscription(node, second), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The kill-switch: `CERULION_RMW_EVENT_WAIT=off` restores the
/// sleep-poll — the functional round trip still works, and the wait
/// NEVER enters the fd block (`fd_blocks == 0`). Runs with a NONZERO
/// shared spin knob and the park's auto default, so the zero
/// spin/park/ladder asserts below are discriminating rather than
/// vacuous (folds the deleted per-knob purity tests: the legacy loop is
/// restored VERBATIM — no spin, no park, no doorbell pages, and no
/// ladder state, `block_rung_us == 0` because the ready-return reset is
/// gated on the event path).
#[test]
#[serial]
fn kill_switch_restores_the_sleep_poll() {
    let _kill = EnvVarGuard::set("CERULION_RMW_EVENT_WAIT", "off");
    // A nonzero spin budget the kill-switch must IGNORE (spin_probes == 0
    // below would be vacuous under the park-first default of unset).
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "50");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevG{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_g_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/g/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        // A timeout far past the sleep below: the publish ends the wait, so a stalled
        // runner cannot use the timeout up first.
        let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(30));
        std::thread::sleep(Duration::from_millis(50));
        let msg = CPoint {
            x: 3.0,
            y: 2.0,
            z: 1.0,
        };
        assert_eq!(
            rmw_publish(
                publisher,
                &msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        let (ret, ready) = handle.join().expect("wait thread");
        assert_eq!(ret, RMW_RET_OK, "sleep-poll mode must still wake on data");
        assert!(ready);
        let mut out = CPoint::default();
        let mut taken = false;
        assert_eq!(
            rmw_take(
                subscription,
                &mut out as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(taken);
        assert_eq!(out, msg);

        let (blocks, _, _) = wait_counters(ws);
        assert_eq!(
            blocks, 0,
            "with the kill-switch off the wait must never enter the fd block"
        );
        // Kill-switch purity: OFF restores the legacy loop VERBATIM — no
        // spin either (CERULION_LIVE_SPIN_US is ignored on this path,
        // and it is set to 50 above precisely so this is discriminating).
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(
            data.spin_probes.load(Ordering::Relaxed),
            0,
            "the kill-switch must disable the spin front too (probe + sleep only)"
        );
        // …and no ladder state, no park tier, no doorbell pages: the Sleep
        // arm never consults the ladder, the ready-return reset is gated on
        // the event path, and `use_park_cfg` is too.
        assert_eq!(
            data.block_rung_us(),
            0,
            "the kill-switch path must never arm the ladder"
        );
        assert_eq!(
            data.park_blocks.load(Ordering::Relaxed),
            0,
            "the kill-switch path must never park"
        );
        assert_eq!(
            data.doorbell_topics(),
            0,
            "the kill-switch path must not map doorbell pages"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A wait with NO entities is a bounded sleep to its deadline — never an
/// early return, never a spin (poll on an empty snapshot degrades to a
/// plain sleep inside the 20ms cap loop).
#[test]
#[serial]
fn a_wait_with_no_entities_spends_its_timeout() {
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_h_{suffix}"));
        let ws = rmw_create_wait_set(context, 4);
        let timeout = ffi::rmw_time_t {
            sec: 0,
            nsec: 100_000_000,
        };
        let start = Instant::now();
        let ret = rmw_wait(
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &timeout,
        );
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert!(
            start.elapsed() >= Duration::from_millis(100),
            "an empty wait must spend its timeout"
        );
        assert!(
            start.elapsed() < Duration::from_secs(5),
            "…and return promptly after it"
        );
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Run `rmw_wait` on ONE subscription on the CALLING thread; returns
/// (ret, ready).
unsafe fn wait_on_sub(
    sub_data: *mut c_void,
    ws: *mut ffi::rmw_wait_set_t,
    timeout: Duration,
) -> (ffi::rmw_ret_t, bool) {
    let mut sub_ptrs = [sub_data];
    let mut subs = ffi::rmw_subscriptions_t {
        subscriber_count: 1,
        subscribers: sub_ptrs.as_mut_ptr(),
    };
    let t = ffi::rmw_time_t {
        sec: timeout.as_secs(),
        nsec: u64::from(timeout.subsec_nanos()),
    };
    let ret = rmw_wait(
        &mut subs,
        std::ptr::null_mut(),
        std::ptr::null_mut(),
        std::ptr::null_mut(),
        std::ptr::null_mut(),
        ws,
        &t,
    );
    (ret, !sub_ptrs[0].is_null())
}

/// The degraded arm (the busy-spin class): a listener whose
/// notification drain FAILS while its fd stays readable must NOT be
/// blocked on. Arranged for real, not simulated: the sticky drain fault
/// makes `rmw_take` skip its own stale-event drain, so after
/// publish → take the SentSample notification is still queued (fd
/// READABLE) while the sample is gone (probe NOT ready) — the exact shape
/// that turns a level-triggered `poll(2)` wait into a spin. A wait on that
/// subscription must time out by sleep pacing: `fd_blocks == 0`,
/// `fd_wakes == 0`, the call counted in `degraded_waits`, the latch's
/// unconditional total advanced; and once the fault clears the very next
/// call is back on the fd path. Mutant: ignore `degraded` in
/// `block_strategy` ⇒ the readable fd fires the block instantly on every
/// iteration and `fd_wakes` explodes.
#[test]
#[serial]
fn a_failing_listener_drain_degrades_to_sleep_pacing_never_a_spin() {
    // Pin the fd tier explicitly: the heal-phase assert reads `fd_blocks`,
    // which the Linux park tier would leave at 0.
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevI{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_i_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/i/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        // The seam is process-wide (the subscriber's layout is ABI-pinned, so
        // it cannot carry a per-instance flag); disarm on every exit path.
        struct DrainFaultGuard;
        impl Drop for DrainFaultGuard {
            fn drop(&mut self) {
                cerulion_core::transport::subscriber::fault_inject_drain_events_err_for_test(false);
            }
        }
        let _disarm = DrainFaultGuard;
        let arm = |armed: bool| {
            cerulion_core::transport::subscriber::fault_inject_drain_events_err_for_test(armed);
        };
        arm(true);

        // Publish, then take: with the drain faulted the take leaves the
        // notification queued while consuming the sample.
        let msg = CPoint {
            x: 1.5,
            y: 2.5,
            z: 3.5,
        };
        assert_eq!(
            rmw_publish(
                publisher,
                &msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        let mut out = CPoint::default();
        let mut taken = false;
        assert_eq!(
            rmw_take(
                subscription,
                &mut out as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(
            taken,
            "the sample must still be delivered under the drain fault"
        );
        assert_eq!(out, msg);

        // Degraded wait #1: readable fd, nothing ready ⇒ TIMEOUT by pacing.
        let start = Instant::now();
        let (ret, ready) = wait_on_sub((*subscription).data, ws, Duration::from_millis(300));
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert!(!ready);
        assert!(
            start.elapsed() >= Duration::from_millis(250),
            "a degraded wait must still spend its timeout"
        );
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(
            data.fd_blocks.load(Ordering::Relaxed),
            0,
            "a degraded call must never enter the fd block (a readable fd \
             nobody can drain re-fires every block — a tight spin)"
        );
        assert_eq!(data.fd_wakes.load(Ordering::Relaxed), 0);
        assert_eq!(
            data.degraded_waits.load(Ordering::Relaxed),
            1,
            "the call is counted as degraded"
        );
        assert!(
            data.drain_failure_count() >= 1,
            "the latch's unconditional total must record the failure"
        );

        // Degraded wait #2: counted per CALL, still no fd block.
        let (ret, _) = wait_on_sub((*subscription).data, ws, Duration::from_millis(100));
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(data.degraded_waits.load(Ordering::Relaxed), 2);
        assert_eq!(data.fd_blocks.load(Ordering::Relaxed), 0);

        // Heal: the next call drains cleanly and is back on the fd path.
        arm(false);
        let (ret, _) = wait_on_sub((*subscription).data, ws, Duration::from_millis(100));
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(
            data.degraded_waits.load(Ordering::Relaxed),
            2,
            "a healthy call is not degraded"
        );
        assert!(
            data.fd_blocks.load(Ordering::Relaxed) >= 1,
            "once the drain heals the fd path resumes on the very next call"
        );
        assert_eq!(
            data.fd_wakes.load(Ordering::Relaxed),
            0,
            "the healed drain emptied the queue — no stale wake"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The spin front: with a generous budget a publish landing
/// shortly after wait entry is caught in USER SPACE — `spin_wakes`
/// accumulates across rounds (a build without the spin scores 0) and
/// `spin_probes` proves the front ran. Cumulative, not per-round: a round
/// whose publish lands before the waiter's first probe is a legitimate
/// ready-return, and under load one could outlast the budget and block.
#[test]
#[serial]
fn the_spin_front_catches_an_imminent_publish() {
    // The cap itself (100 ms) — also exercises the at-cap admit.
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "100000");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevJ{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_j_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/j/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        for round in 0..10u32 {
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
            std::thread::sleep(Duration::from_millis(10));
            let msg = CPoint {
                x: f64::from(round),
                y: 0.5,
                z: -0.5,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(ret, RMW_RET_OK, "round {round}");
            assert!(ready, "round {round}");
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(out, msg);
        }

        let data = &*((*ws).data as *const WaitSetData);
        assert!(
            data.spin_probes.load(Ordering::Relaxed) >= 1,
            "the spin front must have run"
        );
        assert!(
            data.spin_wakes.load(Ordering::Relaxed) >= 1,
            "across 10 rounds at least one publish must be caught by the spin \
             (0 = the spin front is inert)"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =====================================================================
// The adaptive block ladder
// =====================================================================

/// Ladder pin (i) — ping-pong stays on the FIRST rung: every round's
/// publish arrives well inside the idleness threshold, so each wake resets
/// the ladder (`block_rung_resets >= rounds`) and the rung is back at the
/// first one (200 µs) after the last wake. `block_backoffs` is PRINTED,
/// not asserted zero: the threshold is the fixed internal 50 empties
/// (~10 ms at the first rung — the raise-it-for-the-test knob is gone),
/// so a loaded runner descheduling the publisher >10 ms can legitimately
/// buy a backoff mid-run; the property under test is that traffic RETURNS
/// the ladder to the first rung, which holds for any N. Runs under
/// `CERULION_MONITOR_WAIT=0` so `fd_blocks` pins the same (fd) tier on
/// every platform.
#[test]
#[serial]
fn ping_pong_traffic_keeps_the_block_ladder_on_its_first_rung() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevK{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_k_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/k/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        const ROUNDS: u32 = 20;
        for round in 0..ROUNDS {
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
            // Ping-pong cadence: the "reply" lands within a few first-rung
            // blocks (1 ms ≈ 5 blocks at the 200 µs first rung — far under
            // the 50-empty threshold), so the waiter really BLOCKS at the
            // first rung before it wakes, rather than finding the sample at
            // its very first probe.
            std::thread::sleep(Duration::from_millis(1));
            let msg = CPoint {
                x: f64::from(round),
                y: 1.0,
                z: 2.0,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(ret, RMW_RET_OK, "round {round}");
            assert!(ready);
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(out, msg);
        }

        let data = &*((*ws).data as *const WaitSetData);
        let resets = data.block_rung_resets.load(Ordering::Relaxed);
        let backoffs = data.block_backoffs.load(Ordering::Relaxed);
        eprintln!(
            "ladder(i) ping-pong: rounds={ROUNDS} block_rung_resets={resets} \
             block_backoffs={backoffs} fd_blocks={} fd_wakes={}",
            data.fd_blocks.load(Ordering::Relaxed),
            data.fd_wakes.load(Ordering::Relaxed)
        );
        assert!(
            resets >= u64::from(ROUNDS),
            "every ready-return must reset the ladder (got {resets} resets over {ROUNDS} rounds)"
        );
        assert_eq!(
            data.block_rung_us(),
            200,
            "after the last wake the ladder must be back at the first rung — \
             whatever a mid-run stall bought ({backoffs} backoffs along the \
             way), the wake resets it"
        );
        assert!(
            data.fd_blocks.load(Ordering::Relaxed) >= 1,
            "the waiter must actually have blocked (at the first rung) across the rounds"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Ladder pin (ii): an IDLE wait set doubles its rung after 50 empty
/// blocks on a silent topic. In the first 250 ms wait the number
/// of kernel blocks — `fd_blocks + park_blocks`: on Linux a subscription-
/// only wait set maps its bell (the consumer-side open creates the page)
/// and PARKS, elsewhere it blocks on the fd; the ladder bounds both tiers
/// identically — stays FAR below the flat-100 µs count (2500 here):
/// the ladder's schedule is 50 empties at the first rung, a handful of
/// doublings, then the 20 ms cap ≈ 70 blocks. Asserted `< 500` — a
/// CPU-cost pin with a generous bound, not a wall band.
#[test]
#[serial]
fn an_idle_wait_set_climbs_the_ladder_and_stops_burning_wakeups() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // Park FORCED on so the Linux `park_yields` arm below is meaningful on
    // x86 CI too (the x86 default is no park); the ladder bounds both
    // tiers identically, so the block-count pin is tier-agnostic.
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "1");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevL{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_l_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/l/{suffix}")).expect("topic");
        let qos = default_qos();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let ws = rmw_create_wait_set(context, 8);

        let wait = Duration::from_millis(250);
        let start = Instant::now();
        let (ret, ready) = wait_on_sub((*subscription).data, ws, wait);
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert!(!ready);
        assert!(start.elapsed() >= Duration::from_millis(200));

        let data = &*((*ws).data as *const WaitSetData);
        let backoffs = data.block_backoffs.load(Ordering::Relaxed);
        let blocks = blocks_entered(ws);
        eprintln!(
            "ladder(ii) idle 250ms: blocks={blocks} block_backoffs={backoffs} \
             timeout_wakes={} (flat 100µs would be ~2500)",
            data.timeout_wakes.load(Ordering::Relaxed)
        );
        assert!(
            blocks < 500,
            "the ladder must cut the idle wakeup count well below the flat-100µs \
             2500 (got {blocks} blocks in 250ms)"
        );
        assert!(blocks >= 1, "…while still having blocked at all");
        // The park is OS-cooperative: on Linux this subscription-only set
        // parks under the forced hatch (the consumer-side open creates the
        // bell page) and every timed-out slice must have yielded the core;
        // off Linux the park is stubbed.
        let yields = data.park_yields.load(Ordering::Relaxed);
        if cfg!(target_os = "linux") {
            assert!(
                yields >= 1,
                "the call's park must yield the core per timed-out slice (got {yields})"
            );
        } else {
            assert_eq!(yields, 0, "no park off Linux ⇒ no yields");
        }

        // A descheduled waiter can return with fewer than 50 empty blocks
        // in the first window. Keep that window's wake count above, then
        // exercise the backoff by giving this same idle set 50 empty blocks.
        const FIRST_BACKOFF_EMPTIES: u64 = 50;
        for _ in 0..7 {
            if data.consecutive_empty() >= FIRST_BACKOFF_EMPTIES {
                break;
            }
            let (ret, ready) = wait_on_sub((*subscription).data, ws, wait);
            assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
            assert!(!ready);
        }
        assert!(
            data.consecutive_empty() >= FIRST_BACKOFF_EMPTIES,
            "the idle wait set did not get enough empty blocks to judge its backoff"
        );
        assert!(
            data.block_backoffs.load(Ordering::Relaxed) > 0,
            "an idle wait set must back off (got 0 backoffs)"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Process CPU (user + system) consumed so far, from `getrusage(RUSAGE_SELF)`.
fn process_cpu() -> Duration {
    // SAFETY: `getrusage` writes one `rusage` into the zeroed local.
    let ru = unsafe {
        let mut ru: libc::rusage = std::mem::zeroed();
        assert_eq!(libc::getrusage(libc::RUSAGE_SELF, &mut ru), 0);
        ru
    };
    let tv = |t: libc::timeval| {
        Duration::from_secs(t.tv_sec as u64) + Duration::from_micros(t.tv_usec as u64)
    };
    tv(ru.ru_utime) + tv(ru.ru_stime)
}

/// An IDLE subscriber at the SHIPPED park default must not hold a core.
/// The set is the shape `perf_test` and every rclcpp executor build: one
/// subscription whose topic has a publisher, so the topic doorbell is
/// mapped and the park tier is armed. One `rmw_wait` call then idles for a
/// fixed 1 s window with no publish, and the process CPU over that window
/// is measured with `getrusage`. A park held through every block of the
/// call measured 1.00 s of CPU per 1 s window on aarch64; the kernel fd
/// block measured 0.006 s. Bound: under 20 %
/// of one core, roughly ten times what the kernel-block path measures and
/// a fifth of the regression's cost.
#[test]
#[serial]
fn an_idle_subscriber_at_the_default_park_does_not_hold_a_core() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // The platform default, whatever the caller's environment says.
    let _park = MonitorWaitUnset::new();
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevI{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_i_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/i/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        // The publisher arms the topic doorbell on Linux, which is what
        // arms the park allowance for the wait below.
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        const WINDOW: Duration = Duration::from_secs(1);
        let cpu0 = process_cpu();
        let start = Instant::now();
        let (ret, ready) = wait_on_sub((*subscription).data, ws, WINDOW);
        let wall = start.elapsed();
        let cpu = process_cpu().saturating_sub(cpu0);
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert!(!ready);
        let share = cpu.as_secs_f64() / wall.as_secs_f64();
        let data = &*((*ws).data as *const WaitSetData);
        eprintln!(
            "idle subscriber: cpu={cpu:?} wall={wall:?} share={share:.3} \
             doorbell_topics={} park_blocks={} park_yields={} fd_blocks={}",
            data.doorbell_topics(),
            data.park_blocks.load(Ordering::Relaxed),
            data.park_yields.load(Ordering::Relaxed),
            data.fd_blocks.load(Ordering::Relaxed),
        );
        // On aarch64 Linux the default parks, so the window must have
        // entered the park tier: a doorbell that never mapped would pass
        // the CPU bound without parking at all.
        if cfg!(all(target_os = "linux", target_arch = "aarch64")) {
            assert_eq!(
                data.doorbell_topics(),
                1,
                "the topic doorbell must be mapped"
            );
            assert!(
                data.park_blocks.load(Ordering::Relaxed) >= 1,
                "the call must have parked its first block"
            );
        }
        assert!(
            share < 0.20,
            "an idle subscriber used {share:.3} of a core over {wall:?} \
             ({cpu:?} of CPU); the park must hand an idle wait to the kernel block"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Ladder pin (iii) — a publish AFTER backoff still wakes promptly via the
/// fd. Each round: the waiter idles long enough to climb to the 20 ms cap
/// (`block_backoffs` grows), then a publish must return inside a
/// hang guard (< 5 s after the publish, against the waiter's own 10 s timeout) and
/// reset the ladder. That the wake is an fd and not the cap timer is the fd-wake
/// count's job, not the clock's. The fd-wake count is asserted
/// CUMULATIVELY: `1 <= fd_wakes delta <= rounds` — at least one round's
/// wake rode the fd (a single publish can land in the tens-of-µs loop-head
/// window between two cap blocks and be seen by the probe instead, a
/// legitimate ready-return), and never MORE than one per round (a
/// level-readable residue would re-fire the block, the busy-spin class).
#[test]
#[serial]
fn a_publish_after_backoff_still_wakes_promptly_through_the_fd() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // This is the fd-tier promptness pin — the Linux park tier would serve
    // the wake through the doorbell and leave `fd_wakes` at 0.
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevM{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_m_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/m/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);

        const ROUNDS: u64 = 3;
        let mut fastest_wake = Duration::MAX;
        let wakes_at_start = data.fd_wakes.load(Ordering::Relaxed);
        for round in 0..ROUNDS {
            let backoffs_before = data.block_backoffs.load(Ordering::Relaxed);
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(10));
            // Idle past the threshold and up to the cap (50 × 100 µs + 8
            // doublings ≈ 45 ms); 300 ms is plenty.
            std::thread::sleep(Duration::from_millis(300));
            let backoffs_idle = data.block_backoffs.load(Ordering::Relaxed);
            assert!(
                backoffs_idle > backoffs_before,
                "round {round}: the waiter must have backed off before the publish"
            );

            let msg = CPoint {
                x: 9.0 + round as f64,
                y: 8.0,
                z: 7.0,
            };
            let published_at = Instant::now();
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            let woke_after = published_at.elapsed();
            eprintln!(
                "ladder(iii) round {round}: backoffs_during_idle={} woke_after={woke_after:?} \
                 fd_wakes_so_far={} block_rung_resets={}",
                backoffs_idle - backoffs_before,
                data.fd_wakes.load(Ordering::Relaxed) - wakes_at_start,
                data.block_rung_resets.load(Ordering::Relaxed)
            );
            assert_eq!(ret, RMW_RET_OK, "round {round}");
            assert!(ready);
            fastest_wake = fastest_wake.min(woke_after);
            assert!(
                data.block_rung_resets.load(Ordering::Relaxed) > round,
                "round {round}: the wake must reset the ladder"
            );

            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(out, msg);
        }

        // A machine that pauses makes one round late; a late wake makes all of them late.
        assert!(
            fastest_wake < Duration::from_millis(50),
            "a backed-off waiter must still wake on the fd, not the cap timer (the fastest \
             of {ROUNDS} rounds woke {fastest_wake:?} after the publish)"
        );
        let fd_wake_delta = data.fd_wakes.load(Ordering::Relaxed) - wakes_at_start;
        assert!(
            fd_wake_delta >= 1,
            "across {ROUNDS} rounds at least one post-backoff publish must wake through \
             the fd (0 = the cap rung is not fd-armed)"
        );
        assert!(
            fd_wake_delta <= ROUNDS,
            "never more than one fd wake per publish (got {fd_wake_delta} over {ROUNDS} \
             rounds — a level-readable residue re-firing the block)"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =====================================================================
// Spin once per call; the recovery-spin bound
// =====================================================================

/// The shared knob: the spin ceiling is per call, but
/// an idle executor calls `rmw_wait` in a LOOP — at the shared
/// `CERULION_LIVE_SPIN_US` cap (100 ms, safe on the native loop's
/// imminence-gated spin) every idle iteration would burn a full
/// busy-probe before its first block, so the per-call bound alone bounds no
/// cumulative idle CPU. The entry spin is therefore armed only by a
/// PRODUCTIVE previous call: N consecutive empty waits run exactly ONE
/// spin phase (the fresh wait set's first call), a delivered message
/// re-arms, and the call after it spins again. Mutant: drop the disarm ⇒
/// one phase per idle call (N total).
#[test]
#[serial]
fn an_idle_executor_spins_once_per_idle_period_not_per_call() {
    // The cap itself — the value under test.
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "100000");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevN{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_n_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/n/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);

        // N consecutive EMPTY waits: only the FIRST (fresh, armed) spins.
        const IDLE_CALLS: u32 = 5;
        for call in 0..IDLE_CALLS {
            let (ret, _) = wait_on_sub((*subscription).data, ws, Duration::from_millis(60));
            assert_eq!(ret, ffi::RMW_RET_TIMEOUT, "idle call {call}");
        }
        let phases = data.spin_phases.load(Ordering::Relaxed);
        eprintln!(
            "idle-period spin: idle_calls={IDLE_CALLS} spin_phases={phases} spin_probes={}",
            data.spin_probes.load(Ordering::Relaxed)
        );
        assert_eq!(
            phases, 1,
            "across {IDLE_CALLS} consecutive empty waits the spin must run exactly \
             ONCE (the fresh wait set's first call) — one phase per idle CALL means \
             the per-call ceiling bounds no cumulative idle CPU (got {phases})"
        );

        // A DELIVERED message re-arms: the delivered call itself is still
        // disarmed (its predecessor was empty), the call AFTER it spins.
        let msg = CPoint {
            x: 7.0,
            y: 8.0,
            z: 9.0,
        };
        assert_eq!(
            rmw_publish(
                publisher,
                &msg as *const _ as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        let (ret, ready) = wait_on_sub((*subscription).data, ws, Duration::from_secs(2));
        assert_eq!(ret, RMW_RET_OK);
        assert!(ready);
        let mut out = CPoint::default();
        let mut taken = false;
        assert_eq!(
            rmw_take(
                subscription,
                &mut out as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(taken);
        assert_eq!(
            data.spin_phases.load(Ordering::Relaxed),
            1,
            "the delivered call itself is disarmed (its predecessor was empty)"
        );
        let (ret, _) = wait_on_sub((*subscription).data, ws, Duration::from_millis(60));
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert_eq!(
            data.spin_phases.load(Ordering::Relaxed),
            2,
            "the call AFTER a delivered one must spin again (the re-arm proof)"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The post-wake recovery spin is bounded at ONE per call. A readable
/// doorbell does not guarantee the probe finds anything — here the guard's
/// doorbell is RUNG six times without a trigger (`Doorbell::ring` on the
/// public state), each ring waking the block
/// (`fd_wakes` counts them) with nothing ready. Per call the spin may run
/// on entry and at most ONCE more after such a wake: `spin_phases <= 2`.
/// Mutant: re-arming the recovery spin on every fd wake scores one phase
/// per ring (8 here) and fails.
#[test]
#[serial]
fn notification_without_readiness_never_re_enters_the_spin_more_than_once_per_call() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "50");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_q_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        assert!(!gc.is_null());
        let ws = rmw_create_wait_set(context, 4);
        let data = &*((*ws).data as *const WaitSetData);

        let gc_addr = (*gc).data as usize;
        let ws_addr = ws as usize;
        let handle = std::thread::spawn(move || {
            let mut gc_ptrs = [gc_addr as *mut c_void];
            let mut guards = ffi::rmw_guard_conditions_t {
                guard_condition_count: 1,
                guard_conditions: gc_ptrs.as_mut_ptr(),
            };
            let timeout = ffi::rmw_time_t { sec: 10, nsec: 0 };
            let ret = rmw_wait(
                std::ptr::null_mut(),
                &mut guards,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws_addr as *mut ffi::rmw_wait_set_t,
                &timeout,
            );
            (ret, !gc_ptrs[0].is_null())
        });

        // Each ring lands INSIDE a fresh block (see `await_fresh_block`): the
        // ladder resets to the first rung on every fd wake, so the sync is
        // what keeps a ring from being drained in the loop-head window.
        const RINGS: u64 = 6;
        // A notification with nothing ready: ring the wait set's own guard
        // wake channel directly, without setting the guard's flag.
        let ring_untriggered = || data.ring_guard_wake_for_test();
        let mut seen = blocks_entered(ws);
        for _ in 0..RINGS {
            seen = await_fresh_block(ws, seen);
            ring_untriggered(); // a notification with NOTHING ready
                                // Let the wake be served before the next sync (a ring racing
                                // the previous wake's drain would coalesce into one fd wake).
            std::thread::sleep(Duration::from_millis(5));
        }
        await_fresh_block(ws, blocks_entered(ws));
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let (ret, ready) = handle.join().expect("wait thread");
        assert_eq!(ret, RMW_RET_OK);
        assert!(ready);

        let fd_wakes = data.fd_wakes.load(Ordering::Relaxed);
        let phases = data.spin_phases.load(Ordering::Relaxed);
        eprintln!("spin-bound: rings={RINGS} fd_wakes={fd_wakes} spin_phases={phases}");
        // Floor at half the rings: a ring can still be lost to a >rung
        // deschedule of THIS thread between the sync and the ring (the
        // loaded-runner class); a doorbell-less snapshot scores 0 regardless.
        assert!(
            fd_wakes >= RINGS / 2,
            "the untriggered rings must have woken the block (got {fd_wakes} fd wakes \
             for {RINGS} rings; 0 = guard doorbells are not in the fd snapshot)"
        );
        assert!(
            phases <= 2,
            "the spin may run on entry and at most ONCE more after a wake per call \
             (got {phases} phases for {fd_wakes} fd wakes)"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// An EMPTY wait set (no subscriptions/guards/services/clients) can never
/// observe readiness, so the spin must not run on it at all — an unguarded
/// 200 ms empty wait at the 100 ms cap measures ~480k probes
/// and ~100 ms of thread CPU. Pin: at the cap budget, an empty wait
/// returns TIMEOUT at the requested wall with `spin_phases == 0` and
/// `spin_probes == 0`; the CONTROL is the same budget with one (untriggered)
/// guard attached, which must spin (`spin_phases >= 1`) — so the pin cannot
/// pass on a build whose spin is simply broken. Mutant: resolving the
/// budget without the attached-entity gate scores 1 phase on the empty arm.
#[test]
#[serial]
fn an_empty_wait_never_spins_under_a_nonzero_budget() {
    // The cap: the most an attacker-shaped knob can ask for.
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "100000");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_r_{suffix}"));
        let ws = rmw_create_wait_set(context, 4);
        let data = &*((*ws).data as *const WaitSetData);

        // Empty arm.
        let timeout = ffi::rmw_time_t {
            sec: 0,
            nsec: 200_000_000,
        };
        let start = Instant::now();
        let ret = rmw_wait(
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &timeout,
        );
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert!(
            start.elapsed() >= Duration::from_millis(150),
            "an empty wait must still spend its timeout"
        );
        let phases = data.spin_phases.load(Ordering::Relaxed);
        let probes = data.spin_probes.load(Ordering::Relaxed);
        eprintln!("empty-spin: spin_phases={phases} spin_probes={probes}");
        assert_eq!(phases, 0, "an empty wait set must never enter the spin");
        assert_eq!(probes, 0, "…and must run no probe at all");

        // Control: one attached (untriggered) guard under the same budget
        // MUST spin — the empty-arm zero is a decision, not a broken spin.
        // On a FRESH wait set: the empty arm above ended EMPTY and so
        // DISARMED `ws`'s next entry spin (the across-calls idle bound —
        // pinned by `an_idle_executor_spins_once_per_idle_period…`), and
        // this control asserts observability gating, not arming.
        let ws2 = rmw_create_wait_set(context, 4);
        let data2 = &*((*ws2).data as *const WaitSetData);
        let gc = rmw_create_guard_condition(context);
        assert!(!gc.is_null());
        let mut gc_ptrs = [(*gc).data];
        let mut guards = ffi::rmw_guard_conditions_t {
            guard_condition_count: 1,
            guard_conditions: gc_ptrs.as_mut_ptr(),
        };
        let ret = rmw_wait(
            std::ptr::null_mut(),
            &mut guards,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws2,
            &timeout,
        );
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert!(
            data2.spin_phases.load(Ordering::Relaxed) >= 1,
            "the control (one attached guard, fresh wait set) must spin under \
             the same budget"
        );
        assert!(data2.spin_probes.load(Ordering::Relaxed) >= 1);

        assert_eq!(rmw_destroy_wait_set(ws2), RMW_RET_OK);
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The park tier: a publish wakes a PARKED wait through the topic
/// DOORBELL, the SHM line the rmw publisher armed at create and rings right
/// after every send (`ring_doorbell`). Default env
/// (`CERULION_MONITOR_WAIT` unset = auto ON): on Linux the wait must map
/// exactly the one subscription topic's bell, park the FIRST block of every
/// call (see `assert_park_tier_engaged` for why the bound sits on
/// `park_blocks` and not on `fd_blocks`), and score at least one doorbell wake
/// across the rounds; off Linux no ring wakes this park, so the
/// park tier must never engage, and the SAME rounds must wake through the
/// fd path instead — both halves asserted, so the test is meaningful on
/// every platform (the Linux half is the one CI arm that proves the
/// publisher's arming + the wait's bells meet on one page). The take +
/// payload oracle rides along each round: the park is a WAKE tier, never
/// a data path.
#[test]
#[serial]
fn a_publish_wakes_a_parked_wait_through_the_topic_doorbell() {
    // Spin disabled: a spin-caught publish would be a legitimate non-park
    // wake that dilutes the tier counters for no coverage gain.
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // Park FORCED on: the x86 default is no park (measured slower), so the
    // Linux arm pins the park tier under the explicit hatch; aarch64 parks
    // one rung by default and off Linux the force is inert (no ring wakes
    // this park).
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "1");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevR{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_r_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/r/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        // Created BEFORE the first wait: the create arms the topic doorbell
        // (Linux), so the very first `refresh_park_bells` maps the page.
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        const ROUNDS: u32 = 10;
        for round in 0..ROUNDS {
            let seen = blocks_entered(ws);
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
            // Publish INSIDE a fresh block (park or fd — whichever tier
            // this platform runs), not in the loop-head probe window.
            await_fresh_block(ws, seen);
            let msg = CPoint {
                x: f64::from(round),
                y: 6.0,
                z: -6.0,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(ret, RMW_RET_OK, "round {round}: publish must wake the wait");
            assert!(ready, "round {round}");
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken, "round {round}");
            assert_eq!(out, msg, "round {round}: payload oracle");
        }

        let data = &*((*ws).data as *const WaitSetData);
        let park_blocks = data.park_blocks.load(Ordering::Relaxed);
        let park_wakes = data.park_wakes_doorbell.load(Ordering::Relaxed);
        let fd_wakes = data.fd_wakes.load(Ordering::Relaxed);
        eprintln!(
            "park-tier: doorbell_topics={} park_blocks={park_blocks} \
             park_wakes_doorbell={park_wakes} fd_blocks={} fd_wakes={fd_wakes}",
            data.doorbell_topics(),
            data.fd_blocks.load(Ordering::Relaxed),
        );
        if cfg!(target_os = "linux") {
            assert_eq!(
                data.doorbell_topics(),
                1,
                "the one subscription topic's doorbell page must be mapped \
                 (0 = the publisher never armed it, or the wait never refreshed)"
            );
            assert_park_tier_engaged(ws, u64::from(ROUNDS));
            assert!(
                park_wakes >= 1,
                "across 10 parked-publish rounds at least one wake must ride \
                 the doorbell (0 = the publisher's ring never reaches the \
                 park, which then times out at the rung cadence instead)"
            );
        } else {
            assert_eq!(
                data.doorbell_topics(),
                0,
                "off Linux this wait's park tier never engages, so it maps no bells"
            );
            assert_eq!(park_blocks, 0, "off Linux the park tier never engages");
            assert_eq!(park_wakes, 0);
            assert!(
                fd_wakes >= 1,
                "off Linux the same rounds must wake through the fd path"
            );
        }

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A poisoned entity mutex makes the entity
/// permanently invisible to `check_ready` and absent from the fd
/// snapshot, so a wait set holding ONLY wedged entities is observably
/// EMPTY — it must not buy a spin budget (a non-null count would burn
/// the WHOLE budget in front of an empty fd wait, every call). The
/// healthy-entity control is
/// `an_empty_wait_never_spins_under_a_nonzero_budget`'s attached-guard
/// arm (something observable => the spin runs), so this pin cannot pass
/// on a spin that never runs at all. The wait itself must still be a
/// bounded TIMEOUT — a wedge degrades, never hangs, never returns ready.
#[test]
#[serial]
fn a_wait_set_of_only_wedged_entities_never_spins() {
    // The cap — the budget the old count would have burned per call.
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "100000");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevS{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_s_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/s/{suffix}")).expect("topic");
        let qos = default_qos();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let ws = rmw_create_wait_set(context, 8);

        // Poison the subscription's entity mutex: a thread panics while
        // holding it — the exact wedge `lock_unpoisoned` defends the rmw
        // against (never re-enter torn SHM bookkeeping).
        let data_addr = (*subscription).data as usize;
        let poisoner = std::thread::spawn(move || {
            // (Lexically inside the test's `unsafe` block, so no nested one.)
            let data = &*(data_addr as *const runtime::SubscriptionData);
            let _guard = data.inner.lock().expect("first lock is healthy");
            panic!("poison the entity mutex (deliberate)");
        });
        assert!(poisoner.join().is_err(), "the poisoner must have panicked");

        let t0 = Instant::now();
        let (ret, ready) = wait_on_sub((*subscription).data, ws, Duration::from_millis(200));
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT, "a wedged entity is never ready");
        assert!(!ready);
        assert!(
            t0.elapsed() >= Duration::from_millis(150),
            "the wait must still spend its timeout (bounded degrade, no hang)"
        );
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(
            data.spin_phases.load(Ordering::Relaxed),
            0,
            "a wait set of only wedged entities must not buy a spin budget \
             (nothing can be observed — the spin would burn the whole \
             100 ms cap in front of an empty fd wait)"
        );
        assert_eq!(data.spin_probes.load(Ordering::Relaxed), 0);

        // Teardown is safe under the wedge: destroy skips the poisoned
        // count but still frees (pinned in rmw_destroy_subscription).
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The stale-bell RE-MAP: when a bell's page is REPLACED under a wait set
/// — an OWNED creator (the native graph build's bell, or a stale-name
/// cleanup) unlinked the name and the next publisher minted a fresh inode
/// — the wait set still maps the old, never-rung page. The first frame
/// then reaches the listener (fd path — one recheck slice, never the 20 ms
/// timer) with the bell silent; `reconcile_stale_bells` sees
/// frame-without-ring and re-maps, and every later publish rings this wait
/// set again. (rmw publishers themselves open the bell UNOWNED and never
/// unlink — see the survivor pin — so this test unlinks the name by hand
/// between the two lives; without that step life 2 would simply join the
/// same page and nothing would be stale.) Linux arm: after the re-create `park_bell_reopens >= 1`
/// and the post-re-create rounds score DOORBELL wakes (a build that skips
/// the re-open scores fd wakes only on every one of them).
/// Off Linux the park tier is stubbed: the same rounds must keep waking
/// via the fd, with the re-open bookkeeping provably inert.
#[test]
#[serial]
fn a_recreated_publisher_re_rings_the_parked_wait() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // Park FORCED on (see the park pin above).
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "1");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevT{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_t_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/t/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);

        // One publish-wake-take round inside a fresh block.
        let round = |publisher: *mut ffi::rmw_publisher_t, x: f64| {
            let seen = blocks_entered(ws);
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
            await_fresh_block(ws, seen);
            let msg = CPoint { x, y: 1.5, z: -1.5 };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(ret, RMW_RET_OK, "x={x}: the publish must wake the wait");
            assert!(ready);
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(out, msg);
        };

        // Life 1: the original publisher, three rounds (Linux: the wait maps
        // its bell and parks on it).
        let first = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!first.is_null());
        for i in 0..3 {
            round(first, f64::from(i));
        }
        let reopens_before = data.park_bell_reopens.load(Ordering::Relaxed);
        let bells_before = data.doorbell_topics();

        // Destroy + re-create on the SAME topic: the old page's name is
        // unlinked, the new publisher mints a fresh inode under it.
        assert_eq!(rmw_destroy_publisher(node, first), RMW_RET_OK);
        // Model the OWNED-creator lifecycle: unlink the page's name between
        // the two lives (an owned open + drop unlinks it), so the replacement
        // publisher's create-if-absent mints a fresh inode.
        {
            let cer_topic = runtime::ros_topic_to_cerulion(&format!("/rmw_wev/t/{suffix}"))
                .expect("canonical topic name");
            // DELIBERATELY the shared production namespace (declared in
            // `serial_discipline_test`'s `SHM_NS_EXEMPTIONS`): this block
            // must unlink THE page the rmw publisher armed under
            // `default_namespace()` — a pid-scoped namespace would unlink a
            // page nobody armed and the stale-bell pin below would never
            // fire. Cross-process page uniqueness rides the topic instead
            // (`unique_suffix()` embeds `process::id()`).
            let shared_publisher_ns = cerulion_core::doorbell::default_namespace();
            drop(
                cerulion_core::doorbell::Doorbell::open_owned(&shared_publisher_ns, &cer_topic)
                    .expect("owned open"),
            );
        }
        let second = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!second.is_null());

        // Life 2: the first round can only wake via the fd (stale bell);
        // the re-open must land there, and the rest ring again.
        let doorbell_wakes_before = data.park_wakes_doorbell.load(Ordering::Relaxed);
        let fd_wakes_before = data.fd_wakes.load(Ordering::Relaxed);
        const LIFE2_ROUNDS: u32 = 6;
        for i in 0..LIFE2_ROUNDS {
            round(second, 100.0 + f64::from(i));
        }
        let reopens = data.park_bell_reopens.load(Ordering::Relaxed) - reopens_before;
        let doorbell_wakes =
            data.park_wakes_doorbell.load(Ordering::Relaxed) - doorbell_wakes_before;
        let fd_wakes = data.fd_wakes.load(Ordering::Relaxed) - fd_wakes_before;
        eprintln!(
            "re-create: bells_before={bells_before} bells_now={} reopens={reopens} \
             life2 doorbell_wakes={doorbell_wakes} fd_wakes={fd_wakes} park_blocks={}",
            data.doorbell_topics(),
            data.park_blocks.load(Ordering::Relaxed),
        );
        if cfg!(target_os = "linux") {
            assert_eq!(bells_before, 1, "life 1 must have mapped the topic's bell");
            assert!(
                reopens >= 1,
                "the stale bell must be re-mapped after the re-create (0 = the \
                 frame-without-ring evidence was not acted on)"
            );
            assert!(
                doorbell_wakes >= 1,
                "after the re-map the new publisher's rings must wake this wait \
                 set again (0 = every life-2 wake rode the fd — the stale mapping \
                 was never replaced)"
            );
            assert!(
                fd_wakes <= u64::from(LIFE2_ROUNDS),
                "never more than one fd-path wake per life-2 round"
            );
        } else {
            assert_eq!(bells_before, 0, "off Linux no bell is ever mapped");
            assert_eq!(reopens, 0, "off Linux the re-open bookkeeping is inert");
            assert_eq!(data.park_blocks.load(Ordering::Relaxed), 0);
            assert!(
                fd_wakes >= 1,
                "off Linux the re-created publisher still wakes through the fd"
            );
        }

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, second), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A publish that lands after the wait's entry probe found nothing and
/// before its park starts rings a LIVE bell: the park must return on that
/// ring at its first check, and the stale-bell reconcile must not re-map the
/// page. The seam issues the publish from inside `rmw_wait` at exactly that
/// point, so the order is fixed rather than raced (a publisher on another
/// thread or process can land there on any call). A park that measured the
/// ring against seqs read when the park starts would count the ring as
/// already seen, take the frame through the fd behind a bell that looks
/// silent, and re-map a page nobody replaced: `fd_wakes` 1,
/// `park_bell_reopens` 1, no doorbell wake. Off Linux no park runs, so the
/// seam has no park to precede and the wait times out with nothing sent.
#[test]
#[serial]
fn a_publish_between_the_entry_probe_and_the_park_rings_the_park_and_keeps_the_bell() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // Park FORCED on (see the park pin above).
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "1");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevPb{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_pb_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/pb/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);

        let msg = CPoint {
            x: 7.0,
            y: 1.5,
            z: -1.5,
        };
        let fired_before = test_seams::publishes_before_park_fired();
        let parks_before = data.park_blocks.load(Ordering::Relaxed);
        let bell_before = data.park_wakes_doorbell.load(Ordering::Relaxed);
        let fd_before = data.fd_wakes.load(Ordering::Relaxed);
        let reopens_before = data.park_bell_reopens.load(Ordering::Relaxed);
        let timeout = if cfg!(target_os = "linux") {
            Duration::from_secs(5)
        } else {
            Duration::from_millis(200)
        };
        let (ret, ready) = {
            let _seam = test_seams::PublishBeforeParkGuard::arm(
                publisher,
                &msg as *const CPoint as *const c_void,
            );
            wait_on_sub((*subscription).data, ws, timeout)
        };
        let fired = test_seams::publishes_before_park_fired() - fired_before;
        let parks = data.park_blocks.load(Ordering::Relaxed) - parks_before;
        let bell_wakes = data.park_wakes_doorbell.load(Ordering::Relaxed) - bell_before;
        let fd_wakes = data.fd_wakes.load(Ordering::Relaxed) - fd_before;
        let reopens = data.park_bell_reopens.load(Ordering::Relaxed) - reopens_before;
        eprintln!(
            "publish before park: fired={fired} parks={parks} bell_wakes={bell_wakes} \
             fd_wakes={fd_wakes} reopens={reopens}"
        );
        if cfg!(target_os = "linux") {
            assert_eq!(
                fired, 1,
                "the seam must have published inside the wait, before its park \
                 (else this pin proves nothing)"
            );
            assert_eq!(ret, RMW_RET_OK, "the publish must wake the wait");
            assert!(ready);
            assert_eq!(parks, 1, "one park, the call's first block");
            assert_eq!(
                bell_wakes, 1,
                "the ring landed after the entry read, so the park returns on it"
            );
            assert_eq!(fd_wakes, 0, "the frame never waits for the fd path");
            assert_eq!(reopens, 0, "a live bell is never re-mapped");
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(out, msg);
        } else {
            assert_eq!(fired, 0, "off Linux no park runs for the seam to precede");
            assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
            assert!(!ready);
            assert_eq!(parks, 0);
            assert_eq!(reopens, 0);
        }

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Wake-cost pin on a stock-executor-shaped set — ONE subscription plus
/// TWO guard conditions plus SIX services (rclcpp's parameter services):
/// per hop (a publish waking a blocked wait) the wait may DRAIN at most 3
/// wake signals (`drain_calls`, each at least one syscall) and run at most
/// 3 post-wake SHM probes (`probes_wake`), while every call's ENTRY pass
/// probes each SHM entity exactly once (`probes_entry == 7` — the one full
/// pass the contract needs; see the next test). A loop that drains
/// every listener and probes every entity twice per wake costs 9 drains at
/// entry + 9 at the wake, ~21 probes — most of the measured ping-pong RTT.
/// Mutant: restore the unconditional drain-all at the loop head ⇒ 18
/// drains per hop.
#[test]
#[serial]
fn a_nine_entity_hop_drains_and_probes_only_what_fired() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevU{suffix}"));
        let sts = service_ts(&format!("WevUsvc{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_u_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/u/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let gc1 = rmw_create_guard_condition(context);
        let gc2 = rmw_create_guard_condition(context);
        assert!(!gc1.is_null() && !gc2.is_null());
        let mut services = Vec::new();
        let mut names = Vec::new();
        for k in 0..6 {
            let name = CString::new(format!("/rmw_wev/u/svc{k}/{suffix}")).expect("name");
            let svc = rmw_create_service(node, sts, name.as_ptr(), &qos);
            assert!(!svc.is_null(), "service {k}");
            services.push(svc);
            names.push(name);
        }
        let ws = rmw_create_wait_set(context, 16);
        let data = &*((*ws).data as *const WaitSetData);
        let guard_datas = vec![(*gc1).data as usize, (*gc2).data as usize];
        let service_datas: Vec<usize> = services.iter().map(|&s| (*s).data as usize).collect();

        const HOPS: u32 = 5;
        let drains0 = data.drain_calls.load(Ordering::Relaxed);
        let pe0 = data.probes_entry.load(Ordering::Relaxed);
        let pw0 = data.probes_wake.load(Ordering::Relaxed);
        for hop in 0..HOPS {
            let seen = blocks_entered(ws);
            let handle = wait_on_full_set_in_thread(
                (*subscription).data,
                guard_datas.clone(),
                service_datas.clone(),
                ws,
                Duration::from_secs(5),
            );
            await_fresh_block(ws, seen);
            let msg = CPoint {
                x: f64::from(hop),
                y: 9.0,
                z: -9.0,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(ret, RMW_RET_OK, "hop {hop}");
            assert!(
                ready,
                "hop {hop}: the subscription must be the ready entity"
            );
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(out, msg);
        }
        let drains = data.drain_calls.load(Ordering::Relaxed) - drains0;
        let probes_entry = data.probes_entry.load(Ordering::Relaxed) - pe0;
        let probes_wake = data.probes_wake.load(Ordering::Relaxed) - pw0;
        eprintln!(
            "nine-entity: hops={HOPS} drains={drains} probes_entry={probes_entry} \
             probes_wake={probes_wake} park_blocks={} fd_blocks={}",
            data.park_blocks.load(Ordering::Relaxed),
            data.fd_blocks.load(Ordering::Relaxed)
        );
        assert!(
            drains <= 3 * u64::from(HOPS),
            "at most 3 drains per hop on a 9-entity set (got {drains} over {HOPS} hops — \
             a drain-all loop scores 18 per hop)"
        );
        assert!(
            probes_wake <= 3 * u64::from(HOPS),
            "at most 3 post-wake probes per hop (got {probes_wake} over {HOPS} hops)"
        );
        assert_eq!(
            probes_entry,
            7 * u64::from(HOPS),
            "each call's entry pass probes every SHM entity exactly once (1 sub + 6 services)"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        for svc in services {
            assert_eq!(rmw_destroy_service(node, svc), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_guard_condition(gc1), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc2), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The rmw contract the ENTRY full probe exists for: rclcpp takes ONE
/// message per ready subscription per spin, so a SECOND queued sample has
/// had its notification drained already and no fd will ever fire for it.
/// Publish twice, wait, take ONE, wait again: the second wait must return
/// READY at once — served by the entry probe, with ZERO blocks entered —
/// and the second take must deliver the second payload. A fired-only
/// entry pass would strand that sample until the next publish.
#[test]
#[serial]
fn a_second_queued_sample_is_ready_at_the_next_wait_without_a_wake() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevV{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_v_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/v/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);

        let first = CPoint {
            x: 1.0,
            y: 2.0,
            z: 3.0,
        };
        let second = CPoint {
            x: 4.0,
            y: 5.0,
            z: 6.0,
        };
        for m in [&first, &second] {
            assert_eq!(
                rmw_publish(
                    publisher,
                    m as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
        }
        // Wait 1: ready (either the entry probe or a wake), take ONE.
        let (ret, ready) = wait_on_sub((*subscription).data, ws, Duration::from_secs(2));
        assert_eq!(ret, RMW_RET_OK);
        assert!(ready);
        let mut out = CPoint::default();
        let mut taken = false;
        assert_eq!(
            rmw_take(
                subscription,
                &mut out as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(taken);
        assert_eq!(out, first, "FIFO: the first sample first");

        // Wait 2: the second sample has NO notification left (both were
        // drained at wait 1) — only the entry full probe can find it.
        let seen = blocks_entered(ws);
        let (ret, ready) = wait_on_sub((*subscription).data, ws, Duration::from_secs(2));
        assert_eq!(
            ret, RMW_RET_OK,
            "a queued second sample must make the next wait READY (fired-only entry \
             probing would strand it until the next publish)"
        );
        assert!(ready);
        assert_eq!(
            blocks_entered(ws),
            seen,
            "…served by the entry probe: no block was entered"
        );
        let mut out = CPoint::default();
        let mut taken = false;
        assert_eq!(
            rmw_take(
                subscription,
                &mut out as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(taken);
        assert_eq!(out, second);

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Bell ownership: a ROS topic is
/// provisioned at TWO publishers (the `/rosout` shape), so a bell that any
/// one publisher OWNED and unlinked on drop would vanish under the
/// survivor — it keeps ringing its old inode while a wait set created
/// afterwards maps a fresh page and never hears it. rmw publishers
/// therefore open the bell UNOWNED (created if absent, never unlinked).
/// Pin: two publishers on one topic, destroy the FIRST, then a NEW
/// subscription + wait set, publishes from the survivor: under the forced
/// park (Linux) the wakes ride the doorbell and every call still parks its
/// first block; off Linux the same rounds wake through the fd. Mutant:
/// restore the owned open ⇒ the new wait set scores fd wakes only
/// (Linux-only kill — the park is stubbed off Linux). Residual, stated in
/// the source: one page per topic can outlive every publisher on the machine
/// until the next creator.
#[test]
#[serial]
fn two_publishers_one_topic_the_survivor_still_rings_a_new_wait_set() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "1");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevW{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_w_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/w/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();

        let first = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!first.is_null());
        let second = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(
            !second.is_null(),
            "a ROS topic is provisioned at two publishers (the /rosout shape)"
        );
        // The first publisher dies. An OWNED bell would unlink the name here.
        assert_eq!(rmw_destroy_publisher(node, first), RMW_RET_OK);

        // Only NOW the consumer: a LATER subscription + wait set.
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);

        const ROUNDS: u32 = 6;
        for round in 0..ROUNDS {
            let seen = blocks_entered(ws);
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
            await_fresh_block(ws, seen);
            let msg = CPoint {
                x: 200.0 + f64::from(round),
                y: 2.5,
                z: -2.5,
            };
            assert_eq!(
                rmw_publish(
                    second,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(
                ret, RMW_RET_OK,
                "round {round}: the survivor's publish must wake the wait"
            );
            assert!(ready);
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(taken);
            assert_eq!(out, msg);
        }

        let park_wakes = data.park_wakes_doorbell.load(Ordering::Relaxed);
        let fd_wakes = data.fd_wakes.load(Ordering::Relaxed);
        eprintln!(
            "survivor: doorbell_topics={} park_blocks={} park_wakes_doorbell={park_wakes} \
             fd_blocks={} fd_wakes={fd_wakes}",
            data.doorbell_topics(),
            data.park_blocks.load(Ordering::Relaxed),
            data.fd_blocks.load(Ordering::Relaxed),
        );
        if cfg!(target_os = "linux") {
            assert_eq!(data.doorbell_topics(), 1);
            assert_park_tier_engaged(ws, u64::from(ROUNDS));
            assert!(
                park_wakes >= 1,
                "the survivor's rings must reach a wait set created AFTER the first \
                 publisher died (0 = the dead publisher unlinked the page under it)"
            );
        } else {
            assert_eq!(data.park_blocks.load(Ordering::Relaxed), 0);
            assert!(fd_wakes >= 1, "off Linux the survivor wakes the fd tier");
        }

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, second), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The bell page is the CONSUMER's to create: `refresh_park_bells` opens
/// each topic's doorbell with `open_unowned`, which `O_CREAT`s, so a topic
/// with no producer at all is mapped on the wait set's FIRST call and never
/// enters the `missing` retry list. That is what rules a missing bell out as
/// the cause of an fd block: the park allowance is armed from call one, and
/// every later fd block in a call is the horizon spending it
/// (`guard_wait::block_parks`), not a bell that has not appeared yet.
///
/// Deterministic by construction: no publisher is ever created, no second
/// thread runs, and nothing sleeps. One bounded `rmw_wait` on this thread
/// times out, and the counters are read after it returns.
#[test]
#[serial]
fn a_topic_with_no_publisher_still_maps_its_bell_on_the_first_wait() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "1");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevN{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_n_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/n/{suffix}")).expect("topic");
        let qos = default_qos();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        // NO publisher on this topic, ever: nothing has armed the page.
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);
        assert_eq!(
            data.doorbell_topics(),
            0,
            "a fresh wait set has mapped nothing before its first call"
        );

        let mut sub_ptrs = [(*subscription).data];
        let mut subs = ffi::rmw_subscriptions_t {
            subscriber_count: 1,
            subscribers: sub_ptrs.as_mut_ptr(),
        };
        let timeout = ffi::rmw_time_t {
            sec: 0,
            nsec: 20_000_000,
        };
        let ret = rmw_wait(
            &mut subs,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &timeout,
        );
        eprintln!(
            "no-publisher wait: doorbell_topics={} park_blocks={} fd_blocks={}",
            data.doorbell_topics(),
            data.park_blocks.load(Ordering::Relaxed),
            data.fd_blocks.load(Ordering::Relaxed),
        );
        // The absence (rule 5): no producer means nothing can become ready,
        // so the call must time out with the entry neutralized, and a take
        // must find nothing.
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT, "no producer, nothing to wake on");
        assert!(
            sub_ptrs[0].is_null(),
            "a timed-out wait neutralizes the not-ready subscription entry"
        );
        let mut out = CPoint::default();
        let mut taken = true;
        assert_eq!(
            rmw_take(
                subscription,
                &mut out as *mut _ as *mut c_void,
                &mut taken,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
        assert!(!taken, "no publisher can have delivered anything");

        if cfg!(target_os = "linux") {
            assert_eq!(
                data.doorbell_topics(),
                1,
                "the consumer's open_unowned O_CREATs the page, so one topic with \
                 no producer is still MAPPED after the first call (0 = the open \
                 failed and the topic went into the retry list, which is the \
                 ordering an fd block would otherwise be blamed on)"
            );
            // The allowance was armed from this very first call, so the park
            // tier ran before anything could have created the page for us.
            assert_park_tier_engaged(ws, 1);
        } else {
            assert_eq!(
                data.doorbell_topics(),
                0,
                "off Linux this wait's park tier never engages, so it maps no bells"
            );
        }

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Lost-wake race pin: a guard trigger landing after
/// the readiness probe read the flag and BEFORE the consuming pass must
/// SURVIVE to the next call (Principle #6) — probe-and-clear is ONE
/// atomic swap, and the consuming pass never blanket-clears the flag.
/// The `test-seams` hook fires one extra trigger in exactly that window
/// (its fired-counter makes the injection attributable); the next wait
/// must return the guard ready with NO new trigger. Mutant: restore the
/// unconditional flag clear in `consume_from_mask` ⇒ the late trigger is
/// erased and the second wait times out.
#[test]
#[serial]
fn a_trigger_landing_between_probe_and_consume_is_not_lost() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_x_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        assert!(!gc.is_null());
        let ws = rmw_create_wait_set(context, 4);
        let state = (*gc).data as *const runtime::GuardConditionState;

        // Trigger once so the entry probe finds readiness; the armed seam
        // then fires the SECOND trigger between that probe and the consume.
        let fired_before = test_seams::guard_race_triggers_fired();
        let _race = test_seams::GuardRaceTriggerGuard::arm(state);
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let mut gc_ptrs = [(*gc).data];
        let mut guards = ffi::rmw_guard_conditions_t {
            guard_condition_count: 1,
            guard_conditions: gc_ptrs.as_mut_ptr(),
        };
        let t = ffi::rmw_time_t { sec: 2, nsec: 0 };
        let ret = rmw_wait(
            std::ptr::null_mut(),
            &mut guards,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &t,
        );
        assert_eq!(ret, RMW_RET_OK);
        assert!(!gc_ptrs[0].is_null(), "the first trigger is served");
        assert_eq!(
            test_seams::guard_race_triggers_fired() - fired_before,
            1,
            "the seam must have fired IN the probe→consume window (else this \
             pin proves nothing)"
        );

        // The LATE trigger must still be pending: ready with NO new trigger.
        let mut gc_ptrs2 = [(*gc).data];
        let mut guards2 = ffi::rmw_guard_conditions_t {
            guard_condition_count: 1,
            guard_conditions: gc_ptrs2.as_mut_ptr(),
        };
        let t2 = ffi::rmw_time_t {
            sec: 0,
            nsec: 300_000_000,
        };
        let ret2 = rmw_wait(
            std::ptr::null_mut(),
            &mut guards2,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &t2,
        );
        assert_eq!(
            ret2, RMW_RET_OK,
            "a trigger landing between probe and consume was LOST (the consuming \
             pass blanket-cleared the flag)"
        );
        assert!(!gc_ptrs2[0].is_null());

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Second-trigger pin for the post-wake guard scan: a guard wakes a
/// BLOCKED wait, the fired-only probe consumes that trigger and marks the
/// guard ready, and the guard is triggered AGAIN before the post-wake scan
/// reads the flags. That second trigger must SURVIVE to the next call.
/// The `test-seams` hook sets the flag in exactly that window (its fired
/// counter makes the injection attributable); the next wait must return
/// the guard ready with NO new trigger. Mutant: drop the
/// `!ready[ns + i]` guard from the post-wake scan, and the scan swaps the
/// second trigger away, so the second wait times out.
#[test]
#[serial]
fn a_second_trigger_before_the_post_wake_scan_is_not_lost() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    // fd tier on every platform, so the block observer sees the block.
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_fs_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        assert!(!gc.is_null());
        let ws = rmw_create_wait_set(context, 4);
        let state = &*((*gc).data as *const runtime::GuardConditionState);

        let fired_before = test_seams::post_wake_scan_triggers_fired();
        let _seam = test_seams::PostWakeScanTriggerGuard::arm(state.shared_clone());
        // Hold off the 20 ms publisher-event pump: if the wake pass pumps, its
        // scope widens to ProbeScope::All and skips the post-wake guard-flag
        // scan (and this seam) completely.
        let _pump = PumpHeldOff::new();

        let gc_addr = (*gc).data as usize;
        let ws_addr = ws as usize;
        let baseline = test_seams::rmw_wait_block_entries();
        let handle = std::thread::spawn(move || {
            let mut gc_ptrs = [gc_addr as *mut c_void];
            let mut guards = ffi::rmw_guard_conditions_t {
                guard_condition_count: 1,
                guard_conditions: gc_ptrs.as_mut_ptr(),
            };
            let timeout = ffi::rmw_time_t { sec: 5, nsec: 0 };
            let ret = rmw_wait(
                std::ptr::null_mut(),
                &mut guards,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws_addr as *mut ffi::rmw_wait_set_t,
                &timeout,
            );
            (ret, !gc_ptrs[0].is_null())
        });
        assert!(
            test_seams::wait_until_rmw_wait_blocks(baseline, Duration::from_secs(5)),
            "the waiter did not reach rmw_wait's blocking boundary"
        );
        // The first trigger wakes the blocked wait: the wake pass is the
        // fired-only one, which the post-wake scan follows.
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let (ret, ready) = handle.join().expect("wait thread");
        assert_eq!(ret, RMW_RET_OK, "the trigger must wake the blocked wait");
        assert!(ready, "the first trigger is served");
        assert_eq!(
            test_seams::post_wake_scan_triggers_fired() - fired_before,
            1,
            "the seam must have fired between the fired-only probe and the post-wake scan (else this pin proves nothing)"
        );

        // The SECOND trigger must still be pending: ready with NO new trigger.
        let mut gc_ptrs2 = [(*gc).data];
        let mut guards2 = ffi::rmw_guard_conditions_t {
            guard_condition_count: 1,
            guard_conditions: gc_ptrs2.as_mut_ptr(),
        };
        let t2 = ffi::rmw_time_t {
            sec: 0,
            nsec: 300_000_000,
        };
        let ret2 = rmw_wait(
            std::ptr::null_mut(),
            &mut guards2,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            ws,
            &t2,
        );
        assert_eq!(
            ret2, RMW_RET_OK,
            "a second trigger landing after the fired-only probe and before the post-wake scan was LOST (the scan swapped a slot already marked ready)"
        );
        assert!(!gc_ptrs2[0].is_null());

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The idle-spin bound must survive a notification-WITHOUT-readiness
/// storm (the arming rule): productive = the call returned
/// READY, not "a wake happened". Untriggered doorbell rings wake blocks
/// but deliver nothing; under a wake-counts-as-productive rule every
/// storm call would re-arm the next call's entry spin and the idle bound
/// would be defeated at the 100 ms cap. Arms: one plain empty wait spends
/// the fresh set's single idle-period spin and disarms; N ring-storm
/// calls (each WOKEN, none ready — `fd_wakes` proves the storm was real)
/// must add ZERO spin phases; a real delivery re-arms (the call after it
/// spins). Mutant: re-arm on any wake ⇒ the storm calls spin.
#[test]
#[serial]
fn a_no_readiness_notify_storm_does_not_rearm_the_idle_spin() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "100000");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_y_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        assert!(!gc.is_null());
        let ws = rmw_create_wait_set(context, 4);
        let data = &*((*ws).data as *const WaitSetData);
        let gc_addr = (*gc).data as usize;
        let ws_addr = ws as usize;

        // Call 0: fresh set, empty — the ONE idle-period spin; disarms.
        let wait_once = |nanos: u64| {
            let mut gc_ptrs = [gc_addr as *mut c_void];
            let mut guards = ffi::rmw_guard_conditions_t {
                guard_condition_count: 1,
                guard_conditions: gc_ptrs.as_mut_ptr(),
            };
            let t = ffi::rmw_time_t {
                sec: 0,
                nsec: nanos,
            };
            let ret = rmw_wait(
                std::ptr::null_mut(),
                &mut guards,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws_addr as *mut ffi::rmw_wait_set_t,
                &t,
            );
            (ret, !gc_ptrs[0].is_null())
        };
        let (ret, _) = wait_once(60_000_000);
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert_eq!(data.spin_phases.load(Ordering::Relaxed), 1);

        // The storm: N calls, each woken mid-block by an untriggered ring.
        let fd_wakes_before = data.fd_wakes.load(Ordering::Relaxed);
        const STORM_CALLS: u32 = 4;
        for call in 0..STORM_CALLS {
            let seen = blocks_entered(ws);
            let handle = std::thread::spawn(move || {
                let mut gc_ptrs = [gc_addr as *mut c_void];
                let mut guards = ffi::rmw_guard_conditions_t {
                    guard_condition_count: 1,
                    guard_conditions: gc_ptrs.as_mut_ptr(),
                };
                let t = ffi::rmw_time_t {
                    sec: 0,
                    nsec: 150_000_000,
                };
                // (Lexically inside the test's `unsafe` block — no nested one.)
                {
                    rmw_wait(
                        std::ptr::null_mut(),
                        &mut guards,
                        std::ptr::null_mut(),
                        std::ptr::null_mut(),
                        std::ptr::null_mut(),
                        ws_addr as *mut ffi::rmw_wait_set_t,
                        &t,
                    )
                }
            });
            await_fresh_block(ws, seen);
            data.ring_guard_wake_for_test(); // NOTHING ready
            let ret = handle.join().expect("storm wait");
            assert_eq!(ret, ffi::RMW_RET_TIMEOUT, "storm call {call}");
        }
        let storm_wakes = data.fd_wakes.load(Ordering::Relaxed) - fd_wakes_before;
        let phases = data.spin_phases.load(Ordering::Relaxed);
        eprintln!(
            "notify-storm: calls={STORM_CALLS} fd_wakes_delta={storm_wakes} spin_phases={phases}"
        );
        assert!(
            storm_wakes >= 1,
            "the storm must really have woken blocks (else this pin is vacuous)"
        );
        assert_eq!(
            phases, 1,
            "woken-but-empty calls must NOT re-arm the entry spin — a \
             notification-without-readiness storm would otherwise burn a full \
             budget per call at the 100 ms cap (got {phases} phases)"
        );

        // A real delivery re-arms: the call AFTER it spins again.
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let (ret, ready) = wait_once(500_000_000);
        assert_eq!(ret, RMW_RET_OK);
        assert!(ready);
        let (ret, _) = wait_once(60_000_000);
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        assert_eq!(
            data.spin_phases.load(Ordering::Relaxed),
            2,
            "a DELIVERED call re-arms the next call's entry spin"
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Is `fd` readable within `within`? (`poll(2)` on one fd, POLLIN.)
fn fd_readable_within(fd: std::os::raw::c_int, within: Duration) -> bool {
    let mut pfd = libc::pollfd {
        fd,
        events: libc::POLLIN,
        revents: 0,
    };
    let ms = libc::c_int::try_from(within.as_millis()).unwrap_or(libc::c_int::MAX);
    // SAFETY: one valid pollfd for the duration of the call.
    let n = unsafe { libc::poll(&mut pfd, 1, ms) };
    n == 1 && pfd.revents & libc::POLLIN != 0
}

/// The listener fd behind a subscription handle.
unsafe fn listener_fd_of(subscription: *mut ffi::rmw_subscription_t) -> std::os::raw::c_int {
    let data = &*((*subscription).data as *const rmw_cerulion::runtime::SubscriptionData);
    rmw_cerulion::runtime::lock_unpoisoned(&data.inner)
        .expect("a live subscription")
        .subscriber
        .event_listener_fd()
}

/// Holds the process-wide publisher-event pump off: `last_pump_ms` at `u64::MAX`
/// leaves the throttle no elapsed time (`now.saturating_sub(MAX)` is 0), so no
/// `rmw_wait` pass pumps until [`PumpHeldOff::release`] stores 0, which makes the
/// pump due on the next pass. Dropping the guard unreleased stores 0 as well (the
/// end of a [`deferred_round`], or a test that panics while it holds the pump), so
/// the hold never outlives its holder.
struct PumpHeldOff {
    rt: &'static rmw_cerulion::runtime::Runtime,
}

impl PumpHeldOff {
    fn new() -> Self {
        let rt = rmw_cerulion::runtime::runtime().expect("the rmw runtime is up");
        rt.last_pump_ms.store(u64::MAX, Ordering::Relaxed);
        Self { rt }
    }

    /// Make the pump due on the next `rmw_wait` pass. A 0 stamp is due only
    /// once the runtime is 20 ms old.
    fn release(self) {
        assert!(
            self.rt.started.elapsed() >= Duration::from_millis(20),
            "a 0 pump stamp is due only once the runtime is 20 ms old"
        );
        self.rt.last_pump_ms.store(0, Ordering::Relaxed);
    }
}

impl Drop for PumpHeldOff {
    fn drop(&mut self) {
        // A released hold's stamp is no longer MAX, so this is a no-op then.
        let _ = self.rt.last_pump_ms.compare_exchange(
            u64::MAX,
            0,
            Ordering::Relaxed,
            Ordering::Relaxed,
        );
    }
}

/// One deferred-drain round on `subscription`, with the publisher-event pump held
/// off ([`PumpHeldOff`]) from before the waiter starts to the end of the round: a
/// waiter blocks, one message is published into its block, and the test takes it.
/// The wait returns OK with the subscription ready, the block woke on the publish
/// (one fd or doorbell wake), the take delivers the message with no listener
/// drain, and the wake's notification is still on the listener after the take.
/// With the pump held off and the spin off, a pass after a block's wake probes
/// only what fired and a pass after a timed-out block probes nothing, so a
/// publish whose wake never ends a block is served only by the full probe at the
/// wait's 5 s deadline, and the round fails on the wake check.
unsafe fn deferred_round(
    label: &str,
    subscription: *mut ffi::rmw_subscription_t,
    publisher: *mut ffi::rmw_publisher_t,
    ws: *mut ffi::rmw_wait_set_t,
    listener: std::os::raw::c_int,
    msg: CPoint,
) {
    use cerulion_core::transport::subscriber::listener_drain_count;
    let data = &*((*ws).data as *const WaitSetData);
    let _pump = PumpHeldOff::new();
    let woke0 =
        data.fd_wakes.load(Ordering::Relaxed) + data.park_wakes_doorbell.load(Ordering::Relaxed);
    let seen = blocks_entered(ws);
    let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
    await_fresh_block(ws, seen);
    assert_eq!(
        rmw_publish(
            publisher,
            &msg as *const _ as *const c_void,
            std::ptr::null_mut()
        ),
        RMW_RET_OK
    );
    let (ret, ready) = handle.join().expect("wait thread");
    assert_eq!(ret, RMW_RET_OK, "{label}: the wait returns");
    assert!(ready, "{label}: the subscription is ready");
    let woke = data.fd_wakes.load(Ordering::Relaxed)
        + data.park_wakes_doorbell.load(Ordering::Relaxed)
        - woke0;
    assert!(
        woke >= 1,
        "{label}: the block must wake on the publish (fd + doorbell wakes {woke}); with the \
         pump held off and no spin, a wait that returns with no wake was served by the full \
         probe at its deadline"
    );
    let drains_before_take = listener_drain_count();
    let mut out = CPoint::default();
    let mut taken = false;
    assert_eq!(
        rmw_take(
            subscription,
            &mut out as *mut _ as *mut c_void,
            &mut taken,
            std::ptr::null_mut()
        ),
        RMW_RET_OK
    );
    assert!(taken, "{label}: the take delivers");
    assert_eq!(out, msg, "{label}: this round's message");
    assert_eq!(
        listener_drain_count(),
        drains_before_take,
        "{label}: the take leaves the listener to the next wait"
    );
    assert!(
        fd_readable_within(listener, Duration::from_secs(1)),
        "{label}: the wake's notification is still on the listener"
    );
}

/// The wait's ready return and the take leave the wake's listener notification in
/// place, and the NEXT wait's entry pass drains it, so no wake is lost and none
/// re-fires. Each round blocks a waiter, publishes one message into its block and takes
/// it. Per round: the wait returns that round's message, the block woke on the publish
/// (one fd or doorbell wake), the take ran no listener drain, and the listener is still
/// readable after the take. The publisher-event pump is held off through each round
/// (`deferred_round`): a pass that runs it probes every attached entity. After a wake
/// it drains the woken entities before its probe, so its ready return leaves no
/// notification that was on the listener at that drain (pinned on the fd tier by
/// `a_wake_pass_that_runs_the_pump_drains_first_and_still_delivers`; after a bell wake,
/// a notification that lands after the drain stays for the next call's entry pass), and
/// after a timed-out block it can serve the message with no wake. Across the rounds fd
/// wakes stay at one per round at most: a notification left readable into a later block
/// would fire it before the publish. In the middle round a second publish lands between
/// the take and the next wait, while the listener still holds that round's notification
/// (so the publish adds none of its own): that wait returns it from its entry pass,
/// with no fd block or park entered and the listener drained, and the rounds go on. The
/// last wait, with nothing published, times out with no fd wake and leaves the listener
/// drained. Neither of those two waits holds the pump off: the late wait is served by
/// its entry pass, which drains and probes every entity whether it pumps or not, and a
/// pass of the idle wait that pumps after a timed-out block has nothing fired to drain
/// and nothing to find. Run on the fd tier (`CERULION_MONITOR_WAIT=0`) and on the
/// platform default, which parks on the topic doorbell on Linux aarch64.
#[test]
#[serial]
fn a_wake_left_undrained_by_the_wait_and_the_take_is_drained_by_the_next_entry() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    for tier in ["fd", "default"] {
        let _park = (tier == "fd").then(|| EnvVarGuard::set("CERULION_MONITOR_WAIT", "0"));
        let _unset = (tier == "default").then(MonitorWaitUnset::new);
        unsafe { deferred_drain_rounds(tier) };
    }
}

unsafe fn deferred_drain_rounds(tier: &str) {
    let suffix = unique_suffix();
    let ts = point_ts(&format!("WevDd{suffix}"));
    let (context, node, _opts) = setup_node(&format!("wev_dd_{suffix}"));
    let topic = CString::new(format!("/rmw_wev/dd/{suffix}")).expect("topic");
    let qos = default_qos();
    let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
    let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
    let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
    assert!(!subscription.is_null());
    let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
    assert!(!publisher.is_null());
    let ws = rmw_create_wait_set(context, 8);
    let data = &*((*ws).data as *const WaitSetData);
    let listener = listener_fd_of(subscription);

    const ROUNDS: u64 = 12;
    let fd_wakes0 = data.fd_wakes.load(Ordering::Relaxed);
    for round in 0..ROUNDS {
        let msg = CPoint {
            x: round as f64,
            y: -1.0,
            z: 4.0,
        };
        deferred_round(
            &format!("{tier} round {round}"),
            subscription,
            publisher,
            ws,
            listener,
            msg,
        );
        if round == ROUNDS / 2 {
            // A publish between this take and the next wait, while the listener
            // still holds this round's notification, so the publish adds no
            // notification of its own (a notify into a listener that holds an
            // unconsumed wake skips the send): the next wait's entry pass drains
            // the listener and its full probe returns the message without
            // entering a block.
            let blocks0 = (
                data.fd_blocks.load(Ordering::Relaxed),
                data.park_blocks.load(Ordering::Relaxed),
            );
            let late = CPoint {
                x: round as f64,
                y: -2.0,
                z: 4.0,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &late as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_secs(5));
            let (ret, ready) = handle.join().expect("late wait thread");
            assert_eq!(
                ret, RMW_RET_OK,
                "{tier} round {round}: the wait after the late publish returns"
            );
            assert!(ready, "{tier} round {round}: the late publish is ready");
            assert_eq!(
                (
                    data.fd_blocks.load(Ordering::Relaxed) - blocks0.0,
                    data.park_blocks.load(Ordering::Relaxed) - blocks0.1,
                ),
                (0, 0),
                "{tier} round {round}: the entry pass serves the late publish, so no fd \
                 block and no park (fd_blocks, park_blocks deltas)"
            );
            assert!(
                !fd_readable_within(listener, Duration::ZERO),
                "{tier} round {round}: the entry pass drained the listener"
            );
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            assert!(
                taken,
                "{tier} round {round}: the take after the late wait delivers"
            );
            assert_eq!(out, late, "{tier} round {round}: the late message");
        }
    }
    let fd_wakes = data.fd_wakes.load(Ordering::Relaxed) - fd_wakes0;
    eprintln!(
        "deferred-drain {tier}: rounds={ROUNDS} fd_wakes={fd_wakes} park_wakes_doorbell={} \
         drain_calls={}",
        data.park_wakes_doorbell.load(Ordering::Relaxed),
        data.drain_calls.load(Ordering::Relaxed)
    );
    assert!(
        fd_wakes <= ROUNDS,
        "{tier}: at most one fd wake per round; {fd_wakes} over {ROUNDS} rounds means a \
         notification left by a ready return fired a later block"
    );

    let fd_wakes_idle = data.fd_wakes.load(Ordering::Relaxed);
    let handle = wait_on_sub_in_thread((*subscription).data, ws, Duration::from_millis(200));
    let (ret, ready) = handle.join().expect("idle wait thread");
    assert_eq!(
        ret,
        ffi::RMW_RET_TIMEOUT,
        "{tier}: nothing published, so a timeout"
    );
    assert!(!ready);
    assert_eq!(
        data.fd_wakes.load(Ordering::Relaxed),
        fd_wakes_idle,
        "{tier}: the entry pass drained the last notification, so no block fired"
    );
    assert!(
        !fd_readable_within(listener, Duration::ZERO),
        "{tier}: the idle wait's entry pass drained the listener"
    );

    assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
    assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
    assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
    assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
}

/// How many attempts in all the pumped-wake pin
/// (`a_wake_pass_that_runs_the_pump_drains_first_and_still_delivers`) runs before it
/// fails for want of an attempt whose block ended on the publish: an attempt whose
/// block timed out around the pump's release does not count.
const PUMPED_WAKE_ATTEMPTS: u32 = 3;

/// A woken pass on which the publisher-event pump runs probes every attached
/// entity, so it drains the woken listener BEFORE its probe, and it still returns
/// the message. The wait set holds the published subscription A and an idle
/// subscription B, which turns the pass's scope into a counter: a woken pass that
/// probes every entity runs two post-wake probes, one that probes only what fired
/// runs one. The pump is held off (`PumpHeldOff`) while the waiter climbs to the
/// 20 ms cap rung and enters a fresh block; then it is made due and a message is
/// published into that block. An attempt counts when that block ended on the
/// publish (no new block, one fd wake, no timed-out block after the release): the
/// pass the wake started is then the only pass since the release, so the due pump
/// ran on it. An attempt whose block timed out around the release is run again,
/// for at most `PUMPED_WAKE_ATTEMPTS` (three) attempts in all, and then the test
/// fails naming each attempt's deltas. Every attempt's wait returns OK and its take
/// delivers its message. On the counted attempt the pass ran two post-wake probes,
/// exactly A is ready, the pass drained one listener and left A's listener
/// unreadable, the pump stamp moved off the release value, and the take delivers
/// the value with no drain of its own and leaves nothing for the next take. A
/// 100 ms wait after it times out with nothing ready, and its entry pass finds no
/// notification to drain (`drain_calls` delta 0: a notification the pumped pass
/// left on A's listener would cost that entry pass one drain, and its passes after
/// a timed-out block have nothing fired to drain). A deferred-drain round on A, with
/// the pump held off through it, then wakes on its publish and leaves the listener
/// readable, so the drained listener still wakes a block. Fd tier on every
/// platform (`CERULION_MONITOR_WAIT=0`, which also turns the period-park
/// prediction off), spin off.
#[test]
#[serial]
fn a_wake_pass_that_runs_the_pump_drains_first_and_still_delivers() {
    use cerulion_core::transport::subscriber::listener_drain_count;
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    let _park = EnvVarGuard::set("CERULION_MONITOR_WAIT", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevPw{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_pw_{suffix}"));
        let topic_a = CString::new(format!("/rmw_wev/pw_a/{suffix}")).expect("topic");
        let topic_b = CString::new(format!("/rmw_wev/pw_b/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let sub_a = rmw_create_subscription(node, ts, topic_a.as_ptr(), &qos, &sub_opts);
        let sub_b = rmw_create_subscription(node, ts, topic_b.as_ptr(), &qos, &sub_opts);
        assert!(!sub_a.is_null() && !sub_b.is_null());
        let pub_a = rmw_create_publisher(node, ts, topic_a.as_ptr(), &qos, &pub_opts);
        assert!(!pub_a.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);
        let rt = rmw_cerulion::runtime::runtime().expect("the rmw runtime is up");
        let listener = listener_fd_of(sub_a);
        let subs = [(*sub_a).data, (*sub_b).data];
        let take_a = |out: &mut CPoint| -> bool {
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    sub_a,
                    out as *mut CPoint as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            taken
        };

        // (blocks entered, fd wakes, timed-out blocks) after the release: the
        // counted shape is (0, 1, 0).
        let mut misses = Vec::new();
        let mut counted = None;
        for attempt in 0..PUMPED_WAKE_ATTEMPTS {
            let sent = CPoint {
                x: 7.0,
                y: -3.0,
                z: f64::from(attempt),
            };
            let hold = PumpHeldOff::new();
            let handle = wait_on_two_subs_in_thread(subs, ws, Duration::from_secs(5));
            await_cap_rung(ws);
            let block = await_fresh_block(ws, blocks_entered(ws));
            let fd_wakes0 = data.fd_wakes.load(Ordering::Relaxed);
            let timeouts0 = data.timeout_wakes.load(Ordering::Relaxed);
            let drains0 = data.drain_calls.load(Ordering::Relaxed);
            let probes0 = data.probes_wake.load(Ordering::Relaxed);
            hold.release();
            assert_eq!(
                rmw_publish(
                    pub_a,
                    &sent as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let (ret, ready) = handle.join().expect("wait thread");
            assert_eq!(ret, RMW_RET_OK, "attempt {attempt}: the wait returns");
            let timing = (
                blocks_entered(ws) - block,
                data.fd_wakes.load(Ordering::Relaxed) - fd_wakes0,
                data.timeout_wakes.load(Ordering::Relaxed) - timeouts0,
            );
            // All read before any take, so none can be the take's doing.
            let probes = data.probes_wake.load(Ordering::Relaxed) - probes0;
            let drained = data.drain_calls.load(Ordering::Relaxed) - drains0;
            let readable = fd_readable_within(listener, Duration::ZERO);
            if timing == (0, 1, 0) {
                counted = Some((ready, probes, drained, readable, sent));
                break;
            }
            let mut out = CPoint::default();
            assert!(
                take_a(&mut out) && out == sent,
                "attempt {attempt}: an attempt that does not count still delivers its message"
            );
            misses.push(timing);
        }
        let Some((ready, probes, drained, readable, sent)) = counted else {
            panic!(
                "no attempt of {PUMPED_WAKE_ATTEMPTS} had its block end on the publish, so \
                 none could check the woken pass that runs the pump ((blocks entered, fd \
                 wakes, timed-out blocks) after the release; (0, 1, 0) counts, and a block \
                 that timed out around the release shows a timed-out block): {misses:?}"
            );
        };
        eprintln!(
            "pumped-wake: attempts={} uncounted={misses:?} probes_wake_delta={probes} \
             drain_calls_delta={drained}",
            misses.len() + 1
        );
        assert_eq!(
            probes, 2,
            "the woken pass that runs the pump probes every attached entity \
             (probes_wake delta; a pass that probes only what fired runs 1)"
        );
        assert_eq!(
            ready,
            [true, false],
            "exactly the published subscription is ready"
        );
        assert_eq!(
            (drained, readable),
            (1, false),
            "the pumped woken pass drains the woken listener before its probe \
             (drain_calls delta, listener readable)"
        );
        let stamp = rt.last_pump_ms.load(Ordering::Relaxed);
        assert!(
            stamp != 0 && stamp != u64::MAX,
            "the woken pass ran the pump, which stamps the time (last_pump_ms {stamp})"
        );
        let drains_before_take = listener_drain_count();
        let mut out = CPoint::default();
        assert!(take_a(&mut out), "the take delivers");
        assert_eq!(out, sent, "the published value");
        assert_eq!(
            listener_drain_count(),
            drains_before_take,
            "the take runs no listener drain"
        );
        let mut again = CPoint::default();
        assert!(!take_a(&mut again), "one message, one take");

        // The idle wait's entry pass drains every readable listener fd, so a
        // notification the pumped pass left on A's listener costs it one drain; its
        // passes after a timed-out block have nothing fired to drain.
        let fd_wakes_idle = data.fd_wakes.load(Ordering::Relaxed);
        let drains_idle = data.drain_calls.load(Ordering::Relaxed);
        let handle = wait_on_two_subs_in_thread(subs, ws, Duration::from_millis(100));
        let (ret, ready) = handle.join().expect("idle wait thread");
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT, "nothing published, so a timeout");
        assert_eq!(ready, [false, false], "nothing is ready");
        assert_eq!(
            data.drain_calls.load(Ordering::Relaxed) - drains_idle,
            0,
            "the idle wait's entry pass finds no notification left on a listener to drain"
        );
        assert_eq!(
            data.fd_wakes.load(Ordering::Relaxed) - fd_wakes_idle,
            0,
            "no fd wake ends a block of the idle wait"
        );
        assert!(
            !fd_readable_within(listener, Duration::ZERO),
            "A's listener is still unreadable after the idle wait"
        );

        deferred_round(
            "after the pumped wake",
            sub_a,
            pub_a,
            ws,
            listener,
            CPoint {
                x: 8.0,
                y: -3.0,
                z: 0.0,
            },
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, pub_a), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub_a), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, sub_b), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// System-call probe for one wait-then-take per message, for an external
/// `strace -c -f` (or `perf stat -e raw_syscalls:sys_enter --per-thread`). Not a
/// pass/fail test: it runs only with `--ignored`.
///
/// A publisher thread sends `CERULION_SYSCALL_PROBE_MESSAGES` messages (default
/// 1000) at a fixed period of `CERULION_SYSCALL_PROBE_PERIOD_US` (default 1000), so a
/// build that carries the period-learned park learns the topic and predicts it. The waiter loops `rmw_wait`
/// then `rmw_take` until it has taken the last message, or every message was sent
/// and a wait finds nothing. It prints both thread ids (`gettid` on Linux), the
/// messages taken and dropped (a queue that overflowed while the waiter was
/// descheduled), and the wait set's counters per taken message, read at the last
/// take. Two runs with different message counts that both report `dropped=0`,
/// subtracted, give the system calls per message with the setup cost cancelled.
#[test]
#[ignore = "probe for strace or perf; run with --ignored --exact"]
#[serial]
fn syscall_probe_wait_then_take_per_message() {
    let messages: u64 = std::env::var("CERULION_SYSCALL_PROBE_MESSAGES")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1000);
    let period_us: u64 = std::env::var("CERULION_SYSCALL_PROBE_PERIOD_US")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1000);
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevSp{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_sp_{suffix}"));
        let topic = CString::new(format!("/rmw_wev/sp/{suffix}")).expect("topic");
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        assert!(!subscription.is_null());
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!publisher.is_null());
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);
        let counters = |d: &WaitSetData| {
            [
                d.fd_blocks.load(Ordering::Relaxed),
                d.fd_wakes.load(Ordering::Relaxed),
                d.timeout_wakes.load(Ordering::Relaxed),
                d.park_blocks.load(Ordering::Relaxed),
                d.park_wakes_doorbell.load(Ordering::Relaxed),
                d.drain_calls.load(Ordering::Relaxed),
                d.probes_entry.load(Ordering::Relaxed),
                d.probes_wake.load(Ordering::Relaxed),
            ]
        };
        let before = counters(data);
        let listener_drains0 = cerulion_core::transport::subscriber::listener_drain_count();
        let pub_addr = publisher as usize;
        let sent_all = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let sent_flag = std::sync::Arc::clone(&sent_all);
        let sender = std::thread::spawn(move || {
            #[cfg(target_os = "linux")]
            eprintln!("syscall-probe publisher tid={}", libc::gettid());
            let start = Instant::now();
            for k in 0..messages {
                let due = start + Duration::from_micros(period_us * (k + 1));
                if let Some(wait) = due.checked_duration_since(Instant::now()) {
                    std::thread::sleep(wait);
                }
                let msg = CPoint {
                    x: k as f64,
                    y: 0.0,
                    z: 0.0,
                };
                assert_eq!(
                    rmw_publish(
                        pub_addr as *const ffi::rmw_publisher_t,
                        &msg as *const _ as *const c_void,
                        std::ptr::null_mut()
                    ),
                    RMW_RET_OK
                );
            }
            sent_flag.store(true, Ordering::Release);
        });
        #[cfg(target_os = "linux")]
        eprintln!("syscall-probe waiter tid={}", libc::gettid());
        let mut sub_ptrs = [(*subscription).data];
        let t = ffi::rmw_time_t {
            sec: 0,
            nsec: 200_000_000,
        };
        // Taken messages, and the ones the queue dropped (a gap in the sequence)
        // when the waiter fell behind.
        let mut taken_count = 0u64;
        let mut dropped = 0u64;
        let mut next = 0u64;
        let start = Instant::now();
        let mut last_take = None;
        while next < messages {
            // Read before the wait: a message sent after a wait's last probe is
            // still in the queue, so only a wait that began after the last send
            // and found nothing ends the run.
            let all_sent_before = sent_all.load(Ordering::Acquire);
            sub_ptrs[0] = (*subscription).data;
            let mut subs = ffi::rmw_subscriptions_t {
                subscriber_count: 1,
                subscribers: sub_ptrs.as_mut_ptr(),
            };
            let ret = rmw_wait(
                &mut subs,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws,
                &t,
            );
            assert!(
                ret == RMW_RET_OK || ret == ffi::RMW_RET_TIMEOUT,
                "rmw_wait failed: {ret}"
            );
            if ret != RMW_RET_OK || sub_ptrs[0].is_null() {
                if all_sent_before {
                    // Every message was sent and none is left: the rest were dropped.
                    dropped += messages - next;
                    break;
                }
                continue;
            }
            let mut out = CPoint::default();
            let mut taken = false;
            assert_eq!(
                rmw_take(
                    subscription,
                    &mut out as *mut _ as *mut c_void,
                    &mut taken,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            if taken {
                let k = out.x as u64;
                assert!(k >= next, "messages arrive in order ({k} after {next})");
                dropped += k - next;
                next = k + 1;
                taken_count += 1;
                // The counters and the time at the last take: a run that dropped
                // messages ends with one more, empty, wait that is not counted.
                last_take = Some((counters(data), start.elapsed()));
            }
        }
        sender.join().expect("publisher thread");
        let (after, elapsed) = last_take.unwrap_or_else(|| (counters(data), start.elapsed()));
        let names = [
            "fd_blocks",
            "fd_wakes",
            "timeout_wakes",
            "park_blocks",
            "park_wakes_doorbell",
            "drain_calls",
            "probes_entry",
            "probes_wake",
        ];
        let per = taken_count.max(1) as f64;
        let per_msg: Vec<String> = names
            .iter()
            .zip(before.iter().zip(after.iter()))
            .map(|(n, (b, a))| format!("{n}={:.3}", (a - b) as f64 / per))
            .collect();
        eprintln!(
            "syscall-probe messages={messages} taken={taken_count} dropped={dropped} \
             period_us={period_us} elapsed_ms={} listener_drains_per_msg={:.3} per_msg: {}",
            elapsed.as_millis(),
            (cerulion_core::transport::subscriber::listener_drain_count() - listener_drains0)
                as f64
                / per,
            per_msg.join(" ")
        );
        #[cfg(cerulion_period_park)]
        eprintln!(
            "syscall-probe predicted_parks={} predicted_bell_wakes={} \
             predicted_rings_before_park={} learner_entry_arrivals={}",
            data.predicted_parks.load(Ordering::Relaxed),
            data.predicted_bell_wakes.load(Ordering::Relaxed),
            data.predicted_rings_before_park.load(Ordering::Relaxed),
            data.learner_entry_arrivals.load(Ordering::Relaxed)
        );

        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// The period-learned park's switch on real waits. Each arm sets `CERULION_RMW_PERIOD_PARK`
/// and `CERULION_MONITOR_WAIT` and runs three waits on a fresh wait set: one after a publish
/// (ready, and its take delivers the message), one that times out with nothing, and one after
/// a second publish (ready at its entry pass, and its take delivers). `predicting_waits`
/// counts the waits that ran the learned park, and `learner_entry_arrivals` the second
/// message, which only the learners' entry read observes: 3 and 1, unless either flag is
/// `0`, where both stay 0 and the wait is the stock one. The park runs only where a ring
/// wakes it (Linux) and the CPU has a monitor-wait primitive; elsewhere every arm counts 0,
/// and every arm still delivers.
#[cfg(cerulion_period_park)]
#[test]
#[serial]
fn the_period_park_switch_turns_the_learned_park_off_and_every_arm_delivers() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    let _monitor_unset = MonitorWaitUnset::new();
    let _period_unset = PeriodParkUnset::new();
    let runs_here =
        cfg!(target_os = "linux") && cerulion_core::monitor_wait::monitor_wait_available();
    // (CERULION_RMW_PERIOD_PARK, CERULION_MONITOR_WAIT, both waits run the learned park)
    let arms: [(Option<&str>, Option<&str>, bool); 6] = [
        (None, None, runs_here),
        (Some("1"), None, runs_here),
        (Some("on"), None, runs_here),
        (Some("0"), None, false),
        (None, Some("0"), false),
        (Some("1"), Some("0"), false),
    ];
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevPs{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_ps_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        for (k, (period, monitor, expect)) in arms.into_iter().enumerate() {
            let _period = period.map(|v| EnvVarGuard::set("CERULION_RMW_PERIOD_PARK", v));
            let _monitor = monitor.map(|v| EnvVarGuard::set("CERULION_MONITOR_WAIT", v));
            let arm = format!(
                "arm {k}: CERULION_RMW_PERIOD_PARK {period:?}, CERULION_MONITOR_WAIT {monitor:?}"
            );
            let topic = CString::new(format!("/rmw_wev/ps/{suffix}/{k}")).expect("topic");
            let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
            assert!(!subscription.is_null(), "{arm}");
            let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
            assert!(!publisher.is_null(), "{arm}");
            let ws = rmw_create_wait_set(context, 8);
            let data = &*((*ws).data as *const WaitSetData);
            let msg = CPoint {
                x: f64::from(k as u32),
                y: 2.5,
                z: -0.75,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK,
                "{arm}"
            );
            // One wait on the subscription: the wait's code, and whether it was ready.
            let wait = |ms: u32| {
                let mut slot = [(*subscription).data];
                let mut subs = ffi::rmw_subscriptions_t {
                    subscriber_count: 1,
                    subscribers: slot.as_mut_ptr(),
                };
                let t = ffi::rmw_time_t {
                    sec: 0,
                    nsec: u64::from(ms) * 1_000_000,
                };
                let ret = rmw_wait(
                    &mut subs,
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    std::ptr::null_mut(),
                    ws,
                    &t,
                );
                (ret, !slot[0].is_null())
            };
            let take = || {
                let mut out = CPoint::default();
                let mut taken = false;
                assert_eq!(
                    rmw_take(
                        subscription,
                        &mut out as *mut _ as *mut c_void,
                        &mut taken,
                        std::ptr::null_mut()
                    ),
                    RMW_RET_OK,
                    "{arm}"
                );
                assert!(taken, "{arm}: the take delivers");
                out
            };
            assert_eq!(
                wait(1000),
                (RMW_RET_OK, true),
                "{arm}: the publish is ready"
            );
            assert_eq!(take(), msg, "{arm}: payload oracle");
            assert_eq!(
                wait(20),
                (ffi::RMW_RET_TIMEOUT, false),
                "{arm}: nothing else was published"
            );
            let second = CPoint {
                x: -msg.x - 1.0,
                ..msg
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &second as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK,
                "{arm}"
            );
            assert_eq!(
                wait(1000),
                (RMW_RET_OK, true),
                "{arm}: the second publish is ready"
            );
            assert_eq!(take(), second, "{arm}: second payload oracle");
            assert_eq!(
                data.predicting_waits.load(Ordering::Relaxed),
                if expect { 3 } else { 0 },
                "{arm}: waits that ran the learned park"
            );
            assert_eq!(
                data.learner_entry_arrivals.load(Ordering::Relaxed),
                u64::from(expect),
                "{arm}: the second message, read by the third wait's entry pass"
            );
            assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
            assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
            assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        }
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

// =====================================================================
// One wake channel per wait set (guard conditions register on it)
// =====================================================================

/// Resets the test seams on drop, so a failed assertion cannot leak a
/// lengthened block cap or a forced creation failure into later tests.
struct SeamReset;

impl Drop for SeamReset {
    fn drop(&mut self) {
        test_seams::set_block_cap_override_ms(0);
        test_seams::set_fail_guard_wake_create(false);
    }
}

fn open_fds() -> usize {
    std::fs::read_dir("/proc/self/fd")
        .map(|d| d.count())
        .unwrap_or(0)
}

unsafe fn wait_on_guards(
    ws: *mut ffi::rmw_wait_set_t,
    gcs: &[*mut ffi::rmw_guard_condition_t],
    timeout: ffi::rmw_time_t,
) -> (ffi::rmw_ret_t, Vec<bool>) {
    let mut ptrs: Vec<*mut c_void> = gcs.iter().map(|g| (**g).data).collect();
    let n = ptrs.len();
    let mut guards = ffi::rmw_guard_conditions_t {
        guard_condition_count: n,
        guard_conditions: ptrs.as_mut_ptr(),
    };
    let ret = rmw_wait(
        std::ptr::null_mut(),
        &mut guards,
        std::ptr::null_mut(),
        std::ptr::null_mut(),
        std::ptr::null_mut(),
        ws,
        &timeout,
    );
    let ready = ptrs.iter().map(|p| !p.is_null()).collect();
    (ret, ready)
}

fn guard_waiter_count(gc: *mut ffi::rmw_guard_condition_t) -> usize {
    unsafe {
        let state = &*((*gc).data as *const runtime::GuardConditionState);
        state.waiter_count()
    }
}

/// Stress: triggers land before, during and after registration from
/// another thread, with the block cap lengthened (test builds only) so a
/// missed wake is not rescued by the 20 ms cap within the bound. Every
/// round must return ready well under the lengthened cap, and the
/// missed-wake counter must stay 0.
#[test]
#[serial]
fn guard_wake_stress_never_misses_a_trigger_with_the_cap_lengthened() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    test_seams::set_block_cap_override_ms(10_000);
    let _seam_reset = SeamReset;
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_gs_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 4);
        let misses_before = test_seams::guard_wake_cap_misses();
        let mut worst = Duration::ZERO;
        const ROUNDS: u64 = 300;
        for round in 0..ROUNDS {
            // Spread the trigger across the registration window.
            let delay = Duration::from_micros((round * 37) % 3000);
            let gc_addr = gc as usize;
            let trig = std::thread::spawn(move || {
                std::thread::sleep(delay);
                let t0 = Instant::now();
                assert_eq!(
                    rmw_trigger_guard_condition(gc_addr as *mut ffi::rmw_guard_condition_t),
                    RMW_RET_OK
                );
                t0
            });
            let start = Instant::now();
            let (ret, ready) = wait_on_guards(ws, &[gc], ffi::rmw_time_t { sec: 30, nsec: 0 });
            let took = start.elapsed();
            let _ = trig.join().unwrap();
            assert_eq!(
                ret, RMW_RET_OK,
                "round {round}: trigger missed (took {took:?})"
            );
            assert!(ready[0], "round {round}: guard not ready");
            assert!(
                took < Duration::from_secs(5),
                "round {round}: wait took {took:?}, a missed wake"
            );
            worst = worst.max(took);
        }
        let misses = test_seams::guard_wake_cap_misses() - misses_before;
        eprintln!("guard-wake stress: rounds={ROUNDS} worst_wait={worst:?} cap_misses={misses}");
        assert_eq!(misses, 0, "missed-wake counter must stay 0");
        assert_eq!(guard_waiter_count(gc), 0, "registration must be released");
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A trigger lands after registration and before the recheck, through the
/// seam. The trigger rings the channel because the wait is already on the
/// guard's list, so this test passes with or without the recheck. It checks
/// that the seam fired once and that the wait returns the guard ready.
/// The recheck itself is pinned by
/// `a_trigger_before_registration_is_found_by_the_recheck`.
#[test]
#[serial]
fn a_trigger_between_registration_and_recheck_is_served() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_gr_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 4);
        let fired = test_seams::triggers_after_register_fired();
        let g = gc as usize;
        let _arm = test_seams::TriggerAfterRegisterGuard::arm(move || {
            assert_eq!(
                rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t),
                RMW_RET_OK
            );
        });
        let start = Instant::now();
        let (ret, ready) = wait_on_guards(ws, &[gc], ffi::rmw_time_t { sec: 5, nsec: 0 });
        assert_eq!(test_seams::triggers_after_register_fired() - fired, 1);
        assert_eq!(ret, RMW_RET_OK);
        assert!(ready[0]);
        assert!(start.elapsed() < Duration::from_secs(2));
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Two wait sets blocked on one guard (undefined by rcl/wait.h, but we
/// still pin deterministic behavior matching main): one trigger is returned
/// ready by exactly one wait set, the losing wait set keeps waiting without
/// returning early or spinning, and the next trigger wakes the second wait
/// set.
#[test]
#[serial]
fn two_wait_sets_on_one_guard_each_trigger_wakes_one() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_g2_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        let ws1 = rmw_create_wait_set(context, 4);
        let ws2 = rmw_create_wait_set(context, 4);
        let (tx, rx) = std::sync::mpsc::channel();
        let spawn = |id: u8, ws: *mut ffi::rmw_wait_set_t| {
            let (w, g) = (ws as usize, gc as usize);
            let tx = tx.clone();
            std::thread::spawn(move || {
                let res = wait_on_guards(
                    w as *mut ffi::rmw_wait_set_t,
                    &[g as *mut ffi::rmw_guard_condition_t],
                    ffi::rmw_time_t { sec: 5, nsec: 0 },
                );
                let _ = tx.send((id, res));
            })
        };
        let h1 = spawn(1, ws1);
        let h2 = spawn(2, ws2);
        let deadline = Instant::now() + Duration::from_secs(3);
        while (blocks_entered(ws1) == 0 || blocks_entered(ws2) == 0 || guard_waiter_count(gc) < 2)
            && Instant::now() < deadline
        {
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(guard_waiter_count(gc), 2, "both wait sets must register");

        // First trigger: exactly one wait set consumes the flag and returns ready.
        let t0 = Instant::now();
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let (first_id, (r1, ok1)) = rx
            .recv_timeout(Duration::from_secs(2))
            .expect("first wait set must wake promptly");
        let took1 = t0.elapsed();
        assert_eq!(r1, RMW_RET_OK, "first wake returned {r1} after {took1:?}");
        assert!(ok1[0], "first wake must report the guard ready");

        // The losing wait set must keep waiting: no early return and no spinning.
        let loser_ws = if first_id == 1 { ws2 } else { ws1 };
        let cpu_before = process_cpu();
        let blocks_before = blocks_entered(loser_ws);
        assert!(
            rx.recv_timeout(Duration::from_millis(150)).is_err(),
            "losing wait set must not return early after the first trigger"
        );
        let cpu_delta = process_cpu().saturating_sub(cpu_before);
        let blocks_delta = blocks_entered(loser_ws).saturating_sub(blocks_before);
        eprintln!("two-wait-sets loser idle 150ms: cpu={cpu_delta:?} blocks={blocks_delta}");
        assert!(
            cpu_delta < Duration::from_millis(50),
            "losing wait set spun while waiting: cpu={cpu_delta:?} blocks={blocks_delta}"
        );
        assert!(
            blocks_delta < 300,
            "losing wait set churned blocks while waiting: blocks={blocks_delta}"
        );

        // Second trigger: the losing wait set wakes and returns ready.
        let t1 = Instant::now();
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let (second_id, (r2, ok2)) = rx
            .recv_timeout(Duration::from_secs(2))
            .expect("second wait set must wake on the next trigger");
        let took2 = t1.elapsed();
        assert_ne!(second_id, first_id);
        assert_eq!(r2, RMW_RET_OK, "second wake returned {r2} after {took2:?}");
        assert!(ok2[0], "second wake must report the guard ready");

        h1.join().unwrap();
        h2.join().unwrap();
        let loser_data = &*((*loser_ws).data as *const WaitSetData);
        assert_eq!(
            loser_data.spin_probes.load(Ordering::Relaxed),
            0,
            "losing wait set must not spin under CERULION_LIVE_SPIN_US=0"
        );
        assert_eq!(guard_waiter_count(gc), 0);
        assert_eq!(rmw_destroy_wait_set(ws1), RMW_RET_OK);
        assert_eq!(rmw_destroy_wait_set(ws2), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Guards created and destroyed while another wait is blocked on a
/// different guard: the blocked wait still wakes on its own trigger, and
/// open files return to the baseline (one channel per wait set).
#[test]
#[serial]
fn guards_created_and_destroyed_while_another_waits() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_gd_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 4);
        // Warm up: the first blocking wait creates the wait set's channel.
        let warm = std::thread::spawn({
            let (w, g) = (ws as usize, gc as usize);
            move || {
                wait_on_guards(
                    w as *mut ffi::rmw_wait_set_t,
                    &[g as *mut ffi::rmw_guard_condition_t],
                    ffi::rmw_time_t {
                        sec: 0,
                        nsec: 50_000_000,
                    },
                )
            }
        });
        let _ = warm.join().unwrap();
        let base = open_fds();
        let mut made = Vec::with_capacity(200);
        for i in 0..200 {
            let g = rmw_create_guard_condition(context);
            assert!(!g.is_null(), "guard creation {i} returned null");
            made.push(g);
        }
        let after_create = open_fds();
        let (w, g) = (ws as usize, gc as usize);
        let h = std::thread::spawn(move || {
            wait_on_guards(
                w as *mut ffi::rmw_wait_set_t,
                &[g as *mut ffi::rmw_guard_condition_t],
                ffi::rmw_time_t { sec: 5, nsec: 0 },
            )
        });
        let deadline = Instant::now() + Duration::from_secs(3);
        while guard_waiter_count(gc) < 1 && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(1));
        }
        assert_eq!(
            guard_waiter_count(gc),
            1,
            "waiter did not register on guard before churn loop"
        );
        for m in &made {
            assert_eq!(rmw_trigger_guard_condition(*m), RMW_RET_OK);
            assert_eq!(rmw_destroy_guard_condition(*m), RMW_RET_OK);
        }
        assert_eq!(rmw_trigger_guard_condition(gc), RMW_RET_OK);
        let (ret, ready) = h.join().unwrap();
        assert_eq!(ret, RMW_RET_OK);
        assert!(ready[0]);
        let after = open_fds();
        eprintln!("guard churn fds: base={base} after_create={after_create} end={after}");
        if base > 0 {
            assert!(
                after_create <= base,
                "creating guards must not open files: {base} -> {after_create}"
            );
            assert!(after <= base, "open files leaked: {base} -> {after}");
        }
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A trigger racing the wait's timeout is either returned by that call or
/// by the next one, never lost.
#[test]
#[serial]
fn a_trigger_racing_a_timeout_is_never_lost() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_gt_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 4);
        for round in 0..100u64 {
            let delay = Duration::from_micros(18_000 + (round * 53) % 6_000);
            let g = gc as usize;
            let trig = std::thread::spawn(move || {
                std::thread::sleep(delay);
                rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t)
            });
            let (ret, ready) = wait_on_guards(
                ws,
                &[gc],
                ffi::rmw_time_t {
                    sec: 0,
                    nsec: 20_000_000,
                },
            );
            assert_eq!(trig.join().unwrap(), RMW_RET_OK);
            let served = ret == RMW_RET_OK && ready[0];
            if !served {
                let (ret2, ready2) = wait_on_guards(ws, &[gc], ffi::rmw_time_t { sec: 1, nsec: 0 });
                assert_eq!(ret2, RMW_RET_OK, "round {round}: trigger lost");
                assert!(ready2[0], "round {round}: trigger lost");
            }
        }
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Wake channel creation failing: the wait still returns the trigger, at
/// the 20 ms cap, and logs the existing warning once for the wait set.
#[test]
#[serial]
fn guard_wake_creation_failure_falls_back_to_the_cap_with_one_warning() {
    struct WarningCounter(std::sync::Arc<std::sync::atomic::AtomicUsize>);
    impl tracing::Subscriber for WarningCounter {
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
                fn record_debug(
                    &mut self,
                    field: &tracing::field::Field,
                    value: &dyn std::fmt::Debug,
                ) {
                    if field.name() == "message" {
                        self.0 = format!("{value:?}");
                    }
                }
            }
            if *event.metadata().level() != tracing::Level::WARN {
                return;
            }
            let mut msg = Message(String::new());
            event.record(&mut msg);
            if msg.0.contains("guard-condition doorbell creation failed") {
                self.0.fetch_add(1, Ordering::Relaxed);
            }
        }
        fn enter(&self, _: &tracing::span::Id) {}
        fn exit(&self, _: &tracing::span::Id) {}
    }

    let warnings = std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0));
    let _log_guard =
        tracing::subscriber::set_default(WarningCounter(std::sync::Arc::clone(&warnings)));
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    let _seam_reset = SeamReset;
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_gf_{suffix}"));
        // Create and warm up the second wait set before forcing creation
        // failure so only ws fails creation and logs the one warning.
        let gc2 = rmw_create_guard_condition(context);
        let ws2 = rmw_create_wait_set(context, 4);
        let _ = wait_on_guards(
            ws2,
            &[gc2],
            ffi::rmw_time_t {
                sec: 0,
                nsec: 1_000_000,
            },
        );

        test_seams::set_fail_guard_wake_create(true);
        let gc = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 4);
        let mut worst = Duration::ZERO;
        for round in 0..5 {
            let g = gc as usize;
            let trig = std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(5));
                let t0 = Instant::now();
                let rc = rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t);
                (rc, t0)
            });
            let (ret, ready) = wait_on_guards(ws, &[gc], ffi::rmw_time_t { sec: 5, nsec: 0 });
            let t1 = Instant::now();
            let (trig_rc, t0) = trig.join().unwrap();
            let took = t1.saturating_duration_since(t0);
            assert_eq!(trig_rc, RMW_RET_OK);
            assert_eq!(ret, RMW_RET_OK, "round {round}");
            assert!(ready[0]);
            assert!(took < Duration::from_millis(500), "round {round}: {took:?}");
            worst = worst.max(took);
        }
        eprintln!("creation failure fallback: worst={worst:?}");

        // Second wait set on another thread, waiting on its own guard with
        // a 1 ms timeout. Its calls compete for the process-wide 20 ms
        // publisher pump while ws backs off to the 20 ms cap (40 ms delay
        // before triggering). Without the guard read after a timed-out
        // block, ws only notices the trigger when it wins the pump.
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let busy = {
            let stop = std::sync::Arc::clone(&stop);
            let (w2, g2) = (ws2 as usize, gc2 as usize);
            std::thread::spawn(move || {
                while !stop.load(Ordering::Relaxed) {
                    let _ = wait_on_guards(
                        w2 as *mut ffi::rmw_wait_set_t,
                        &[g2 as *mut ffi::rmw_guard_condition_t],
                        ffi::rmw_time_t {
                            sec: 0,
                            nsec: 1_000_000,
                        },
                    );
                }
            })
        };
        const BUSY_ROUNDS: usize = 30;
        let mut busy_times = Vec::with_capacity(BUSY_ROUNDS);
        for round in 0..BUSY_ROUNDS {
            let g = gc as usize;
            let trig = std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(40));
                let t0 = Instant::now();
                let rc = rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t);
                (rc, t0)
            });
            let (ret, ready) = wait_on_guards(ws, &[gc], ffi::rmw_time_t { sec: 5, nsec: 0 });
            let t1 = Instant::now();
            let (trig_rc, t0) = trig.join().unwrap();
            let took = t1.saturating_duration_since(t0);
            assert_eq!(trig_rc, RMW_RET_OK);
            assert_eq!(ret, RMW_RET_OK, "busy round {round}");
            assert!(ready[0]);
            busy_times.push(took);
        }
        stop.store(true, Ordering::Relaxed);
        busy.join().unwrap();
        busy_times.sort_unstable();
        let median_busy = busy_times[busy_times.len() / 2];
        let worst_busy = *busy_times.last().unwrap();
        eprintln!(
            "creation failure fallback with a second wait set: rounds={BUSY_ROUNDS} median={median_busy:?} worst={worst_busy:?}"
        );
        assert!(
            worst_busy < Duration::from_millis(500),
            "worst trigger-to-return {worst_busy:?} (median {median_busy:?}), guards not read after a timed-out block"
        );
        assert_eq!(rmw_destroy_wait_set(ws2), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc2), RMW_RET_OK);
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
    let n = warnings.load(Ordering::Relaxed);
    assert_eq!(n, 1, "expected one creation-failure warning, got {n}");
}

/// Deterministic missed-wake catcher: a trigger lands after the entry
/// probe and before the wait is on the guard's list, with the block cap
/// lengthened to 10 s (test builds only). Only the recheck after
/// registration can find it; without the recheck the wait sits until the
/// lengthened cap and fails the bound.
#[test]
#[serial]
fn a_trigger_before_registration_is_found_by_the_recheck() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    test_seams::set_block_cap_override_ms(10_000);
    let _seam_reset = SeamReset;
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_gb_{suffix}"));
        let gc = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 4);
        // A first call that times out disarms the entry spin, so the next
        // call probes once and then blocks.
        let (ret, _) = wait_on_guards(ws, &[gc], ffi::rmw_time_t { sec: 0, nsec: 0 });
        assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
        let fired = test_seams::triggers_before_register_fired();
        let g = gc as usize;
        let _arm = test_seams::TriggerBeforeRegisterGuard::arm(move || {
            assert_eq!(
                rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t),
                RMW_RET_OK
            );
        });
        let start = Instant::now();
        let (ret, ready) = wait_on_guards(ws, &[gc], ffi::rmw_time_t { sec: 30, nsec: 0 });
        let took = start.elapsed();
        assert_eq!(test_seams::triggers_before_register_fired() - fired, 1);
        assert_eq!(
            ret, RMW_RET_OK,
            "trigger before registration missed (took {took:?})"
        );
        assert!(ready[0]);
        assert!(
            took < Duration::from_secs(5),
            "wait took {took:?}: the trigger before registration was not found by the recheck"
        );
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// A guard destroyed right after a wait on it returns leaves nothing
/// registered, and the next waits on the other guards still work.
#[test]
#[serial]
fn a_guard_destroyed_after_its_wait_returns_leaves_nothing_registered() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    unsafe {
        let suffix = unique_suffix();
        let (context, node, _opts) = setup_node(&format!("wev_gx_{suffix}"));
        let a = rmw_create_guard_condition(context);
        let b = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 4);
        for round in 0..20 {
            let g = a as usize;
            let trig = std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(2));
                rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t)
            });
            let (ret, ready) = wait_on_guards(ws, &[a, b], ffi::rmw_time_t { sec: 5, nsec: 0 });
            assert_eq!(trig.join().unwrap(), RMW_RET_OK);
            assert_eq!(ret, RMW_RET_OK, "round {round}");
            assert!(ready[0], "round {round}");
            assert_eq!(
                guard_waiter_count(a),
                0,
                "round {round}: a still registered"
            );
            assert_eq!(
                guard_waiter_count(b),
                0,
                "round {round}: b still registered"
            );
        }
        assert_eq!(rmw_destroy_guard_condition(a), RMW_RET_OK);
        let g = b as usize;
        let trig = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(2));
            rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t)
        });
        let start = Instant::now();
        let (ret, ready) = wait_on_guards(ws, &[b], ffi::rmw_time_t { sec: 5, nsec: 0 });
        assert_eq!(trig.join().unwrap(), RMW_RET_OK);
        assert_eq!(ret, RMW_RET_OK);
        assert!(ready[0]);
        assert!(start.elapsed() < Duration::from_secs(2));
        assert_eq!(guard_waiter_count(b), 0);
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(b), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

/// Period parking on: a trigger lands before registration, so only the
/// recheck finds it. The recheck must skip the predicted plan too. Without
/// that, the predicted wait runs before `skip_block` ends the call, so the
/// call still returns promptly and only `predicted_parks` shows the
/// difference. A control wait first shows that a prediction is due under
/// the same conditions. Prints NOT TESTED when this runner cannot predict.
#[cfg(cerulion_period_park)]
#[test]
#[serial]
fn a_trigger_before_registration_skips_the_predicted_plan() {
    let _spin = EnvVarGuard::set("CERULION_LIVE_SPIN_US", "0");
    let _monitor_unset = MonitorWaitUnset::new();
    let _period_unset = PeriodParkUnset::new();
    let runs_here =
        cfg!(target_os = "linux") && cerulion_core::monitor_wait::monitor_wait_available();
    if !runs_here {
        eprintln!(
            "NOT TESTED: a_trigger_before_registration_skips_the_predicted_plan: period-learned park is unavailable on this platform/CPU"
        );
        return;
    }
    test_seams::set_block_cap_override_ms(10_000);
    let _seam_reset = SeamReset;
    unsafe {
        let suffix = unique_suffix();
        let ts = point_ts(&format!("WevGp{suffix}"));
        let (context, node, _opts) = setup_node(&format!("wev_gp_{suffix}"));
        let qos = default_qos();
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let topic = CString::new(format!("/rmw_wev/gp/{suffix}")).expect("topic");
        let subscription = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
        let publisher = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
        assert!(!subscription.is_null() && !publisher.is_null());
        let gc = rmw_create_guard_condition(context);
        let ws = rmw_create_wait_set(context, 8);
        let data = &*((*ws).data as *const WaitSetData);
        let wait = |ms: u64| {
            let mut slot = [(*subscription).data];
            let mut subs = ffi::rmw_subscriptions_t {
                subscriber_count: 1,
                subscribers: slot.as_mut_ptr(),
            };
            let mut gc_ptrs = [(*gc).data];
            let mut guards = ffi::rmw_guard_conditions_t {
                guard_condition_count: 1,
                guard_conditions: gc_ptrs.as_mut_ptr(),
            };
            let t = ffi::rmw_time_t {
                sec: ms / 1000,
                nsec: (ms % 1000) * 1_000_000,
            };
            let ret = rmw_wait(
                &mut subs,
                &mut guards,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws,
                &t,
            );
            (ret, !gc_ptrs[0].is_null())
        };
        // Teach the learner a regular 10 ms period.
        let mut next_publish = Instant::now();
        for k in 0..30u32 {
            let msg = CPoint {
                x: f64::from(k),
                y: 0.0,
                z: 0.0,
            };
            assert_eq!(
                rmw_publish(
                    publisher,
                    &msg as *const _ as *const c_void,
                    std::ptr::null_mut()
                ),
                RMW_RET_OK
            );
            let _ = wait(100);
            let mut out = CPoint::default();
            let mut taken = false;
            loop {
                assert_eq!(
                    rmw_take(
                        subscription,
                        &mut out as *mut _ as *mut c_void,
                        &mut taken,
                        std::ptr::null_mut()
                    ),
                    RMW_RET_OK
                );
                if !taken {
                    break;
                }
            }
            // Pace on an absolute deadline so the time spent in wait and
            // take does not stretch the 10 ms period the learner sees.
            next_publish += Duration::from_millis(10);
            // A stall longer than the period restarts the schedule instead
            // of publishing a burst to catch up.
            next_publish = next_publish.max(Instant::now());
            while Instant::now() < next_publish {
                std::hint::spin_loop();
            }
        }
        // Keep the 10 ms publisher running, so the learner keeps
        // predicting while the waits below block.
        let stop = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
        let feeder = {
            let stop = std::sync::Arc::clone(&stop);
            let p = publisher as usize;
            std::thread::spawn(move || {
                let msg = CPoint {
                    x: 1.0,
                    y: 0.0,
                    z: 0.0,
                };
                let mut next = Instant::now();
                while !stop.load(Ordering::Relaxed) {
                    let _ = rmw_publish(
                        p as *mut ffi::rmw_publisher_t,
                        &msg as *const _ as *const c_void,
                        std::ptr::null_mut(),
                    );
                    // Deadline pacing keeps the feeder's period near 10 ms
                    // even when a sleep would overshoot under runner load.
                    next += Duration::from_millis(10);
                    next = next.max(Instant::now());
                    while Instant::now() < next && !stop.load(Ordering::Relaxed) {
                        std::hint::spin_loop();
                    }
                }
            })
        };
        let drain = || {
            let mut out = CPoint::default();
            let mut taken = false;
            loop {
                assert_eq!(
                    rmw_take(
                        subscription,
                        &mut out as *mut _ as *mut c_void,
                        &mut taken,
                        std::ptr::null_mut()
                    ),
                    RMW_RET_OK
                );
                if !taken {
                    break;
                }
            }
        };
        // Control: waits that block with no guard trigger. A prediction
        // that is due shows as a predicted park.
        let parks_before = data.predicted_parks.load(Ordering::Relaxed);
        let mut parks_control = parks_before;
        // Up to five rounds of 20 control waits. One round can miss a
        // predicted park when the learner is still settling, and the
        // rounds stop as soon as one predicted park is recorded.
        for _ in 0..5 {
            for _ in 0..20 {
                let _ = wait(50);
                drain();
            }
            parks_control = data.predicted_parks.load(Ordering::Relaxed);
            if parks_control > parks_before {
                break;
            }
        }
        if parks_control <= parks_before {
            stop.store(true, Ordering::Relaxed);
            feeder.join().unwrap();
            let _ = rmw_destroy_wait_set(ws);
            let _ = rmw_destroy_guard_condition(gc);
            let _ = rmw_destroy_publisher(node, publisher);
            let _ = rmw_destroy_subscription(node, subscription);
            let _ = rmw_destroy_node(node);
            panic!(
                "control waits recorded no predicted park on a capable runner ({parks_before} -> {parks_control})"
            );
        }
        // Seam case under the same conditions. The feeder keeps running, so
        // a message can arrive before wait starts and make the entry probe
        // return early without reaching registration. Drain and retry up to
        // a bounded limit until the hook fires, and stop on the exact wait
        // where it fired so a missed wake cannot be retried into a pass.
        let fired = test_seams::triggers_before_register_fired();
        let g = gc as usize;
        let _arm = test_seams::TriggerBeforeRegisterGuard::arm(move || {
            assert_eq!(
                rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t),
                RMW_RET_OK
            );
        });
        const MAX_SEAM_ATTEMPTS: usize = 50;
        let mut seam_outcome = None;
        for attempt in 0..MAX_SEAM_ATTEMPTS {
            drain();
            let parks_before_attempt = data.predicted_parks.load(Ordering::Relaxed);
            let start = Instant::now();
            let (ret, ready) = wait(30_000);
            let took = start.elapsed();
            let parks_after_attempt = data.predicted_parks.load(Ordering::Relaxed);
            let fired_now = test_seams::triggers_before_register_fired() - fired;
            if fired_now > 0 {
                seam_outcome = Some((
                    attempt + 1,
                    fired_now,
                    ret,
                    ready,
                    took,
                    parks_before_attempt,
                    parks_after_attempt,
                ));
                break;
            }
        }
        stop.store(true, Ordering::Relaxed);
        feeder.join().unwrap();
        let (attempts, fired_delta, ret, ready, took, parks_before_seam, parks_after) =
            seam_outcome.unwrap_or_else(|| {
                panic!(
                    "trigger-before-register hook never fired within {MAX_SEAM_ATTEMPTS} waits (subscription was always ready at entry)"
                )
            });
        eprintln!(
            "period park recheck: attempts={attempts} predicted_parks control {parks_before} -> {parks_control}, seam {parks_before_seam} -> {parks_after}, took {took:?}"
        );
        assert_eq!(fired_delta, 1);
        assert_eq!(
            ret, RMW_RET_OK,
            "trigger before registration missed (took {took:?})"
        );
        assert!(ready);
        assert_eq!(
            parks_after, parks_before_seam,
            "the predicted plan ran after the recheck"
        );
        assert_eq!(rmw_destroy_wait_set(ws), RMW_RET_OK);
        assert_eq!(rmw_destroy_guard_condition(gc), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(node, publisher), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(node, subscription), RMW_RET_OK);
        assert_eq!(rmw_destroy_node(node), RMW_RET_OK);
    }
}

#[cfg(not(cerulion_period_park))]
#[test]
fn a_trigger_before_registration_skips_the_predicted_plan() {
    eprintln!(
        "NOT TESTED: a_trigger_before_registration_skips_the_predicted_plan: this build does not carry the period-learned park"
    );
}
