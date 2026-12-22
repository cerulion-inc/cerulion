// SPDX-License-Identifier: AGPL-3.0-only
#![cfg(unix)]
//! Integration tests for truthful ROS 2 RMW matched/unmatched events,
//! wait-set wakeups, event/entity callbacks, unsupported event diagnostics,
//! and cross-process peer lifecycle (late join, clean departure, SIGKILL).
//!
//! Shares the iceoryx2 SHM singleton, so run serial:
//!
//! ```bash
//! cargo test -p rmw_cerulion --test rmw_matched_events_test -- --test-threads=1
//! ```

use serial_test::serial;
use std::ffi::CString;
use std::os::raw::{c_char, c_void};
use std::sync::atomic::{AtomicU64, Ordering};
#[cfg(cerulion_has_matched_events)]
use std::time::{Duration, Instant};

use rmw_cerulion::ffi::{self, RMW_RET_OK, RMW_RET_UNSUPPORTED};
use rmw_cerulion::*;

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
            message_namespace_: cstr("rmw_matched_events__msg"),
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

fn unique_topic(prefix: &str) -> String {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::SystemTime::UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos() as u64;
    let seq = UNIQUE.fetch_add(1, Ordering::Relaxed);
    format!("/{prefix}_{}_{}_{}", std::process::id(), nanos, seq)
}

struct RmwSession {
    ctx: Box<ffi::rmw_context_t>,
    node: *mut ffi::rmw_node_t,
}

impl RmwSession {
    fn new(name: &str) -> Self {
        let mut opts = ffi::rmw_init_options_t::default();
        let mut ctx = Box::new(ffi::rmw_context_t::default());
        // SAFETY: Valid pointers for rmw_init_options_init / rmw_init / rmw_create_node.
        unsafe {
            let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
            assert_eq!(rmw_init_options_init(&mut opts, allocator), RMW_RET_OK);
            assert_eq!(rmw_init(&opts, &mut *ctx), RMW_RET_OK);
            let cname = CString::new(name).unwrap();
            let cns = CString::new("/").unwrap();
            let node = rmw_create_node(&mut *ctx, cname.as_ptr(), cns.as_ptr());
            assert!(!node.is_null());
            let _ = rmw_init_options_fini(&mut opts);
            Self { ctx, node }
        }
    }

    fn create_pub(
        &self,
        topic: &str,
        ts: *const ffi::rosidl_message_type_support_t,
    ) -> *mut ffi::rmw_publisher_t {
        let ctopic = CString::new(topic).unwrap();
        let qos = ffi::rmw_qos_profile_t::default();
        let opts = ffi::rmw_publisher_options_t::default();
        // SAFETY: Valid node, type support, topic, QoS, and publisher options.
        let p = unsafe { rmw_create_publisher(self.node, ts, ctopic.as_ptr(), &qos, &opts) };
        assert!(!p.is_null());
        p
    }

    fn create_sub(
        &self,
        topic: &str,
        ts: *const ffi::rosidl_message_type_support_t,
    ) -> *mut ffi::rmw_subscription_t {
        let ctopic = CString::new(topic).unwrap();
        let qos = ffi::rmw_qos_profile_t::default();
        let opts = ffi::rmw_subscription_options_t::default();
        // SAFETY: Valid node, type support, topic, QoS, and subscription options.
        let s = unsafe { rmw_create_subscription(self.node, ts, ctopic.as_ptr(), &qos, &opts) };
        assert!(!s.is_null());
        s
    }
}

impl Drop for RmwSession {
    fn drop(&mut self) {
        // SAFETY: Owned node and context created in `RmwSession::new`.
        unsafe {
            let _ = rmw_destroy_node(self.node);
            let _ = rmw_shutdown(&mut *self.ctx);
            let _ = rmw_context_fini(&mut *self.ctx);
        }
    }
}

#[cfg(cerulion_has_matched_events)]
fn wait_for_matched_event(
    ctx: &mut ffi::rmw_context_t,
    ev: &mut ffi::rmw_event_t,
    timeout: Duration,
) -> Option<ffi::rmw_matched_status_t> {
    let deadline = Instant::now() + timeout;
    // SAFETY: Creating a wait set owned for the duration of this helper.
    let ws = unsafe { rmw_create_wait_set(ctx, 4) };
    assert!(!ws.is_null());
    let mut out = None;
    while Instant::now() < deadline {
        let mut ev_ptrs: [*mut c_void; 1] = [ev as *mut ffi::rmw_event_t as *mut c_void];
        let mut events = ffi::rmw_events_t {
            event_count: 1,
            events: ev_ptrs.as_mut_ptr(),
        };
        let rem = deadline.saturating_duration_since(Instant::now());
        let step = rem.min(Duration::from_millis(200));
        let wait_time = ffi::rmw_time_t {
            sec: step.as_secs(),
            nsec: u64::from(step.subsec_nanos()),
        };
        // SAFETY: Valid wait set, events array, and timeout pointer.
        let rc = unsafe {
            rmw_wait(
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                &mut events,
                ws,
                &wait_time,
            )
        };
        if rc == RMW_RET_OK && !ev_ptrs[0].is_null() {
            let mut status = ffi::rmw_matched_status_t::default();
            let mut taken = false;
            // SAFETY: Valid event handle, `rmw_matched_status_t` out-param, and `taken` flag.
            let take_rc = unsafe {
                rmw_take_event(
                    ev,
                    &mut status as *mut ffi::rmw_matched_status_t as *mut c_void,
                    &mut taken,
                )
            };
            assert_eq!(take_rc, RMW_RET_OK);
            if taken {
                out = Some(status);
                break;
            }
        }
    }
    // SAFETY: Destroying the wait set created above.
    unsafe {
        let _ = rmw_destroy_wait_set(ws);
    }
    out
}

#[test]
#[serial]
fn unsupported_event_types_return_unsupported_and_set_named_error() {
    let sess = RmwSession::new("unsupported_event_test");
    let topic = unique_topic("unsupported_ev");
    let ts = point_ts("UnsupportedEvPoint");
    let pub_h = sess.create_pub(&topic, ts);
    let sub_h = sess.create_sub(&topic, ts);

    #[cfg(cerulion_has_matched_events)]
    {
        assert!(rmw_event_type_is_supported(
            ffi::RMW_EVENT_PUBLICATION_MATCHED
        ));
        assert!(rmw_event_type_is_supported(
            ffi::RMW_EVENT_SUBSCRIPTION_MATCHED
        ));
    }

    assert!(!rmw_event_type_is_supported(
        ffi::RMW_EVENT_OFFERED_QOS_INCOMPATIBLE
    ));
    assert!(!rmw_event_type_is_supported(
        ffi::RMW_EVENT_REQUESTED_DEADLINE_MISSED
    ));
    assert!(!rmw_event_type_is_supported(ffi::RMW_EVENT_INVALID));
    #[cfg(cerulion_has_message_lost_event)]
    assert!(!rmw_event_type_is_supported(ffi::RMW_EVENT_MESSAGE_LOST));

    let mut ev = ffi::rmw_event_t::default();
    // SAFETY: Valid event struct and publisher handle.
    let rc_pub = unsafe {
        rmw_publisher_event_init(&mut ev, pub_h, ffi::RMW_EVENT_OFFERED_QOS_INCOMPATIBLE)
    };
    assert_eq!(rc_pub, RMW_RET_UNSUPPORTED);
    #[cfg(feature = "test-seams")]
    {
        let err = ffi::last_rcl_error_text().expect("error string must be set");
        assert!(
            err.contains("RMW_EVENT_OFFERED_QOS_INCOMPATIBLE"),
            "unexpected error: {err}"
        );
    }

    #[cfg(cerulion_has_message_lost_event)]
    {
        // SAFETY: Valid event struct and subscription handle.
        let rc_sub =
            unsafe { rmw_subscription_event_init(&mut ev, sub_h, ffi::RMW_EVENT_MESSAGE_LOST) };
        assert_eq!(rc_sub, RMW_RET_UNSUPPORTED);
        #[cfg(feature = "test-seams")]
        {
            let err = ffi::last_rcl_error_text().expect("error string must be set");
            assert!(
                err.contains("RMW_EVENT_MESSAGE_LOST"),
                "unexpected error: {err}"
            );
        }
    }

    // SAFETY: Destroying owned publisher and subscription.
    unsafe {
        assert_eq!(rmw_destroy_subscription(sess.node, sub_h), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(sess.node, pub_h), RMW_RET_OK);
    }
}

#[cfg(cerulion_has_matched_events)]
#[test]
#[serial]
fn matched_events_wake_wait_set_for_late_joiner_clean_departure_and_rejoin() {
    let mut sess = RmwSession::new("matched_inproc_test");
    let topic = unique_topic("matched_inproc");
    let ts = point_ts("MatchedInprocPoint");

    let pub_h = sess.create_pub(&topic, ts);
    let mut pub_ev = ffi::rmw_event_t::default();
    // SAFETY: Valid event struct and publisher handle.
    unsafe {
        assert_eq!(
            rmw_publisher_event_init(&mut pub_ev, pub_h, ffi::RMW_EVENT_PUBLICATION_MATCHED),
            RMW_RET_OK
        );
    }

    // Late joiner: subscription created after publisher + event init.
    let sub1 = sess.create_sub(&topic, ts);
    let mut sub_ev = ffi::rmw_event_t::default();
    // SAFETY: Valid event struct and subscription handle.
    unsafe {
        assert_eq!(
            rmw_subscription_event_init(&mut sub_ev, sub1, ffi::RMW_EVENT_SUBSCRIPTION_MATCHED),
            RMW_RET_OK
        );
    }

    let st1 = wait_for_matched_event(&mut sess.ctx, &mut pub_ev, Duration::from_secs(2))
        .expect("publisher matched event on late join");
    assert_eq!(st1.total_count, 1);
    assert_eq!(st1.total_count_change, 1);
    assert_eq!(st1.current_count, 1);
    assert_eq!(st1.current_count_change, 1);

    let sst1 = wait_for_matched_event(&mut sess.ctx, &mut sub_ev, Duration::from_secs(2))
        .expect("subscription matched event on existing publisher");
    assert_eq!(sst1.total_count, 1);
    assert_eq!(sst1.total_count_change, 1);
    assert_eq!(sst1.current_count, 1);
    assert_eq!(sst1.current_count_change, 1);

    // Clean departure of sub1.
    // SAFETY: Destroying owned event and subscription.
    unsafe {
        assert_eq!(rmw_event_fini(&mut sub_ev), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(sess.node, sub1), RMW_RET_OK);
    }

    let st2 = wait_for_matched_event(&mut sess.ctx, &mut pub_ev, Duration::from_secs(2))
        .expect("publisher unmatched event on clean departure");
    assert_eq!(st2.total_count, 1);
    assert_eq!(st2.total_count_change, 0);
    assert_eq!(st2.current_count, 0);
    assert_eq!(st2.current_count_change, -1);

    // Second late joiner.
    let sub2 = sess.create_sub(&topic, ts);
    let st3 = wait_for_matched_event(&mut sess.ctx, &mut pub_ev, Duration::from_secs(2))
        .expect("publisher matched event on second joiner");
    assert_eq!(st3.total_count, 2);
    assert_eq!(st3.total_count_change, 1);
    assert_eq!(st3.current_count, 1);
    assert_eq!(st3.current_count_change, 1);

    // SAFETY: Cleaning up owned entities.
    unsafe {
        assert_eq!(rmw_event_fini(&mut pub_ev), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(sess.node, sub2), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(sess.node, pub_h), RMW_RET_OK);
    }
}

#[cfg(all(cerulion_has_matched_events, cerulion_has_event_callback))]
#[test]
#[serial]
fn event_and_entity_callbacks_fire_for_events_executor_contract() {
    use std::sync::atomic::AtomicUsize;

    static EVENT_CB_COUNT: AtomicUsize = AtomicUsize::new(0);
    static SUB_CB_COUNT: AtomicUsize = AtomicUsize::new(0);

    unsafe extern "C" fn on_event(_user_data: *const c_void, count: usize) {
        EVENT_CB_COUNT.fetch_add(count, Ordering::SeqCst);
    }
    unsafe extern "C" fn on_msg(_user_data: *const c_void, count: usize) {
        SUB_CB_COUNT.fetch_add(count, Ordering::SeqCst);
    }

    EVENT_CB_COUNT.store(0, Ordering::SeqCst);
    SUB_CB_COUNT.store(0, Ordering::SeqCst);

    let sess = RmwSession::new("events_cb_test");
    let topic = unique_topic("events_cb");
    let ts = point_ts("EventsCbPoint");

    let pub_h = sess.create_pub(&topic, ts);
    let mut pub_ev = ffi::rmw_event_t::default();
    // SAFETY: Valid handles for event init and callback registration.
    unsafe {
        assert_eq!(
            rmw_publisher_event_init(&mut pub_ev, pub_h, ffi::RMW_EVENT_PUBLICATION_MATCHED),
            RMW_RET_OK
        );
        assert_eq!(
            rmw_event_set_callback(&mut pub_ev, Some(on_event), std::ptr::null()),
            RMW_RET_OK
        );
    }

    let sub_h = sess.create_sub(&topic, ts);
    // SAFETY: Valid subscription handle for on-new-message callback registration.
    unsafe {
        assert_eq!(
            rmw_subscription_set_on_new_message_callback(sub_h, Some(on_msg), std::ptr::null()),
            RMW_RET_OK
        );
    }

    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline && EVENT_CB_COUNT.load(Ordering::SeqCst) == 0 {
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(
        EVENT_CB_COUNT.load(Ordering::SeqCst) >= 1,
        "rmw_event_set_callback did not fire on subscriber join"
    );

    let msg = CPoint {
        x: 1.0,
        y: 2.0,
        z: 3.0,
    };
    // SAFETY: Valid publisher and CPoint message matching `point_ts`.
    unsafe {
        assert_eq!(
            rmw_publish(
                pub_h,
                &msg as *const CPoint as *const c_void,
                std::ptr::null_mut()
            ),
            RMW_RET_OK
        );
    }

    let deadline = Instant::now() + Duration::from_secs(2);
    while Instant::now() < deadline && SUB_CB_COUNT.load(Ordering::SeqCst) == 0 {
        std::thread::sleep(Duration::from_millis(10));
    }
    assert!(
        SUB_CB_COUNT.load(Ordering::SeqCst) >= 1,
        "rmw_subscription_set_on_new_message_callback did not fire on publish"
    );

    // SAFETY: Clear callbacks and destroy owned handles.
    unsafe {
        assert_eq!(
            rmw_subscription_set_on_new_message_callback(sub_h, None, std::ptr::null()),
            RMW_RET_OK
        );
        assert_eq!(
            rmw_event_set_callback(&mut pub_ev, None, std::ptr::null()),
            RMW_RET_OK
        );
        assert_eq!(rmw_event_fini(&mut pub_ev), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(sess.node, sub_h), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(sess.node, pub_h), RMW_RET_OK);
    }
}

#[cfg(cerulion_has_matched_events)]
#[test]
#[ignore]
fn xproc_matched_child_helper() {
    let role = std::env::var("CERULION_MATCHED_CHILD_ROLE").expect("role env");
    let topic = std::env::var("CERULION_MATCHED_CHILD_TOPIC").expect("topic env");
    let hold_ms: i64 = std::env::var("CERULION_MATCHED_CHILD_HOLD_MS")
        .expect("hold env")
        .parse()
        .expect("hold parse");

    let sess = RmwSession::new("xproc_matched_child");
    let ts = point_ts("MatchedXprocPoint");
    match role.as_str() {
        "sub" => {
            let sub_h = sess.create_sub(&topic, ts);
            if hold_ms < 0 {
                loop {
                    std::thread::sleep(Duration::from_millis(50));
                }
            } else {
                std::thread::sleep(Duration::from_millis(hold_ms as u64));
            }
            // SAFETY: Destroying owned subscription.
            unsafe {
                let _ = rmw_destroy_subscription(sess.node, sub_h);
            }
        }
        "pub" => {
            let pub_h = sess.create_pub(&topic, ts);
            if hold_ms < 0 {
                loop {
                    std::thread::sleep(Duration::from_millis(50));
                }
            } else {
                std::thread::sleep(Duration::from_millis(hold_ms as u64));
            }
            // SAFETY: Destroying owned publisher.
            unsafe {
                let _ = rmw_destroy_publisher(sess.node, pub_h);
            }
        }
        other => panic!("unexpected role: {other}"),
    }
}

#[cfg(cerulion_has_matched_events)]
fn spawn_child(role: &str, topic: &str, hold_ms: i64) -> std::process::Child {
    let exe = std::env::current_exe().expect("current_exe");
    std::process::Command::new(exe)
        .arg("--exact")
        .arg("xproc_matched_child_helper")
        .arg("--ignored")
        .env("CERULION_MATCHED_CHILD_ROLE", role)
        .env("CERULION_MATCHED_CHILD_TOPIC", topic)
        .env("CERULION_MATCHED_CHILD_HOLD_MS", hold_ms.to_string())
        .spawn()
        .expect("spawn child helper")
}

#[cfg(cerulion_has_matched_events)]
#[test]
#[serial]
fn cross_process_matched_events_handle_late_joiner_clean_departure_and_sigkill() {
    let mut sess = RmwSession::new("matched_xproc_parent");
    let pub_topic = unique_topic("matched_xproc_pub");
    let sub_topic = unique_topic("matched_xproc_sub");
    let ts = point_ts("MatchedXprocPoint");

    let pub_h = sess.create_pub(&pub_topic, ts);
    let mut pub_ev = ffi::rmw_event_t::default();
    // SAFETY: Valid publisher event init.
    unsafe {
        assert_eq!(
            rmw_publisher_event_init(&mut pub_ev, pub_h, ffi::RMW_EVENT_PUBLICATION_MATCHED),
            RMW_RET_OK
        );
    }

    // 1. Cross-process late-joining subscriber -> clean departure.
    let mut child1 = spawn_child("sub", &pub_topic, 350);
    let st1 = wait_for_matched_event(&mut sess.ctx, &mut pub_ev, Duration::from_secs(3))
        .expect("pub matched on cross-process sub join");
    assert_eq!(st1.total_count, 1);
    assert_eq!(st1.total_count_change, 1);
    assert_eq!(st1.current_count, 1);
    assert_eq!(st1.current_count_change, 1);

    let _ = child1.wait();
    let st2 = wait_for_matched_event(&mut sess.ctx, &mut pub_ev, Duration::from_secs(3))
        .expect("pub unmatched on cross-process clean exit");
    assert_eq!(st2.total_count, 1);
    assert_eq!(st2.total_count_change, 0);
    assert_eq!(st2.current_count, 0);
    assert_eq!(st2.current_count_change, -1);

    // 2. Cross-process late-joining subscriber -> SIGKILL.
    let mut child2 = spawn_child("sub", &pub_topic, -1);
    let st3 = wait_for_matched_event(&mut sess.ctx, &mut pub_ev, Duration::from_secs(3))
        .expect("pub matched on second cross-process sub join");
    assert_eq!(st3.total_count, 2);
    assert_eq!(st3.total_count_change, 1);
    assert_eq!(st3.current_count, 1);
    assert_eq!(st3.current_count_change, 1);

    child2.kill().expect("SIGKILL child2");
    let _ = child2.wait();
    let st4 = wait_for_matched_event(&mut sess.ctx, &mut pub_ev, Duration::from_secs(4))
        .expect("pub unmatched after SIGKILL dead-node sweep");
    assert_eq!(st4.total_count, 2);
    assert_eq!(st4.total_count_change, 0);
    assert_eq!(st4.current_count, 0);
    assert_eq!(st4.current_count_change, -1);

    // 3. Cross-process late-joining publisher -> SIGKILL (subscription matched).
    let sub_h = sess.create_sub(&sub_topic, ts);
    let mut sub_ev = ffi::rmw_event_t::default();
    // SAFETY: Valid subscription event init.
    unsafe {
        assert_eq!(
            rmw_subscription_event_init(&mut sub_ev, sub_h, ffi::RMW_EVENT_SUBSCRIPTION_MATCHED),
            RMW_RET_OK
        );
    }

    let mut child3 = spawn_child("pub", &sub_topic, -1);
    let sst1 = wait_for_matched_event(&mut sess.ctx, &mut sub_ev, Duration::from_secs(3))
        .expect("sub matched on cross-process pub join");
    assert_eq!(sst1.total_count, 1);
    assert_eq!(sst1.total_count_change, 1);
    assert_eq!(sst1.current_count, 1);
    assert_eq!(sst1.current_count_change, 1);

    child3.kill().expect("SIGKILL child3");
    let _ = child3.wait();
    let sst2 = wait_for_matched_event(&mut sess.ctx, &mut sub_ev, Duration::from_secs(4))
        .expect("sub unmatched after SIGKILL dead-node sweep");
    assert_eq!(sst2.total_count, 1);
    assert_eq!(sst2.total_count_change, 0);
    assert_eq!(sst2.current_count, 0);
    assert_eq!(sst2.current_count_change, -1);

    // SAFETY: Cleaning up owned entities.
    unsafe {
        assert_eq!(rmw_event_fini(&mut sub_ev), RMW_RET_OK);
        assert_eq!(rmw_event_fini(&mut pub_ev), RMW_RET_OK);
        assert_eq!(rmw_destroy_subscription(sess.node, sub_h), RMW_RET_OK);
        assert_eq!(rmw_destroy_publisher(sess.node, pub_h), RMW_RET_OK);
    }
}
