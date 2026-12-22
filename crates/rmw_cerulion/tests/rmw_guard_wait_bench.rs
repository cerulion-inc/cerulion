//! Before/after measurement of `rmw_wait` on guard conditions.
//!
//! Uses only the public rmw C API, so the same file builds and runs on
//! main and on the one-wake-channel branch. Prints median and p99 for
//! 1 guard and 50 guards:
//! (a) a wait that returns at once because a guard is already set,
//! (b) trigger-to-wake latency when the wait is blocked,
//! (c) idle CPU of the waiting thread over waits that time out.
//!
//! Run: cargo test -p rmw_cerulion --test rmw_guard_wait_bench -- --ignored --nocapture --test-threads=1

use std::ffi::c_void;
use std::time::{Duration, Instant};

use rmw_cerulion::ffi::{self, RMW_RET_OK};
use rmw_cerulion::*;

const SAMPLES: usize = 2000;
const IDLE: Duration = Duration::from_secs(3);

fn pct(sorted: &[u64], p: f64) -> u64 {
    if sorted.is_empty() {
        return 0;
    }
    let i = ((sorted.len() as f64 - 1.0) * p).round() as usize;
    sorted[i]
}

fn thread_cpu_ns() -> u64 {
    // /proc/thread-self/schedstat: "<cpu ns> <runqueue wait ns> <slices>".
    let s = std::fs::read_to_string("/proc/thread-self/schedstat").expect("schedstat");
    s.split_whitespace().next().unwrap().parse().unwrap()
}

struct Fixture {
    context: *mut ffi::rmw_context_t,
    node: *mut ffi::rmw_node_t,
    ws: *mut ffi::rmw_wait_set_t,
    guards: Vec<*mut ffi::rmw_guard_condition_t>,
    _options: Box<ffi::rmw_init_options_t>,
}

impl Fixture {
    fn new(n: usize) -> Self {
        unsafe {
            let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
            let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
            assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
            let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
            assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
            let name = std::ffi::CString::new("guard_wait_bench").unwrap();
            let ns = std::ffi::CString::new("/").unwrap();
            let node = rmw_create_node(context, name.as_ptr(), ns.as_ptr());
            assert!(!node.is_null());
            let ws = rmw_create_wait_set(context, 64);
            assert!(!ws.is_null());
            let guards = (0..n)
                .map(|_| rmw_create_guard_condition(context))
                .collect();
            Self {
                context,
                node,
                ws,
                guards,
                _options: options,
            }
        }
    }

    /// One `rmw_wait` on all guards. Returns (ret, ready flags).
    fn wait(&self, timeout: ffi::rmw_time_t) -> (ffi::rmw_ret_t, Vec<bool>) {
        unsafe {
            let mut ptrs: Vec<*mut c_void> = self.guards.iter().map(|g| (**g).data).collect();
            let mut arr = ffi::rmw_guard_conditions_t {
                guard_condition_count: ptrs.len(),
                guard_conditions: ptrs.as_mut_ptr(),
            };
            let ret = rmw_wait(
                std::ptr::null_mut(),
                &mut arr,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                self.ws,
                &timeout,
            );
            (ret, ptrs.iter().map(|p| !p.is_null()).collect())
        }
    }

    fn trigger(&self, i: usize) {
        unsafe {
            assert_eq!(rmw_trigger_guard_condition(self.guards[i]), RMW_RET_OK);
        }
    }
}

impl Drop for Fixture {
    fn drop(&mut self) {
        unsafe {
            let _ = rmw_destroy_wait_set(self.ws);
            for g in &self.guards {
                let _ = rmw_destroy_guard_condition(*g);
            }
            let _ = rmw_destroy_node(self.node);
            let _ = rmw_shutdown(self.context);
        }
    }
}

fn report(case: &str, n: usize, mut v: Vec<u64>, unit: &str) {
    v.sort_unstable();
    println!(
        "BENCH case={case} guards={n} samples={} median={} p99={} min={} max={} unit={unit}",
        v.len(),
        pct(&v, 0.5),
        pct(&v, 0.99),
        v.first().copied().unwrap_or(0),
        v.last().copied().unwrap_or(0),
    );
}

#[test]
#[ignore = "measurement, run explicitly with --ignored --nocapture"]
fn guard_wait_bench() {
    let inf = ffi::rmw_time_t { sec: 10, nsec: 0 };
    for n in [1usize, 50] {
        let f = Fixture::new(n);
        let last = n - 1;

        // (a) guard already set: the wait returns at once.
        let mut a = Vec::with_capacity(SAMPLES);
        for _ in 0..SAMPLES {
            f.trigger(last);
            let t0 = Instant::now();
            let (ret, ready) = f.wait(inf);
            a.push(t0.elapsed().as_nanos() as u64);
            assert_eq!(ret, RMW_RET_OK);
            assert!(ready[last]);
        }
        report("a_ready_at_entry", n, a, "ns");

        // (b) blocked wait: trigger from another thread 20 ms in.
        let mut b = Vec::with_capacity(SAMPLES / 4);
        for _ in 0..SAMPLES / 4 {
            let g = f.guards[last] as usize;
            let h = std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(20));
                let t = Instant::now();
                unsafe {
                    assert_eq!(
                        rmw_trigger_guard_condition(g as *mut ffi::rmw_guard_condition_t),
                        RMW_RET_OK
                    );
                }
                t
            });
            let (ret, ready) = f.wait(inf);
            let t1 = Instant::now();
            let t0 = h.join().unwrap();
            assert_eq!(ret, RMW_RET_OK);
            assert!(ready[last]);
            b.push(t1.saturating_duration_since(t0).as_nanos() as u64);
        }
        report("b_trigger_to_wake", n, b, "ns");

        // (c) idle: waits that time out, thread CPU over wall time.
        let short = ffi::rmw_time_t {
            sec: 0,
            nsec: 100_000_000,
        };
        let cpu0 = thread_cpu_ns();
        let wall0 = Instant::now();
        let mut calls = 0u64;
        while wall0.elapsed() < IDLE {
            let (ret, _) = f.wait(short);
            assert_eq!(ret, ffi::RMW_RET_TIMEOUT);
            calls += 1;
        }
        let cpu = thread_cpu_ns() - cpu0;
        let wall = wall0.elapsed().as_nanos() as u64;
        println!(
            "BENCH case=c_idle guards={n} calls={calls} wall_ms={} thread_cpu_ms={} cpu_pct={:.2}",
            wall / 1_000_000,
            cpu / 1_000_000,
            100.0 * cpu as f64 / wall as f64
        );
    }
}

// (d) about 50 subscriptions and 10 guards, woken by one message.

fn cstr(s: &str) -> *const std::os::raw::c_char {
    std::ffi::CString::new(s).expect("cstr").into_raw()
}

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct CPoint {
    x: f64,
    y: f64,
    z: f64,
}

fn point_ts() -> *const ffi::rosidl_message_type_support_t {
    let member = |name: &str, offset: u32| ffi::rosidl_typesupport_introspection_c__MessageMember {
        name_: cstr(name),
        type_id_: 2,
        offset_: offset,
        ..Default::default()
    };
    let members = vec![member("x", 0), member("y", 8), member("z", 16)];
    let members = Box::leak(members.into_boxed_slice());
    let mm = Box::leak(Box::new(
        ffi::rosidl_typesupport_introspection_c__MessageMembers {
            message_namespace_: cstr("guard_wait_bench__msg"),
            message_name_: cstr("BenchPoint"),
            member_count_: members.len() as u32,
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

#[test]
#[ignore = "measurement, run explicitly with --ignored --nocapture"]
fn subs_and_guards_bench() {
    const SUBS: usize = 50;
    const GUARDS: usize = 10;
    let inf = ffi::rmw_time_t { sec: 10, nsec: 0 };
    unsafe {
        let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
        let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
        assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
        let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
        assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
        let name = std::ffi::CString::new("subs_guards_bench").unwrap();
        let ns = std::ffi::CString::new("/").unwrap();
        let node = rmw_create_node(context, name.as_ptr(), ns.as_ptr());
        assert!(!node.is_null());
        let ws = rmw_create_wait_set(context, 128);
        let ts = point_ts();
        let qos = ffi::rmw_qos_profile_t {
            history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
            depth: 8,
            reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
            durability: ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE,
            deadline: ffi::rmw_time_t { sec: 0, nsec: 0 },
            lifespan: ffi::rmw_time_t { sec: 0, nsec: 0 },
            liveliness: ffi::RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
            liveliness_lease_duration: ffi::rmw_time_t { sec: 0, nsec: 0 },
            avoid_ros_namespace_conventions: false,
        };
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let mut subs = Vec::new();
        let mut pubs = Vec::new();
        for i in 0..SUBS {
            let topic = std::ffi::CString::new(format!("/guard_wait_bench/s{i}")).unwrap();
            let s = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
            let p = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
            assert!(!s.is_null() && !p.is_null());
            subs.push(s);
            pubs.push(p);
        }
        let guards: Vec<_> = (0..GUARDS)
            .map(|_| rmw_create_guard_condition(context))
            .collect();

        let wait = || {
            let mut sp: Vec<*mut c_void> = subs.iter().map(|s| (**s).data).collect();
            let mut sa = ffi::rmw_subscriptions_t {
                subscriber_count: sp.len(),
                subscribers: sp.as_mut_ptr(),
            };
            let mut gp: Vec<*mut c_void> = guards.iter().map(|g| (**g).data).collect();
            let mut ga = ffi::rmw_guard_conditions_t {
                guard_condition_count: gp.len(),
                guard_conditions: gp.as_mut_ptr(),
            };
            let ret = rmw_wait(
                &mut sa,
                &mut ga,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws,
                &inf,
            );
            (ret, sp.iter().filter(|p| !p.is_null()).count())
        };
        let take_all = |s: *mut ffi::rmw_subscription_t| {
            let mut out = CPoint::default();
            let mut taken = false;
            loop {
                assert_eq!(
                    rmw_take(
                        s,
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

        let mut d = Vec::with_capacity(SAMPLES / 4);
        for k in 0..SAMPLES / 4 {
            let idx = k % SUBS;
            let p = pubs[idx] as usize;
            let h = std::thread::spawn(move || {
                std::thread::sleep(Duration::from_millis(20));
                let msg = CPoint {
                    x: 1.0,
                    y: 2.0,
                    z: 3.0,
                };
                let t = Instant::now();
                assert_eq!(
                    rmw_publish(
                        p as *mut ffi::rmw_publisher_t,
                        &msg as *const _ as *const c_void,
                        std::ptr::null_mut()
                    ),
                    RMW_RET_OK
                );
                t
            });
            let (ret, ready_subs) = wait();
            let t1 = Instant::now();
            let t0 = h.join().unwrap();
            assert_eq!(ret, RMW_RET_OK);
            assert!(ready_subs >= 1, "no subscription ready");
            take_all(subs[idx]);
            d.push(t1.saturating_duration_since(t0).as_nanos() as u64);
        }
        d.sort_unstable();
        println!(
            "BENCH case=d_one_message subs={SUBS} guards={GUARDS} samples={} median={} p99={} min={} max={} unit=ns",
            d.len(),
            pct(&d, 0.5),
            pct(&d, 0.99),
            d.first().copied().unwrap_or(0),
            d.last().copied().unwrap_or(0),
        );

        // Idle CPU with the same wait set.
        let short = ffi::rmw_time_t {
            sec: 0,
            nsec: 100_000_000,
        };
        let wait_short = || {
            let mut sp: Vec<*mut c_void> = subs.iter().map(|s| (**s).data).collect();
            let mut sa = ffi::rmw_subscriptions_t {
                subscriber_count: sp.len(),
                subscribers: sp.as_mut_ptr(),
            };
            let mut gp: Vec<*mut c_void> = guards.iter().map(|g| (**g).data).collect();
            let mut ga = ffi::rmw_guard_conditions_t {
                guard_condition_count: gp.len(),
                guard_conditions: gp.as_mut_ptr(),
            };
            rmw_wait(
                &mut sa,
                &mut ga,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws,
                &short,
            )
        };
        let cpu0 = thread_cpu_ns();
        let wall0 = Instant::now();
        let mut calls = 0u64;
        while wall0.elapsed() < IDLE {
            assert_eq!(wait_short(), ffi::RMW_RET_TIMEOUT);
            calls += 1;
        }
        let cpu = thread_cpu_ns() - cpu0;
        let wall = wall0.elapsed().as_nanos() as u64;
        println!(
            "BENCH case=d_idle subs={SUBS} guards={GUARDS} calls={calls} wall_ms={} thread_cpu_ms={} cpu_pct={:.2}",
            wall / 1_000_000,
            cpu / 1_000_000,
            100.0 * cpu as f64 / wall as f64
        );

        let _ = rmw_destroy_wait_set(ws);
        for (s, p) in subs.iter().zip(&pubs) {
            let _ = rmw_destroy_subscription(node, *s);
            let _ = rmw_destroy_publisher(node, *p);
        }
        for g in &guards {
            let _ = rmw_destroy_guard_condition(*g);
        }
        let _ = rmw_destroy_node(node);
        let _ = rmw_shutdown(context);
    }
}

#[test]
#[ignore = "measurement, run explicitly with --ignored --nocapture"]
fn subs_and_guards_idle_only_bench() {
    const SUBS: usize = 50;
    const GUARDS: usize = 10;
    let idle_secs: u64 = std::env::var("CERULION_IDLE_SECS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(60);
    let idle_dur = Duration::from_secs(idle_secs);
    unsafe {
        let mut options: Box<ffi::rmw_init_options_t> = Box::new(std::mem::zeroed());
        let allocator: ffi::rcutils_allocator_t = std::mem::zeroed();
        assert_eq!(rmw_init_options_init(&mut *options, allocator), RMW_RET_OK);
        let context: *mut ffi::rmw_context_t = Box::leak(Box::new(std::mem::zeroed()));
        assert_eq!(rmw_init(&*options, context), RMW_RET_OK);
        let name = std::ffi::CString::new("subs_guards_idle_bench").unwrap();
        let ns = std::ffi::CString::new("/").unwrap();
        let node = rmw_create_node(context, name.as_ptr(), ns.as_ptr());
        assert!(!node.is_null());
        let ws = rmw_create_wait_set(context, 128);
        let ts = point_ts();
        let qos = ffi::rmw_qos_profile_t {
            history: ffi::RMW_QOS_POLICY_HISTORY_KEEP_LAST,
            depth: 8,
            reliability: ffi::RMW_QOS_POLICY_RELIABILITY_RELIABLE,
            durability: ffi::RMW_QOS_POLICY_DURABILITY_VOLATILE,
            deadline: ffi::rmw_time_t { sec: 0, nsec: 0 },
            lifespan: ffi::rmw_time_t { sec: 0, nsec: 0 },
            liveliness: ffi::RMW_QOS_POLICY_LIVELINESS_AUTOMATIC,
            liveliness_lease_duration: ffi::rmw_time_t { sec: 0, nsec: 0 },
            avoid_ros_namespace_conventions: false,
        };
        let pub_opts: ffi::rmw_publisher_options_t = std::mem::zeroed();
        let sub_opts: ffi::rmw_subscription_options_t = std::mem::zeroed();
        let mut subs = Vec::new();
        let mut pubs = Vec::new();
        for i in 0..SUBS {
            let topic = std::ffi::CString::new(format!("/guard_wait_idle_bench/s{i}")).unwrap();
            let s = rmw_create_subscription(node, ts, topic.as_ptr(), &qos, &sub_opts);
            let p = rmw_create_publisher(node, ts, topic.as_ptr(), &qos, &pub_opts);
            assert!(!s.is_null() && !p.is_null());
            subs.push(s);
            pubs.push(p);
        }
        let guards: Vec<_> = (0..GUARDS)
            .map(|_| rmw_create_guard_condition(context))
            .collect();

        let short = ffi::rmw_time_t {
            sec: 0,
            nsec: 100_000_000,
        };
        let wait_short = || {
            let mut sp: Vec<*mut c_void> = subs.iter().map(|s| (**s).data).collect();
            let mut sa = ffi::rmw_subscriptions_t {
                subscriber_count: sp.len(),
                subscribers: sp.as_mut_ptr(),
            };
            let mut gp: Vec<*mut c_void> = guards.iter().map(|g| (**g).data).collect();
            let mut ga = ffi::rmw_guard_conditions_t {
                guard_condition_count: gp.len(),
                guard_conditions: gp.as_mut_ptr(),
            };
            rmw_wait(
                &mut sa,
                &mut ga,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                ws,
                &short,
            )
        };
        let cpu0 = thread_cpu_ns();
        let wall0 = Instant::now();
        let mut calls = 0u64;
        while wall0.elapsed() < idle_dur {
            assert_eq!(wait_short(), ffi::RMW_RET_TIMEOUT);
            calls += 1;
        }
        let cpu = thread_cpu_ns() - cpu0;
        let wall = wall0.elapsed().as_nanos() as u64;
        println!(
            "BENCH case=d_idle_long subs={SUBS} guards={GUARDS} calls={calls} wall_us={} thread_cpu_us={} cpu_pct={:.4}",
            wall / 1_000,
            cpu / 1_000,
            100.0 * cpu as f64 / wall as f64
        );

        let _ = rmw_destroy_wait_set(ws);
        for (s, p) in subs.iter().zip(&pubs) {
            let _ = rmw_destroy_subscription(node, *s);
            let _ = rmw_destroy_publisher(node, *p);
        }
        for g in &guards {
            let _ = rmw_destroy_guard_condition(*g);
        }
        let _ = rmw_destroy_node(node);
        let _ = rmw_shutdown(context);
    }
}
