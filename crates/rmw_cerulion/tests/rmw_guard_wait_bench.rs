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
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    // SAFETY: ts is a valid, writable timespec.
    let rc = unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut ts) };
    assert_eq!(rc, 0);
    ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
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
