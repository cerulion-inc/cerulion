// SPDX-License-Identifier: AGPL-3.0-only
//! Throwaway in-memory trace ring for diagnosing Nav2 goal ack timeouts.
//! Never prints on the hot path; dumps once at shutdown when
//! CERULION_ACK_TRACE_DIR is set.

use std::cell::UnsafeCell;
use std::io::Write;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock};

pub const TRACE_CAP: usize = 262_144;
pub const MAX_SERVICES: usize = 256;

// Event kinds
pub const EV_CLI_SEND_START: u16 = 1;
pub const EV_CLI_SEND_END: u16 = 2;
pub const EV_SRV_TAKE_START: u16 = 3;
pub const EV_SRV_TAKE_END: u16 = 4;
pub const EV_SRV_FORGET_START: u16 = 5;
pub const EV_SRV_FORGET_END: u16 = 6;
pub const EV_SRV_SEND_START: u16 = 7;
pub const EV_SRV_SEND_END: u16 = 8;
pub const EV_SRV_PUB_CREATE_START: u16 = 9;
pub const EV_SRV_PUB_CREATE_END: u16 = 10;
pub const EV_SRV_PUBLISH_START: u16 = 11;
pub const EV_SRV_PUBLISH_END: u16 = 12;
pub const EV_SRV_NOTIFY_START: u16 = 13;
pub const EV_SRV_NOTIFY_END: u16 = 14;
pub const EV_CLI_TAKE_START: u16 = 15;
pub const EV_CLI_TAKE_END: u16 = 16;
pub const EV_WAIT_ENTER: u16 = 17;
pub const EV_WAIT_BLOCK_START: u16 = 18;
pub const EV_WAIT_BLOCK_END: u16 = 19;
pub const EV_WAIT_EXIT: u16 = 20;
pub const EV_IO_FSYNC: u16 = 21;
pub const EV_IO_FDATASYNC: u16 = 22;
pub const EV_IO_FCHMOD: u16 = 23;
pub const EV_IO_CLOSE: u16 = 24;
pub const EV_IO_UNLINK: u16 = 25;

pub fn kind_name(kind: u16) -> &'static str {
    match kind {
        EV_CLI_SEND_START => "CLI_SEND_START",
        EV_CLI_SEND_END => "CLI_SEND_END",
        EV_SRV_TAKE_START => "SRV_TAKE_START",
        EV_SRV_TAKE_END => "SRV_TAKE_END",
        EV_SRV_FORGET_START => "SRV_FORGET_START",
        EV_SRV_FORGET_END => "SRV_FORGET_END",
        EV_SRV_SEND_START => "SRV_SEND_START",
        EV_SRV_SEND_END => "SRV_SEND_END",
        EV_SRV_PUB_CREATE_START => "SRV_PUB_CREATE_START",
        EV_SRV_PUB_CREATE_END => "SRV_PUB_CREATE_END",
        EV_SRV_PUBLISH_START => "SRV_PUBLISH_START",
        EV_SRV_PUBLISH_END => "SRV_PUBLISH_END",
        EV_SRV_NOTIFY_START => "SRV_NOTIFY_START",
        EV_SRV_NOTIFY_END => "SRV_NOTIFY_END",
        EV_CLI_TAKE_START => "CLI_TAKE_START",
        EV_CLI_TAKE_END => "CLI_TAKE_END",
        EV_WAIT_ENTER => "WAIT_ENTER",
        EV_WAIT_BLOCK_START => "WAIT_BLOCK_START",
        EV_WAIT_BLOCK_END => "WAIT_BLOCK_END",
        EV_WAIT_EXIT => "WAIT_EXIT",
        EV_IO_FSYNC => "IO_FSYNC",
        EV_IO_FDATASYNC => "IO_FDATASYNC",
        EV_IO_FCHMOD => "IO_FCHMOD",
        EV_IO_CLOSE => "IO_CLOSE",
        EV_IO_UNLINK => "IO_UNLINK",
        _ => "UNKNOWN",
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TraceEvent {
    pub ts_ns: i64,
    pub tid: u32,
    pub kind: u16,
    pub svc_id: u16,
    pub flags: u32,
    pub seq: i64,
    pub arg0: u64,
    pub arg1: u64,
}

impl TraceEvent {
    const ZERO: Self = Self {
        ts_ns: 0,
        tid: 0,
        kind: 0,
        svc_id: 0,
        flags: 0,
        seq: 0,
        arg0: 0,
        arg1: 0,
    };
}

struct RingStorage(UnsafeCell<[TraceEvent; TRACE_CAP]>);
unsafe impl Sync for RingStorage {}

static RING: RingStorage = RingStorage(UnsafeCell::new([TraceEvent::ZERO; TRACE_CAP]));
static WRITE_IDX: AtomicUsize = AtomicUsize::new(0);
static OVERFLOW: AtomicU64 = AtomicU64::new(0);
static ARMED: AtomicBool = AtomicBool::new(false);
static DUMPED: AtomicBool = AtomicBool::new(false);
static TRACE_DIR: OnceLock<Option<String>> = OnceLock::new();
static OVERHEAD_NS: AtomicU64 = AtomicU64::new(0);
static SCHEDSTAT_CALLS: AtomicU64 = AtomicU64::new(0);
static SVC_NAMES: Mutex<Vec<String>> = Mutex::new(Vec::new());

type IoEnterFn = unsafe extern "C" fn(u16, i64);
type IoExitFn = unsafe extern "C" fn();
type IoSetCbFn = unsafe extern "C" fn(usize);

static IO_ENTER_PTR: AtomicUsize = AtomicUsize::new(0);
static IO_EXIT_PTR: AtomicUsize = AtomicUsize::new(0);
static IO_BOUND: AtomicU32 = AtomicU32::new(0);

#[inline]
pub fn now_ns() -> i64 {
    #[cfg(unix)]
    {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        unsafe {
            libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
        }
        (ts.tv_sec as i64) * 1_000_000_000 + (ts.tv_nsec as i64)
    }
    #[cfg(not(unix))]
    {
        0
    }
}

#[inline]
pub fn realtime_ns() -> i64 {
    #[cfg(unix)]
    {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        unsafe {
            libc::clock_gettime(libc::CLOCK_REALTIME, &mut ts);
        }
        (ts.tv_sec as i64) * 1_000_000_000 + (ts.tv_nsec as i64)
    }
    #[cfg(not(unix))]
    {
        0
    }
}

#[inline]
pub fn current_tid() -> u32 {
    #[cfg(target_os = "linux")]
    unsafe {
        libc::syscall(libc::SYS_gettid) as u32
    }
    #[cfg(not(target_os = "linux"))]
    {
        0
    }
}

#[inline]
pub fn is_armed() -> bool {
    ARMED.load(Ordering::Relaxed)
}

/// Read /proc/thread-self/schedstat -> (run_ns, wait_ns) using raw syscalls
/// with zero heap allocation. Returns (0, 0) if unavailable or unarmed.
#[inline]
pub fn read_schedstat() -> (u64, u64) {
    if !is_armed() {
        return (0, 0);
    }
    #[cfg(target_os = "linux")]
    {
        let t0 = now_ns();
        let path = b"/proc/thread-self/schedstat\0";
        let fd = unsafe {
            libc::open(
                path.as_ptr() as *const libc::c_char,
                libc::O_RDONLY | libc::O_CLOEXEC,
            )
        };
        if fd < 0 {
            return (0, 0);
        }
        let mut buf = [0u8; 96];
        let n = unsafe { libc::read(fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
        unsafe {
            libc::close(fd);
        }
        let res = if n > 0 {
            parse_two_u64(&buf[..n as usize])
        } else {
            (0, 0)
        };
        let dt = now_ns().saturating_sub(t0) as u64;
        OVERHEAD_NS.fetch_add(dt, Ordering::Relaxed);
        SCHEDSTAT_CALLS.fetch_add(1, Ordering::Relaxed);
        res
    }
    #[cfg(not(target_os = "linux"))]
    {
        (0, 0)
    }
}

#[cfg(target_os = "linux")]
#[inline]
fn parse_two_u64(b: &[u8]) -> (u64, u64) {
    let mut vals = [0u64; 2];
    let mut idx = 0usize;
    let mut cur = 0u64;
    let mut in_num = false;
    for &c in b {
        if c.is_ascii_digit() {
            cur = cur.wrapping_mul(10).wrapping_add((c - b'0') as u64);
            in_num = true;
        } else if in_num {
            vals[idx] = cur;
            idx += 1;
            if idx == 2 {
                break;
            }
            cur = 0;
            in_num = false;
        }
    }
    if in_num && idx < 2 {
        vals[idx] = cur;
    }
    (vals[0], vals[1])
}

pub fn intern_service(name: &str) -> u16 {
    let mut names = SVC_NAMES.lock().unwrap_or_else(|e| e.into_inner());
    for (i, existing) in names.iter().enumerate() {
        if existing == name {
            return (i + 1) as u16;
        }
    }
    if names.len() >= MAX_SERVICES - 1 {
        return 0;
    }
    names.push(name.to_owned());
    names.len() as u16
}

#[inline]
pub fn record(kind: u16, svc_id: u16, flags: u32, seq: i64, arg0: u64, arg1: u64) {
    if !ARMED.load(Ordering::Relaxed) {
        return;
    }
    let idx = WRITE_IDX.fetch_add(1, Ordering::Relaxed);
    if idx >= TRACE_CAP {
        OVERFLOW.fetch_add(1, Ordering::Relaxed);
        return;
    }
    let ev = TraceEvent {
        ts_ns: now_ns(),
        tid: current_tid(),
        kind,
        svc_id,
        flags,
        seq,
        arg0,
        arg1,
    };
    unsafe {
        (*RING.0.get())[idx] = ev;
    }
}

unsafe extern "C" fn io_trace_callback(kind: u16, svc_id: u16, seq: i64, dur_ns: u64, arg1: u64) {
    record(kind, svc_id, 0, seq, dur_ns, arg1);
}

#[cfg(all(target_os = "linux", target_env = "gnu"))]
fn bind_heaphook_io_trace() {
    if IO_BOUND.swap(1, Ordering::AcqRel) != 0 {
        return;
    }
    unsafe {
        let set_cb = libc::dlsym(
            libc::RTLD_DEFAULT,
            c"cerulion_heaphook_set_io_trace_cb".as_ptr(),
        );
        let enter = libc::dlsym(
            libc::RTLD_DEFAULT,
            c"cerulion_heaphook_io_trace_enter".as_ptr(),
        );
        let exit = libc::dlsym(
            libc::RTLD_DEFAULT,
            c"cerulion_heaphook_io_trace_exit".as_ptr(),
        );
        if !set_cb.is_null() && !enter.is_null() && !exit.is_null() {
            IO_ENTER_PTR.store(enter as usize, Ordering::Release);
            IO_EXIT_PTR.store(exit as usize, Ordering::Release);
            let f: IoSetCbFn = std::mem::transmute(set_cb);
            f(io_trace_callback as usize);
        }
    }
}

#[cfg(not(all(target_os = "linux", target_env = "gnu")))]
fn bind_heaphook_io_trace() {}

pub struct IoTraceGuard {
    active: bool,
}

impl IoTraceGuard {
    #[inline]
    pub fn enter(svc_id: u16, seq: i64) -> Self {
        if !is_armed() {
            return Self { active: false };
        }
        let p = IO_ENTER_PTR.load(Ordering::Acquire);
        if p == 0 {
            return Self { active: false };
        }
        unsafe {
            let f: IoEnterFn = std::mem::transmute(p);
            f(svc_id, seq);
        }
        Self { active: true }
    }
}

impl Drop for IoTraceGuard {
    #[inline]
    fn drop(&mut self) {
        if !self.active {
            return;
        }
        let p = IO_EXIT_PTR.load(Ordering::Acquire);
        if p != 0 {
            unsafe {
                let f: IoExitFn = std::mem::transmute(p);
                f();
            }
        }
    }
}

#[cfg(unix)]
extern "C" fn atexit_dump() {
    dump_to_env_dir("atexit");
}

pub fn init_from_env() {
    let dir = TRACE_DIR.get_or_init(|| {
        std::env::var("CERULION_ACK_TRACE_DIR")
            .ok()
            .filter(|s| !s.is_empty())
    });
    if dir.is_some() {
        bind_heaphook_io_trace();
        if !ARMED.swap(true, Ordering::AcqRel) {
            #[cfg(unix)]
            unsafe {
                libc::atexit(atexit_dump);
            }
        }
    }
}

pub fn dump_to_env_dir(tag: &str) {
    let Some(Some(dir)) = TRACE_DIR.get() else {
        return;
    };
    if DUMPED.swap(true, Ordering::AcqRel) {
        return;
    }
    ARMED.store(false, Ordering::Release);
    let _ = std::fs::create_dir_all(dir);
    let pid = std::process::id();
    let path = format!("{dir}/trace-{pid}-{tag}.tsv");
    let Ok(mut f) = std::fs::File::create(&path) else {
        return;
    };
    let mono = now_ns();
    let real = realtime_ns();
    let total = WRITE_IDX.load(Ordering::Acquire);
    let count = total.min(TRACE_CAP);
    let overflow = OVERFLOW.load(Ordering::Relaxed);
    let overhead_ns = OVERHEAD_NS.load(Ordering::Relaxed);
    let sched_calls = SCHEDSTAT_CALLS.load(Ordering::Relaxed);
    let io_bound = IO_ENTER_PTR.load(Ordering::Acquire) != 0;
    let cmdline = std::fs::read_to_string("/proc/self/cmdline")
        .unwrap_or_default()
        .replace('\0', " ");
    let _ = writeln!(
        f,
        "# pid={pid} tag={tag} mono_ns={mono} real_ns={real} events={count} overflow={overflow} sched_calls={sched_calls} overhead_ns={overhead_ns} io_bound={io_bound} cmd={cmdline}"
    );
    {
        let names = SVC_NAMES.lock().unwrap_or_else(|e| e.into_inner());
        for (i, n) in names.iter().enumerate() {
            let _ = writeln!(f, "# svc	{}	{n}", i + 1);
        }
    }
    let _ = writeln!(f, "idx	ts_ns	tid	kind	svc_id	flags	seq	arg0	arg1");
    for i in 0..count {
        let ev = unsafe { (*RING.0.get())[i] };
        if ev.kind == 0 {
            continue;
        }
        let _ = writeln!(
            f,
            "{i}	{}	{}	{}	{}	{:#x}	{}	{}	{}",
            ev.ts_ns,
            ev.tid,
            kind_name(ev.kind),
            ev.svc_id,
            ev.flags,
            ev.seq,
            ev.arg0,
            ev.arg1
        );
    }
    let _ = f.flush();
}
