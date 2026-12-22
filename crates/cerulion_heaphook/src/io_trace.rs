// SPDX-License-Identifier: AGPL-3.0-only
//! Throwaway thread-scoped syscall tracer for fsync/fdatasync/fchmod/close/unlink
//! during service reply publisher creation. Zero overhead when inactive.

use core::ffi::{c_char, c_int};
use core::sync::atomic::{AtomicI64, AtomicU32, AtomicU64, AtomicUsize, Ordering};

const EV_IO_FSYNC: u16 = 21;
const EV_IO_FDATASYNC: u16 = 22;
const EV_IO_FCHMOD: u16 = 23;
const EV_IO_CLOSE: u16 = 24;
const EV_IO_UNLINK: u16 = 25;

type IoCb = unsafe extern "C" fn(u16, u16, i64, u64, u64);

static IO_CB: AtomicUsize = AtomicUsize::new(0);
static IO_ACTIVE: AtomicU32 = AtomicU32::new(0);

const SLOTS: usize = 32;
#[allow(clippy::declare_interior_mutable_const)]
const ZERO_U64: AtomicU64 = AtomicU64::new(0);
#[allow(clippy::declare_interior_mutable_const)]
const ZERO_I64: AtomicI64 = AtomicI64::new(0);

// Each slot packs: (tid: u32) << 32 | (svc_id: u16) << 16 | (depth: u16)
static SLOT_META: [AtomicU64; SLOTS] = [ZERO_U64; SLOTS];
static SLOT_SEQ: [AtomicI64; SLOTS] = [ZERO_I64; SLOTS];

static REAL_FSYNC: AtomicUsize = AtomicUsize::new(0);
static REAL_FDATASYNC: AtomicUsize = AtomicUsize::new(0);
static REAL_FCHMOD: AtomicUsize = AtomicUsize::new(0);
static REAL_UNLINK: AtomicUsize = AtomicUsize::new(0);

#[inline(always)]
fn tid() -> u32 {
    unsafe { libc::syscall(libc::SYS_gettid) as u32 }
}

#[inline(always)]
fn now_ns() -> i64 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts);
    }
    (ts.tv_sec as i64) * 1_000_000_000 + (ts.tv_nsec as i64)
}

#[inline(always)]
fn active_ctx() -> Option<(u16, i64, IoCb)> {
    if IO_ACTIVE.load(Ordering::Relaxed) == 0 {
        return None;
    }
    let cb_ptr = IO_CB.load(Ordering::Acquire);
    if cb_ptr == 0 {
        return None;
    }
    let me = tid() as u64;
    for i in 0..SLOTS {
        let m = SLOT_META[i].load(Ordering::Relaxed);
        if (m >> 32) == me && (m & 0xffff) > 0 {
            let svc_id = ((m >> 16) & 0xffff) as u16;
            let seq = SLOT_SEQ[i].load(Ordering::Relaxed);
            let cb: IoCb = unsafe { core::mem::transmute(cb_ptr) };
            return Some((svc_id, seq, cb));
        }
    }
    None
}

#[no_mangle]
pub unsafe extern "C" fn cerulion_heaphook_set_io_trace_cb(cb: usize) {
    IO_CB.store(cb, Ordering::Release);
}

#[no_mangle]
pub unsafe extern "C" fn cerulion_heaphook_io_trace_enter(svc_id: u16, seq: i64) {
    let me = tid() as u64;
    for i in 0..SLOTS {
        let m = SLOT_META[i].load(Ordering::Relaxed);
        if (m >> 32) == me {
            let depth = (m & 0xffff).saturating_add(1);
            SLOT_SEQ[i].store(seq, Ordering::Relaxed);
            SLOT_META[i].store((me << 32) | ((svc_id as u64) << 16) | depth, Ordering::Release);
            IO_ACTIVE.fetch_add(1, Ordering::AcqRel);
            return;
        }
    }
    for i in 0..SLOTS {
        if SLOT_META[i]
            .compare_exchange(
                0,
                (me << 32) | ((svc_id as u64) << 16) | 1,
                Ordering::AcqRel,
                Ordering::Relaxed,
            )
            .is_ok()
        {
            SLOT_SEQ[i].store(seq, Ordering::Relaxed);
            IO_ACTIVE.fetch_add(1, Ordering::AcqRel);
            return;
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn cerulion_heaphook_io_trace_exit() {
    let me = tid() as u64;
    for i in 0..SLOTS {
        let m = SLOT_META[i].load(Ordering::Relaxed);
        if (m >> 32) == me {
            let depth = m & 0xffff;
            if depth <= 1 {
                SLOT_META[i].store(0, Ordering::Release);
            } else {
                SLOT_META[i].store((m & !0xffff) | (depth - 1), Ordering::Release);
            }
            IO_ACTIVE.fetch_sub(1, Ordering::AcqRel);
            return;
        }
    }
}

#[inline]
unsafe fn resolve_or_zero(slot: &AtomicUsize, name: &core::ffi::CStr) -> usize {
    let p = slot.load(Ordering::Acquire);
    if p != 0 {
        return p;
    }
    let resolved = libc::dlsym(libc::RTLD_NEXT, name.as_ptr()) as usize;
    if resolved != 0 {
        slot.store(resolved, Ordering::Release);
    }
    resolved
}

#[no_mangle]
pub unsafe extern "C" fn fsync(fd: c_int) -> c_int {
    let ctx = active_ctx();
    let t0 = if ctx.is_some() { now_ns() } else { 0 };
    let p = resolve_or_zero(&REAL_FSYNC, c"fsync");
    let ret = if p != 0 {
        let f: unsafe extern "C" fn(c_int) -> c_int = core::mem::transmute(p);
        f(fd)
    } else {
        libc::syscall(libc::SYS_fsync, fd) as c_int
    };
    if let Some((svc_id, seq, cb)) = ctx {
        let dt = now_ns().saturating_sub(t0) as u64;
        cb(EV_IO_FSYNC, svc_id, seq, dt, fd as u64);
    }
    ret
}

#[no_mangle]
pub unsafe extern "C" fn fdatasync(fd: c_int) -> c_int {
    let ctx = active_ctx();
    let t0 = if ctx.is_some() { now_ns() } else { 0 };
    let p = resolve_or_zero(&REAL_FDATASYNC, c"fdatasync");
    let ret = if p != 0 {
        let f: unsafe extern "C" fn(c_int) -> c_int = core::mem::transmute(p);
        f(fd)
    } else {
        libc::syscall(libc::SYS_fdatasync, fd) as c_int
    };
    if let Some((svc_id, seq, cb)) = ctx {
        let dt = now_ns().saturating_sub(t0) as u64;
        cb(EV_IO_FDATASYNC, svc_id, seq, dt, fd as u64);
    }
    ret
}

#[no_mangle]
pub unsafe extern "C" fn fchmod(fd: c_int, mode: libc::mode_t) -> c_int {
    let ctx = active_ctx();
    let t0 = if ctx.is_some() { now_ns() } else { 0 };
    let p = resolve_or_zero(&REAL_FCHMOD, c"fchmod");
    let ret = if p != 0 {
        let f: unsafe extern "C" fn(c_int, libc::mode_t) -> c_int = core::mem::transmute(p);
        f(fd, mode)
    } else {
        libc::syscall(libc::SYS_fchmod, fd, mode) as c_int
    };
    if let Some((svc_id, seq, cb)) = ctx {
        let dt = now_ns().saturating_sub(t0) as u64;
        cb(EV_IO_FCHMOD, svc_id, seq, dt, fd as u64);
    }
    ret
}

#[no_mangle]
pub unsafe extern "C" fn close(fd: c_int) -> c_int {
    let ctx = active_ctx();
    let t0 = if ctx.is_some() { now_ns() } else { 0 };
    let ret = libc::syscall(libc::SYS_close, fd) as c_int;
    if let Some((svc_id, seq, cb)) = ctx {
        let dt = now_ns().saturating_sub(t0) as u64;
        cb(EV_IO_CLOSE, svc_id, seq, dt, fd as u64);
    }
    ret
}

#[no_mangle]
pub unsafe extern "C" fn unlink(path: *const c_char) -> c_int {
    let ctx = active_ctx();
    let t0 = if ctx.is_some() { now_ns() } else { 0 };
    let p = resolve_or_zero(&REAL_UNLINK, c"unlink");
    let ret = if p != 0 {
        let f: unsafe extern "C" fn(*const c_char) -> c_int = core::mem::transmute(p);
        f(path)
    } else {
        libc::syscall(libc::SYS_unlinkat, libc::AT_FDCWD, path, 0) as c_int
    };
    if let Some((svc_id, seq, cb)) = ctx {
        let dt = now_ns().saturating_sub(t0) as u64;
        cb(EV_IO_UNLINK, svc_id, seq, dt, ret as i64 as u64);
    }
    ret
}
