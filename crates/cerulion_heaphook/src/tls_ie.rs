// SPDX-License-Identifier: AGPL-3.0-only
//! Initial-exec per-thread storage for the hook's non-test thread state.
//!
//! PROTOTYPE, local only, not compiled on the box.
//!
//! The storage is one TLS symbol defined in assembly so the access sequence is
//! initial-exec on both Linux architectures. A startup-loaded (LD_PRELOAD)
//! initial-exec access is a thread-pointer offset: no `__tls_get_addr`, no
//! TLSDESC resolver, and no DTV resize. A late `dlopen` that cannot get static
//! TLS fails in the loader instead of taking the dynamic path.

use core::cell::{Cell, RefCell};
use core::ffi::c_void;
use core::sync::atomic::{AtomicU32, Ordering};

use crate::recursion::ReentryFlag;
use crate::window::BorrowWindow;

#[repr(C)]
pub struct HookTls {
    window: RefCell<Option<BorrowWindow>>,
    guard: ReentryFlag,
    window_suspended: Cell<u32>,
    window_poisoned: Cell<bool>,
    atfork_guard_held: Cell<bool>,
    atfork_locks_held: Cell<bool>,
    atfork_interval_armed: Cell<bool>,
    /// 0 until this thread's block has been written with `HookTls::new`.
    /// `.tbss` starts zero, and a zeroed `Vec` inside `BorrowWindow` is not a
    /// valid empty vector, so nothing may drop the window before this is set.
    live: Cell<u8>,
    /// Set by the thread-exit destructor. Later accesses report the same
    /// "destroyed" result `LocalKey::try_with` reports after Rust TLS teardown.
    destroyed: Cell<bool>,
    dtor_armed: Cell<bool>,
}

impl HookTls {
    const fn new() -> Self {
        Self {
            window: RefCell::new(None),
            guard: ReentryFlag::new(),
            window_suspended: Cell::new(0),
            window_poisoned: Cell::new(false),
            atfork_guard_held: Cell::new(false),
            atfork_locks_held: Cell::new(false),
            atfork_interval_armed: Cell::new(false),
            live: Cell::new(1),
            destroyed: Cell::new(false),
            dtor_armed: Cell::new(false),
        }
    }
}

const _: () = assert!(core::mem::size_of::<HookTls>() <= 256);
const _: () = assert!(core::mem::align_of::<HookTls>() <= 16);

// Storage and the initial-exec accessor live in tls_ie.c.

extern "C" {
    fn cerulion_heaphook_tls_ptr() -> *mut HookTls;
}

/// Returned where `LocalKey::try_with` would return `AccessError`.
#[derive(Debug, Clone, Copy)]
pub struct Destroyed;

pub struct Slot<T: 'static> {
    proj: fn(&HookTls) -> &T,
}

impl<T: 'static> Slot<T> {
    pub const fn new(proj: fn(&HookTls) -> &T) -> Self {
        Self { proj }
    }

    pub fn try_with<R>(&self, f: impl FnOnce(&T) -> R) -> Result<R, Destroyed> {
        let tls = current()?;
        Ok(f((self.proj)(tls)))
    }

    pub fn with<R>(&self, f: impl FnOnce(&T) -> R) -> R {
        match self.try_with(f) {
            Ok(v) => v,
            Err(_) => panic!("heaphook thread state accessed after its destructor"),
        }
    }
}

fn current() -> Result<&'static HookTls, Destroyed> {
    // SAFETY: `cerulion_heaphook_tls_ptr` returns this thread's address of the
    // 256-byte initial-exec TLS symbol `cerulion_heaphook_hook_tls`, which is
    // aligned to 16 and lives until the thread's TLS block is unmapped, after
    // every destructor. The block is only written through this function, and
    // only by the thread that owns it, so the reference is unique to that
    // thread and does not alias another thread's block.
    let ptr = unsafe { cerulion_heaphook_tls_ptr() };
    if ptr.is_null() {
        return Err(Destroyed);
    }
    let tls = unsafe { &*ptr };
    if tls.live.get() == 0 {
        unsafe { ptr.write(HookTls::new()) };
    }
    if tls.destroyed.get() {
        return Err(Destroyed);
    }
    Ok(tls)
}

pub static GUARD: Slot<ReentryFlag> = Slot::new(|t| &t.guard);
pub static WINDOW: Slot<RefCell<Option<BorrowWindow>>> = Slot::new(|t| &t.window);
pub static WINDOW_POISONED: Slot<Cell<bool>> = Slot::new(|t| &t.window_poisoned);
pub static ATFORK_GUARD_HELD: Slot<Cell<bool>> = Slot::new(|t| &t.atfork_guard_held);
pub static ATFORK_INTERVAL_ARMED: Slot<Cell<bool>> = Slot::new(|t| &t.atfork_interval_armed);
pub static ATFORK_LOCKS_HELD: Slot<Cell<bool>> = Slot::new(|t| &t.atfork_locks_held);
pub static WINDOW_SUSPENDED: Slot<Cell<u32>> = Slot::new(|t| &t.window_suspended);

static DTOR_KEY: AtomicU32 = AtomicU32::new(u32::MAX);

/// Create the pthread key whose destructor drops an armed `WINDOW`.
/// Called from the load constructor, not from an allocator entry.
pub fn install_destructor_key() {
    let mut key: libc::pthread_key_t = 0;
    // SAFETY: `key` is a valid out-pointer. The destructor only touches this
    // thread's hook TLS.
    let rc = unsafe { libc::pthread_key_create(&mut key, Some(thread_exit)) };
    if rc == 0 {
        DTOR_KEY.store(key as u32, Ordering::Release);
    }
}

/// Ask for `thread_exit` on this thread. Called from `arm_window`, which already
/// allocates, and never from `malloc` itself: `pthread_setspecific` may
/// `calloc` a second-level key block when the key index is >= 32.
pub fn arm_destructor_for_this_thread() {
    let key = DTOR_KEY.load(Ordering::Acquire);
    if key == u32::MAX {
        return;
    }
    let tls = match current() {
        Ok(t) => t,
        Err(_) => return,
    };
    if tls.dtor_armed.get() {
        return;
    }
    // SAFETY: `key` was returned by `pthread_key_create`. The non-null value
    // is a sentinel; the destructor does not dereference it.
    let rc =
        unsafe { libc::pthread_setspecific(key as libc::pthread_key_t, 1usize as *const c_void) };
    if rc == 0 {
        tls.dtor_armed.set(true);
    }
}

extern "C" fn thread_exit(_sentinel: *mut c_void) {
    // SAFETY: same TLS block as `current`, still mapped during pthread key
    // destructors.
    let ptr = unsafe { cerulion_heaphook_tls_ptr() };
    if ptr.is_null() {
        return;
    }
    let tls = unsafe { &mut *ptr };
    if tls.live.get() == 0 {
        return;
    }
    // A fork child that inherited a mid-borrow window is poisoned. Dropping
    // that ledger would call `free`, which is not safe if the fork happened
    // while the allocator lock was held. Forget it, matching
    // `clear_window_forget_ledger`.
    if tls.window_poisoned.get() {
        if let Ok(mut slot) = tls.window.try_borrow_mut() {
            if let Some(win) = slot.take() {
                core::mem::forget(win);
            }
        }
    } else if let Ok(mut slot) = tls.window.try_borrow_mut() {
        // Take before drop, same discipline as `disarm_window`.
        let _taken = slot.take();
    } else if let Ok(slot) = tls.window.try_borrow() {
        let _ = slot;
    }
    tls.destroyed.set(true);
}
