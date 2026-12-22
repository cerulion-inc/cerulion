// SPDX-License-Identifier: AGPL-3.0-only
//! Initial-exec per-thread storage for the hook's non-test thread state.
//!
//! The block lives in `tls_ie.c` with `tls_model("initial-exec")`. A
//! startup-loaded access is a thread-pointer offset: no `__tls_get_addr` and
//! no TLSDESC resolver. A late `dlopen` that cannot get static TLS fails in
//! the loader instead of taking the dynamic path.
//!
//! Access goes through raw pointers. The block is interior-mutable
//! (`Cell`/`RefCell`), and no `&mut HookTls` is ever formed, so a hooked
//! `free` that re-enters while the thread-exit destructor is dropping the
//! window ledger cannot overlap a mutable reference to the same block.

use core::cell::{Cell, RefCell};
use core::ffi::c_void;
use core::ptr;
use core::sync::atomic::{AtomicU32, Ordering};

use crate::recursion::ReentryFlag;
use crate::window::BorrowWindow;

const HOOK_TLS_BYTES: usize = 256;
const HOOK_TLS_ALIGN: usize = 16;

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
    /// The C block is `.tbss`, so it starts zero, and a zeroed `Vec` is not
    /// a valid empty vector.
    live: Cell<u8>,
    /// Set by the thread-exit destructor. Later accesses report destroyed,
    /// matching `LocalKey::try_with` after Rust TLS teardown.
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

const _: () = assert!(core::mem::size_of::<HookTls>() <= HOOK_TLS_BYTES);
const _: () = assert!(core::mem::align_of::<HookTls>() <= HOOK_TLS_ALIGN);

extern "C" {
    fn cerulion_heaphook_tls_ptr() -> *mut c_void;
}

/// Returned where `LocalKey::try_with` would return `AccessError`.
#[derive(Debug, Clone, Copy)]
pub struct Destroyed;

pub struct Slot<T: 'static> {
    proj: unsafe fn(*mut HookTls) -> *const T,
}

impl<T: 'static> Slot<T> {
    pub const fn new(proj: unsafe fn(*mut HookTls) -> *const T) -> Self {
        Self { proj }
    }

    pub fn try_with<R>(&self, f: impl FnOnce(&T) -> R) -> Result<R, Destroyed> {
        let ptr = current()?;
        // SAFETY: `proj` returns a field inside this thread's live block.
        // The field is interior-mutable, and this shared reference lasts only
        // for `f`. No `&mut HookTls` is created anywhere in this module.
        let field = unsafe { &*(self.proj)(ptr) };
        Ok(f(field))
    }

    #[cfg(test)]
    pub fn with<R>(&self, f: impl FnOnce(&T) -> R) -> R {
        match self.try_with(f) {
            Ok(v) => v,
            Err(_) => panic!("heaphook thread state accessed after its destructor"),
        }
    }
}

fn current() -> Result<*mut HookTls, Destroyed> {
    // SAFETY: the C accessor returns this thread's initial-exec block, aligned
    // to 16 and at least 256 bytes, which covers `HookTls`. It stays mapped
    // until the thread's TLS is unmapped, after every destructor.
    let ptr = unsafe { cerulion_heaphook_tls_ptr() as *mut HookTls };
    if ptr.is_null() {
        return Err(Destroyed);
    }
    // SAFETY: `live` is a `Cell<u8>` inside the block. Reading it through a
    // raw pointer does not create a reference that overlaps a write.
    let live = unsafe { (*ptr::addr_of!((*ptr).live)).get() };
    if live == 0 {
        // SAFETY: the block is exclusive to this thread and not yet live.
        unsafe { ptr.write(HookTls::new()) };
    }
    // SAFETY: initialized above or on an earlier access.
    let destroyed = unsafe { (*ptr::addr_of!((*ptr).destroyed)).get() };
    if destroyed {
        return Err(Destroyed);
    }
    Ok(ptr)
}

pub static GUARD: Slot<ReentryFlag> = Slot::new(|t| unsafe { ptr::addr_of!((*t).guard) });
pub static WINDOW: Slot<RefCell<Option<BorrowWindow>>> =
    Slot::new(|t| unsafe { ptr::addr_of!((*t).window) });
pub static WINDOW_POISONED: Slot<Cell<bool>> =
    Slot::new(|t| unsafe { ptr::addr_of!((*t).window_poisoned) });
pub static ATFORK_GUARD_HELD: Slot<Cell<bool>> =
    Slot::new(|t| unsafe { ptr::addr_of!((*t).atfork_guard_held) });
pub static ATFORK_INTERVAL_ARMED: Slot<Cell<bool>> =
    Slot::new(|t| unsafe { ptr::addr_of!((*t).atfork_interval_armed) });
pub static ATFORK_LOCKS_HELD: Slot<Cell<bool>> =
    Slot::new(|t| unsafe { ptr::addr_of!((*t).atfork_locks_held) });
pub static WINDOW_SUSPENDED: Slot<Cell<u32>> =
    Slot::new(|t| unsafe { ptr::addr_of!((*t).window_suspended) });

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

/// Ask for `thread_exit` on this thread. Called from `arm_window` under the
/// control guard, never from `malloc`: `pthread_setspecific` may `calloc` a
/// second-level key block when the key index is >= 32, and that allocation
/// must not land in an armed window.
pub fn arm_destructor_for_this_thread() {
    let key = DTOR_KEY.load(Ordering::Acquire);
    if key == u32::MAX {
        return;
    }
    let ptr = match current() {
        Ok(t) => t,
        Err(_) => return,
    };
    // SAFETY: `dtor_armed` is a Cell in this thread's live block.
    if unsafe { (*ptr::addr_of!((*ptr).dtor_armed)).get() } {
        return;
    }
    // SAFETY: `key` was returned by `pthread_key_create`. The non-null value
    // is a sentinel; the destructor does not dereference it.
    let rc =
        unsafe { libc::pthread_setspecific(key as libc::pthread_key_t, ptr::dangling::<c_void>()) };
    if rc == 0 {
        // SAFETY: same Cell.
        unsafe { (*ptr::addr_of!((*ptr).dtor_armed)).set(true) };
    }
}

extern "C" fn thread_exit(_sentinel: *mut c_void) {
    // SAFETY: same block as `current`, still mapped during pthread key
    // destructors. Only raw pointers and interior mutability are used.
    let ptr = unsafe { cerulion_heaphook_tls_ptr() as *mut HookTls };
    if ptr.is_null() {
        return;
    }
    let live = unsafe { (*ptr::addr_of!((*ptr).live)).get() };
    if live == 0 {
        return;
    }
    let poisoned = unsafe { (*ptr::addr_of!((*ptr).window_poisoned)).get() };
    // SAFETY: mark destroyed BEFORE dropping the window so any re-entrant
    // `free`/`malloc` while the ledger drops — and any later library
    // destructor on this thread — sees `Destroyed`, takes the plain allocator /
    // global-classification path, and cannot re-arm a window.
    unsafe { (*ptr::addr_of!((*ptr).destroyed)).set(true) };
    // Take the window out and release the `RefCell` borrow BEFORE dropping
    // the `BorrowWindow` (same order as `disarm_window`). Dropping the
    // ledger `Vec` calls `free`, which re-enters the hook; the borrow must
    // already be gone so no re-entrant hook can observe an active borrow.
    let taken = {
        // SAFETY: `window` is a RefCell in this thread's live block.
        let window = unsafe { &*ptr::addr_of!((*ptr).window) };
        window
            .try_borrow_mut()
            .ok()
            .and_then(|mut slot| slot.take())
    };
    if let Some(win) = taken {
        if poisoned {
            // Fork child inherited a mid-borrow window. Do not free the ledger.
            core::mem::forget(win);
        } else {
            drop(win);
        }
    }
}
