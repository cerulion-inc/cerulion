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
use core::marker::PhantomData;
use core::mem::offset_of;
use core::ptr;
use core::sync::atomic::{AtomicU32, Ordering};

use crate::recursion::ReentryFlag;
use crate::window::BorrowWindow;

const HOOK_TLS_BYTES: usize = 256;
const HOOK_TLS_ALIGN: usize = 16;

#[repr(C)]
pub struct HookTls {
    /// 0 until this thread's block has been written with `HookTls::new`.
    /// The C block is `.tbss`, so it starts zero, and a zeroed `Vec` is not
    /// a valid empty vector.
    live: Cell<u8>,
    /// Set by the thread-exit destructor. Later window accesses and re-arming
    /// report destroyed, while the guard and fork state stay live for the
    /// thread's whole life (matching const-initialized `thread_local!`s without
    /// destructors on main).
    destroyed: Cell<bool>,
    /// Mirrors `window.is_some()` so the no-window hot path avoids touching
    /// the `RefCell` borrow flag at all.
    window_armed: Cell<bool>,
    window_poisoned: Cell<bool>,
    guard: ReentryFlag,
    atfork_guard_held: Cell<bool>,
    atfork_locks_held: Cell<bool>,
    atfork_interval_armed: Cell<bool>,
    dtor_armed: Cell<bool>,
    window_suspended: Cell<u32>,
    window: RefCell<Option<BorrowWindow>>,
}

impl HookTls {
    const fn new() -> Self {
        Self {
            live: Cell::new(1),
            destroyed: Cell::new(false),
            window_armed: Cell::new(false),
            window_poisoned: Cell::new(false),
            guard: ReentryFlag::new(),
            atfork_guard_held: Cell::new(false),
            atfork_locks_held: Cell::new(false),
            atfork_interval_armed: Cell::new(false),
            dtor_armed: Cell::new(false),
            window_suspended: Cell::new(0),
            window: RefCell::new(None),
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

#[cold]
#[inline(never)]
unsafe fn init_block(ptr: *mut HookTls) {
    // SAFETY: caller verified `ptr` is this thread's uninitialized block.
    unsafe { ptr.write(HookTls::new()) };
}

/// Non-Send/non-Sync handle to this thread's live initial-exec TLS block.
/// Fetched once per hooked allocator call so the hot path makes a single C
/// accessor call and zero indirect function-pointer calls.
#[derive(Clone, Copy)]
pub struct TlsBlock(*mut HookTls);

impl TlsBlock {
    #[inline(always)]
    pub fn guard_try_set(self) -> bool {
        // SAFETY: `self.0` is this thread's live block; `guard` is interior-mutable.
        unsafe { (*ptr::addr_of!((*self.0).guard)).try_set() }
    }

    #[inline(always)]
    pub fn guard_clear(self) {
        // SAFETY: `self.0` is this thread's live block; `guard` is interior-mutable.
        unsafe { (*ptr::addr_of!((*self.0).guard)).clear() }
    }

    #[inline(always)]
    pub fn window_active(self) -> bool {
        // SAFETY: `self.0` is this thread's live block; all three fields are `Cell`.
        unsafe {
            (*ptr::addr_of!((*self.0).window_armed)).get()
                && !(*ptr::addr_of!((*self.0).window_poisoned)).get()
                && (*ptr::addr_of!((*self.0).window_suspended)).get() == 0
        }
    }

    #[inline(always)]
    pub fn window_poisoned(self) -> bool {
        // SAFETY: `self.0` is this thread's live block.
        unsafe { (*ptr::addr_of!((*self.0).window_poisoned)).get() }
    }

    #[inline(always)]
    pub fn window_destroyed(self) -> bool {
        // SAFETY: `self.0` is this thread's live block; `destroyed` is a `Cell<bool>`.
        unsafe { (*ptr::addr_of!((*self.0).destroyed)).get() }
    }

    #[inline(always)]
    pub fn with_window_mut<R>(
        self,
        f: impl FnOnce(&mut BorrowWindow) -> R,
        absent: impl FnOnce() -> R,
    ) -> R {
        if !self.window_active() {
            return absent();
        }
        // SAFETY: `window` is a RefCell in this thread's live block.
        let w = unsafe { &*ptr::addr_of!((*self.0).window) };
        match w
            .try_borrow_mut()
            .ok()
            .and_then(|mut slot| slot.as_mut().map(f))
        {
            Some(r) => r,
            None => absent(),
        }
    }

    #[inline(always)]
    pub fn with_window<R>(
        self,
        f: impl FnOnce(&BorrowWindow) -> R,
        absent: impl FnOnce() -> R,
    ) -> R {
        if !self.window_active() {
            return absent();
        }
        // SAFETY: `window` is a RefCell in this thread's live block.
        let w = unsafe { &*ptr::addr_of!((*self.0).window) };
        match w.try_borrow().ok().and_then(|slot| slot.as_ref().map(f)) {
            Some(r) => r,
            None => absent(),
        }
    }
}

#[inline(always)]
pub fn current_block() -> Option<TlsBlock> {
    // SAFETY: the C accessor returns this thread's initial-exec block, aligned
    // to 16 and at least 256 bytes, which covers `HookTls`. It stays mapped
    // until the thread's TLS is unmapped, after every destructor.
    let ptr = unsafe { cerulion_heaphook_tls_ptr() as *mut HookTls };
    if ptr.is_null() {
        return None;
    }
    // SAFETY: `live` is a `Cell<u8>` inside the block.
    if unsafe { (*ptr::addr_of!((*ptr).live)).get() } == 0 {
        // SAFETY: exclusive to this thread and not yet live.
        unsafe { init_block(ptr) };
    }
    Some(TlsBlock(ptr))
}

#[inline(always)]
pub fn set_window_armed(armed: bool) {
    if let Some(blk) = current_block() {
        if !blk.window_destroyed() {
            // SAFETY: `window_armed` is a `Cell<bool>` in this thread's live block.
            unsafe { (*ptr::addr_of!((*blk.0).window_armed)).set(armed) };
        }
    }
}

pub struct Slot<T: 'static> {
    offset: usize,
    hide_after_teardown: bool,
    _marker: PhantomData<fn() -> &'static T>,
}

impl<T: 'static> Slot<T> {
    pub const fn new(offset: usize) -> Self {
        Self {
            offset,
            hide_after_teardown: false,
            _marker: PhantomData,
        }
    }

    pub const fn new_window(offset: usize) -> Self {
        Self {
            offset,
            hide_after_teardown: true,
            _marker: PhantomData,
        }
    }

    #[inline(always)]
    pub fn try_with<R>(&self, f: impl FnOnce(&T) -> R) -> Result<R, Destroyed> {
        let blk = current_block().ok_or(Destroyed)?;
        if self.hide_after_teardown && blk.window_destroyed() {
            return Err(Destroyed);
        }
        // SAFETY: `self.offset` is the compile-time `offset_of!` of a `T`
        // field inside `HookTls`, which is live on this thread. The field is
        // interior-mutable, and no `&mut HookTls` is created anywhere here.
        let field = unsafe { &*(blk.0.cast::<u8>().add(self.offset).cast::<T>()) };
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

pub static GUARD: Slot<ReentryFlag> = Slot::new(offset_of!(HookTls, guard));
pub static WINDOW: Slot<RefCell<Option<BorrowWindow>>> =
    Slot::new_window(offset_of!(HookTls, window));
pub static WINDOW_POISONED: Slot<Cell<bool>> = Slot::new(offset_of!(HookTls, window_poisoned));
pub static ATFORK_GUARD_HELD: Slot<Cell<bool>> = Slot::new(offset_of!(HookTls, atfork_guard_held));
pub static ATFORK_INTERVAL_ARMED: Slot<Cell<bool>> =
    Slot::new(offset_of!(HookTls, atfork_interval_armed));
pub static ATFORK_LOCKS_HELD: Slot<Cell<bool>> = Slot::new(offset_of!(HookTls, atfork_locks_held));
pub static WINDOW_SUSPENDED: Slot<Cell<u32>> = Slot::new(offset_of!(HookTls, window_suspended));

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
///
/// Returns whether this thread's exit cleanup is registered: `true` if the
/// destructor was already armed for this thread or `pthread_setspecific` succeeded,
/// `false` if the key was not created, this thread's block is gone, or
/// `pthread_setspecific` failed. `arm_window` refuses to arm on `false`, because a
/// thread that exits with an armed window would then leak its ledger.
pub fn arm_destructor_for_this_thread() -> bool {
    #[cfg(test)]
    if TEST_CLEANUP_FAILURE.load(Ordering::Acquire) == TEST_FAIL_KEY_MISSING {
        return false;
    }
    let key = DTOR_KEY.load(Ordering::Acquire);
    if key == u32::MAX {
        return false;
    }
    let Some(blk) = current_block() else {
        return false;
    };
    if blk.window_destroyed() {
        return false;
    }
    let ptr = blk.0;
    // SAFETY: `dtor_armed` is a Cell in this thread's live block.
    if unsafe { (*ptr::addr_of!((*ptr).dtor_armed)).get() } {
        return true;
    }
    #[cfg(test)]
    if TEST_CLEANUP_FAILURE.load(Ordering::Acquire) == TEST_FAIL_SETSPECIFIC {
        return false;
    }
    // SAFETY: `key` was returned by `pthread_key_create`. The non-null value
    // is a sentinel; the destructor does not dereference it.
    let rc =
        unsafe { libc::pthread_setspecific(key as libc::pthread_key_t, ptr::dangling::<c_void>()) };
    if rc == 0 {
        // SAFETY: same Cell.
        unsafe { (*ptr::addr_of!((*ptr).dtor_armed)).set(true) };
        true
    } else {
        false
    }
}

/// Test-only seam: no cleanup registration failure is forced.
#[cfg(test)]
pub(crate) const TEST_FAIL_NONE: u8 = 0;
/// Test-only seam: behave as if `pthread_key_create` had failed at load.
#[cfg(test)]
pub(crate) const TEST_FAIL_KEY_MISSING: u8 = 1;
/// Test-only seam: behave as if `pthread_setspecific` failed for this thread.
#[cfg(test)]
pub(crate) const TEST_FAIL_SETSPECIFIC: u8 = 2;
#[cfg(test)]
static TEST_CLEANUP_FAILURE: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(0);

/// Test-only: force cleanup registration to fail in the chosen way.
#[cfg(test)]
pub(crate) fn set_test_cleanup_failure(mode: u8) {
    TEST_CLEANUP_FAILURE.store(mode, Ordering::Release);
}

extern "C" fn thread_exit(_sentinel: *mut c_void) {
    // SAFETY: same block as `current_block`, still mapped during pthread key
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
    // SAFETY: mark destroyed and clear window_armed BEFORE dropping the window
    // so any re-entrant `free`/`malloc` while the ledger drops, and any later
    // library destructor on this thread, finds no window, takes the plain
    // allocator / global-classification path, and cannot re-arm one. The
    // guard stays usable, so those calls still hold it around the locks.
    unsafe { (*ptr::addr_of!((*ptr).window_armed)).set(false) };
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
