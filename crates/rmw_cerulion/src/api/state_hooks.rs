use std::collections::BTreeMap;
use std::ffi::{c_char, c_void, CStr};
use std::sync::{Condvar, Mutex, MutexGuard};
use std::thread::ThreadId;

use cerulion_core::state::BoundedSink;
use cerulion_core::state_restore::{AnchorBlob, ANCHOR_BLOB_HEADER_SIZE};

use crate::ffi::ffi_guard;
use crate::replay::log::{NodeState, TimerPhase};

type Read<T> = unsafe extern "C" fn(*mut c_void, *mut T, usize) -> isize;
type Restore =
    unsafe extern "C" fn(*mut c_void, *const u8, usize, *const TimerPhase, usize) -> bool;

#[repr(C)]
pub struct StateHooks {
    pub version: u32,
    pub shape: u64,
    pub context: *mut c_void,
    pub capture: Option<Read<u8>>,
    pub restore: Option<Restore>,
    pub timers: Option<Read<TimerPhase>>,
}

#[derive(Clone, Copy)]
struct ContextPtr(*mut c_void);

// SAFETY: the C ABI contract requires caller-supplied context pointers to remain
// valid and safe to pass to registered callbacks until unregister returns true.
unsafe impl Send for ContextPtr {}

#[derive(Clone, Copy)]
struct Hook {
    shape: u64,
    context: ContextPtr,
    capture: Read<u8>,
    restore: Restore,
    timers: Option<Read<TimerPhase>>,
}

struct Registry {
    hooks: BTreeMap<String, Hook>,
    owner: Option<ThreadId>,
}

static REGISTRY: Mutex<Registry> = Mutex::new(Registry {
    hooks: BTreeMap::new(),
    owner: None,
});
static IDLE: Condvar = Condvar::new();

fn idle() -> Option<MutexGuard<'static, Registry>> {
    let guard = REGISTRY.lock().unwrap_or_else(|e| e.into_inner());
    if guard.owner == Some(std::thread::current().id()) {
        return None;
    }
    Some(
        IDLE.wait_while(guard, |r| r.owner.is_some())
            .unwrap_or_else(|e| e.into_inner()),
    )
}

/// # Safety
/// The name must be a C string and the table readable. Callbacks and context
/// must remain valid until unregister returns true. Callbacks must not unwind.
#[no_mangle]
pub unsafe extern "C" fn cerulion_rmw_register_state_hooks(
    node: *const c_char,
    hooks: *const StateHooks,
) -> bool {
    ffi_guard(false, || {
        if node.is_null() || hooks.is_null() {
            return false;
        }
        let Ok(node) = CStr::from_ptr(node).to_str() else {
            return false;
        };
        let h = &*hooks;
        if !node.starts_with('/') || node.len() < 2 || h.version != 1 {
            return false;
        }
        let (Some(capture), Some(restore)) = (h.capture, h.restore) else {
            return false;
        };
        let Some(mut registry) = idle() else {
            return false;
        };
        if registry.hooks.contains_key(node) {
            return false;
        }
        registry.hooks.insert(
            node.to_owned(),
            Hook {
                shape: h.shape,
                context: ContextPtr(h.context),
                capture,
                restore,
                timers: h.timers,
            },
        );
        true
    })
}

/// # Safety
/// The name must be a valid C string for a registration owned by the caller.
#[no_mangle]
pub unsafe extern "C" fn cerulion_rmw_unregister_state_hooks(node: *const c_char) -> bool {
    ffi_guard(false, || {
        !node.is_null()
            && CStr::from_ptr(node)
                .to_str()
                .ok()
                .is_some_and(|name| idle().is_some_and(|mut r| r.hooks.remove(name).is_some()))
    })
}

struct Batch(BTreeMap<String, Hook>);

impl Batch {
    fn begin() -> Option<Self> {
        let mut registry = idle()?;
        if registry.hooks.is_empty() {
            return None;
        }
        let hooks = registry.hooks.clone();
        registry.owner = Some(std::thread::current().id());
        Some(Self(hooks))
    }
}

impl Drop for Batch {
    fn drop(&mut self) {
        REGISTRY.lock().unwrap_or_else(|e| e.into_inner()).owner = None;
        IDLE.notify_all();
    }
}

pub(crate) fn registered() -> bool {
    !REGISTRY
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .hooks
        .is_empty()
}

fn read<T: Default + Clone>(
    context: ContextPtr,
    callback: Read<T>,
    limit: usize,
) -> Option<Vec<T>> {
    // SAFETY: `Batch` holds the registry idle lock so `callback` and `context`
    // cannot be unregistered until this call returns; null/0 queries length.
    let n = usize::try_from(unsafe { callback(context.0, std::ptr::null_mut(), 0) }).ok()?;
    if n > limit {
        return None;
    }
    let mut values = vec![T::default(); n];
    // SAFETY: `values` has `n` writable elements and `callback`/`context` stay
    // live under `Batch`.
    (n == 0 || unsafe { callback(context.0, values.as_mut_ptr(), n) } == n as isize)
        .then_some(values)
}

impl Hook {
    fn timer_phases(&self) -> Option<Vec<TimerPhase>> {
        match self.timers {
            Some(f) => read(self.context, f, 65_536),
            None => Some(Vec::new()),
        }
    }
}

pub(crate) fn capture() -> Option<Vec<NodeState>> {
    let batch = Batch::begin()?;
    batch
        .0
        .iter()
        .map(|(node, h)| {
            let data = read(h.context, h.capture, 64 << 20)?;
            let mut blob = vec![0; ANCHOR_BLOB_HEADER_SIZE];
            AnchorBlob::write_header(h.shape, &mut BoundedSink::new(&mut blob)).ok()?;
            blob.extend(data);
            Some(NodeState {
                node: node.clone(),
                blob,
                timers: h.timer_phases()?,
            })
        })
        .collect()
}

#[cfg(test)]
pub(crate) fn restore(states: &[NodeState]) -> Result<(), crate::replay::flashback::ResumeRefusal> {
    restore_with(states, str::to_owned)
}

pub(crate) fn restore_with(
    states: &[NodeState],
    normalize: impl Fn(&str) -> String,
) -> Result<(), crate::replay::flashback::ResumeRefusal> {
    use crate::replay::flashback::ResumeRefusal::{RestoreFailed, ShapeDrift, TimerPhaseDrift};
    use cerulion_core::state_restore::classify_shape;
    let batch = Batch::begin().ok_or_else(|| ShapeDrift("no registered nodes".into()))?;
    let mut normalized_hooks = BTreeMap::new();
    for (raw_node, hook) in &batch.0 {
        let canon = normalize(raw_node);
        if normalized_hooks.insert(canon.clone(), *hook).is_some() {
            return Err(ShapeDrift(format!(
                "duplicate normalized state hook node {canon}"
            )));
        }
    }
    if normalized_hooks.len() != states.len()
        || !states.iter().map(|s| &s.node).eq(normalized_hooks.keys())
    {
        return Err(ShapeDrift("registered nodes differ from the anchor".into()));
    }
    let mut decoded = Vec::with_capacity(states.len());
    for state in states {
        let h = &normalized_hooks[&state.node];
        let a =
            AnchorBlob::decode(&state.node, &state.blob).map_err(|e| ShapeDrift(e.to_string()))?;
        if !a.framework.is_empty() {
            return Err(ShapeDrift(state.node.clone()));
        }
        classify_shape(&state.node, a.state_shape, h.shape)
            .map_err(|e| ShapeDrift(e.to_string()))?;
        decoded.push((state, h, a.payload));
    }
    for (state, h, bytes) in &decoded {
        // SAFETY: `Batch` keeps `h.restore` and `h.context` live; `bytes` and
        // `state.timers` are valid slices for the duration of the call.
        if !unsafe {
            (h.restore)(
                h.context.0,
                bytes.as_ptr(),
                bytes.len(),
                state.timers.as_ptr(),
                state.timers.len(),
            )
        } {
            return Err(RestoreFailed(state.node.clone()));
        }
    }
    for (s, h, _) in decoded {
        if h.timer_phases().as_deref() != Some(s.timers.as_slice()) {
            return Err(TimerPhaseDrift(s.node.clone()));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    //! Every lib test that registers a hook is `#[serial(state_hooks)]`: the
    //! registry is process-global, so a parallel capture would call another
    //! test's hook.
    use super::*;
    use serial_test::serial;
    use std::ffi::CString;
    use std::sync::{Arc, Barrier};

    /// Unregisters on unwind, so a failed assertion cannot leave the registry
    /// pointing at a context on a dead stack frame.
    struct UnregisterOnDrop<'a>(&'a CStr);

    impl Drop for UnregisterOnDrop<'_> {
        fn drop(&mut self) {
            // SAFETY: the name is a live C string.
            unsafe { cerulion_rmw_unregister_state_hooks(self.0.as_ptr()) };
        }
    }

    unsafe extern "C" fn ok_capture(_: *mut c_void, out: *mut u8, cap: usize) -> isize {
        if !out.is_null() && cap >= 1 {
            *out = 7;
        }
        1
    }

    unsafe extern "C" fn ok_restore(
        _: *mut c_void,
        _: *const u8,
        _: usize,
        _: *const TimerPhase,
        _: usize,
    ) -> bool {
        true
    }

    unsafe extern "C" fn fail_restore(
        _: *mut c_void,
        _: *const u8,
        _: usize,
        _: *const TimerPhase,
        _: usize,
    ) -> bool {
        false
    }

    #[test]
    #[serial(state_hooks)]
    fn registration_rejects_invalid_inputs_and_duplicates() {
        let valid_name = CString::new("/state_hooks_unit_valid").unwrap();
        let bad_name = CString::new("relative_name").unwrap();
        let short_name = CString::new("/").unwrap();
        let mut table = StateHooks {
            version: 1,
            shape: 42,
            context: std::ptr::null_mut(),
            capture: Some(ok_capture),
            restore: Some(ok_restore),
            timers: None,
        };
        // SAFETY: exercising null, version, callback, and duplicate validation on local CStrings.
        unsafe {
            assert!(!cerulion_rmw_register_state_hooks(std::ptr::null(), &table));
            assert!(!cerulion_rmw_register_state_hooks(
                valid_name.as_ptr(),
                std::ptr::null()
            ));
            assert!(!cerulion_rmw_register_state_hooks(
                bad_name.as_ptr(),
                &table
            ));
            assert!(!cerulion_rmw_register_state_hooks(
                short_name.as_ptr(),
                &table
            ));
            for bad_version in [0, 2] {
                table.version = bad_version;
                assert!(!cerulion_rmw_register_state_hooks(
                    valid_name.as_ptr(),
                    &table
                ));
            }
            table.version = 1;
            table.capture = None;
            assert!(!cerulion_rmw_register_state_hooks(
                valid_name.as_ptr(),
                &table
            ));
            table.capture = Some(ok_capture);
            table.restore = None;
            assert!(!cerulion_rmw_register_state_hooks(
                valid_name.as_ptr(),
                &table
            ));
            table.restore = Some(ok_restore);
            assert!(cerulion_rmw_register_state_hooks(
                valid_name.as_ptr(),
                &table
            ));
            assert!(!cerulion_rmw_register_state_hooks(
                valid_name.as_ptr(),
                &table
            ));
            assert!(!cerulion_rmw_unregister_state_hooks(std::ptr::null()));
            assert!(cerulion_rmw_unregister_state_hooks(valid_name.as_ptr()));
            assert!(!cerulion_rmw_unregister_state_hooks(valid_name.as_ptr()));
        }
    }

    #[test]
    #[serial(state_hooks)]
    fn restore_failure_returns_restore_failed_and_concurrent_unregister_waits_for_capture() {
        struct BlockCtx {
            entered: Arc<Barrier>,
            release: Arc<Barrier>,
            node: CString,
            reentrant_unreg: bool,
        }

        unsafe extern "C" fn blocking_capture(ctx: *mut c_void, out: *mut u8, cap: usize) -> isize {
            let ctx = &mut *(ctx as *mut BlockCtx);
            if out.is_null() {
                ctx.reentrant_unreg = cerulion_rmw_unregister_state_hooks(ctx.node.as_ptr());
                ctx.entered.wait();
                ctx.release.wait();
            } else if cap >= 1 {
                *out = 9;
            }
            1
        }

        let name = CString::new("/state_hooks_unit_sync").unwrap();
        let entered = Arc::new(Barrier::new(2));
        let release = Arc::new(Barrier::new(2));
        let mut ctx = BlockCtx {
            entered: Arc::clone(&entered),
            release: Arc::clone(&release),
            node: name.clone(),
            reentrant_unreg: true,
        };
        let table = StateHooks {
            version: 1,
            shape: 99,
            context: std::ptr::from_mut(&mut ctx).cast(),
            capture: Some(blocking_capture),
            restore: Some(fail_restore),
            timers: None,
        };
        let _unregister = UnregisterOnDrop(&name);
        // SAFETY: `ctx` outlives the registration until unregister returns true below.
        unsafe {
            assert!(cerulion_rmw_register_state_hooks(name.as_ptr(), &table));
        }
        let unreg_name = name.clone();
        let entered_peer = Arc::clone(&entered);
        let release_peer = Arc::clone(&release);
        let peer = std::thread::spawn(move || {
            entered_peer.wait();
            let unreg_done = Arc::new(std::sync::atomic::AtomicBool::new(false));
            let unreg_done_ref = Arc::clone(&unreg_done);
            let inner = std::thread::spawn(move || {
                // SAFETY: `unreg_name` is a valid CString owned by this thread.
                let ok = unsafe { cerulion_rmw_unregister_state_hooks(unreg_name.as_ptr()) };
                unreg_done_ref.store(ok, std::sync::atomic::Ordering::Release);
            });
            std::thread::sleep(std::time::Duration::from_millis(20));
            assert!(
                !unreg_done.load(std::sync::atomic::Ordering::Acquire),
                "unregister must wait for active capture to finish"
            );
            release_peer.wait();
            inner.join().unwrap();
            assert!(unreg_done.load(std::sync::atomic::Ordering::Acquire));
        });
        let captured = capture().expect("capture succeeds while unregister waits");
        peer.join().unwrap();
        assert!(
            !ctx.reentrant_unreg,
            "re-entrant unregister must return false"
        );

        // Re-register with failing restore callback and confirm RestoreFailed.
        // SAFETY: `table` points to live functions and context for the duration of this test.
        unsafe {
            assert!(cerulion_rmw_register_state_hooks(name.as_ptr(), &table));
        }
        let state = captured
            .into_iter()
            .find(|s| s.node == "/state_hooks_unit_sync")
            .unwrap();
        assert_eq!(
            restore(&[state]),
            Err(crate::replay::flashback::ResumeRefusal::RestoreFailed(
                "/state_hooks_unit_sync".into()
            ))
        );
        // SAFETY: unregistering our test hook before dropping `ctx`.
        unsafe {
            assert!(cerulion_rmw_unregister_state_hooks(name.as_ptr()));
        }
    }
}
