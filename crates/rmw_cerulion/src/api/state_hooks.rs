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
struct Hook {
    shape: u64,
    context: usize,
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
                context: h.context as usize,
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

fn read<T: Default + Clone>(context: usize, callback: Read<T>, limit: usize) -> Option<Vec<T>> {
    let ctx = context as *mut c_void;
    let n = usize::try_from(unsafe { callback(ctx, std::ptr::null_mut(), 0) }).ok()?;
    if n > limit {
        return None;
    }
    let mut values = vec![T::default(); n];
    (n == 0 || unsafe { callback(ctx, values.as_mut_ptr(), n) } == n as isize).then_some(values)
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

pub(crate) fn restore(states: &[NodeState]) -> Result<(), crate::replay::flashback::ResumeRefusal> {
    use crate::replay::flashback::ResumeRefusal::{RestoreFailed, ShapeDrift, TimerPhaseDrift};
    use cerulion_core::state_restore::classify_shape;
    let batch = Batch::begin().ok_or_else(|| ShapeDrift("no registered nodes".into()))?;
    if batch.0.len() != states.len() || !states.iter().map(|s| &s.node).eq(batch.0.keys()) {
        return Err(ShapeDrift("registered nodes differ from the anchor".into()));
    }
    let mut decoded = Vec::with_capacity(states.len());
    for state in states {
        let h = &batch.0[&state.node];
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
        if !unsafe {
            (h.restore)(
                h.context as *mut c_void,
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
