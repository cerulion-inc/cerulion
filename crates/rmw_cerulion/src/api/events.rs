// SPDX-License-Identifier: AGPL-3.0-only
//! Truthful ROS 2 RMW connection (matched/unmatched) events.
//!
//! Only events whose counts Cerulion can observe truthfully are reported as
//! supported: `RMW_EVENT_PUBLICATION_MATCHED` and
//! `RMW_EVENT_SUBSCRIPTION_MATCHED` on Iron+ headers
//! (`cfg(cerulion_has_matched_events)`). Every other event type returns
//! `RMW_RET_UNSUPPORTED` with an rcutils error string naming that event type.
//!
//! Matched counts are read from the existing iceoryx2 data service
//! (`connected_subscribers()` for publishers; `topic_publisher_count()` for
//! subscriptions), adding zero per-endpoint metadata services and zero work on
//! `rmw_publish` / `rmw_take`. A single lazy background monitor thread wakes
//! wait sets (via per-event `Doorbell` fds) and invokes registered
//! `rmw_event_set_callback` callbacks whenever a matched count changes, and
//! runs bounded dead-node cleanup at 4 Hz so SIGKILLed peers are observed
//! promptly.

#[cfg(cerulion_has_matched_events)]
use std::sync::atomic::AtomicBool;
#[cfg(any(cerulion_has_matched_events, cerulion_has_event_callback))]
use std::sync::atomic::{AtomicUsize, Ordering};
#[cfg(cerulion_has_matched_events)]
use std::sync::{Arc, Weak};
#[cfg(any(cerulion_has_matched_events, cerulion_has_event_callback))]
use std::sync::{Condvar, Mutex, OnceLock};
#[cfg(any(cerulion_has_matched_events, cerulion_has_event_callback))]
use std::time::Duration;
#[cfg(cerulion_has_matched_events)]
use std::time::Instant;

#[cfg(any(cerulion_has_matched_events, cerulion_has_event_callback))]
use cerulion_core::wake::Doorbell;
#[cfg(cerulion_has_event_callback)]
use cerulion_core::wake::FdWakeSet;

use crate::ffi::{self, rmw_ret_t, RMW_RET_INVALID_ARGUMENT, RMW_RET_OK, RMW_RET_UNSUPPORTED};
#[cfg(cerulion_has_matched_events)]
use crate::runtime::PublisherData;
#[cfg(any(cerulion_has_matched_events, cerulion_has_event_callback))]
use crate::runtime::{self, SubscriptionData};
#[cfg(cerulion_has_event_callback)]
use crate::runtime::{ClientData, ServiceData};

/// Cadence of the lazy matched-event monitor while at least one matched event
/// is live. Matches `runtime::PUMP_INTERVAL_MS`.
#[cfg(cerulion_has_matched_events)]
const MONITOR_TICK: Duration = Duration::from_millis(runtime::PUMP_INTERVAL_MS);

/// Cadence for bounded dead-node cleanup so SIGKILLed peers are reclaimed and
/// reflected in matched counts (4 Hz, matching core's liveliness sweep).
#[cfg(cerulion_has_matched_events)]
const DEAD_NODE_SWEEP_INTERVAL: Duration = Duration::from_millis(250);

/// Wall budget for one bounded dead-node cleanup pass on the monitor thread.
#[cfg(cerulion_has_matched_events)]
const DEAD_NODE_SWEEP_BUDGET: Duration = Duration::from_millis(50);

/// Pure state machine tracking matched-event counts and unread deltas.
#[cfg(any(test, cerulion_has_matched_events))]
#[derive(Debug, Default, PartialEq, Eq)]
pub(crate) struct MatchedTracker {
    current_count: usize,
    total_count: usize,
    last_taken_current: usize,
    last_taken_total: usize,
    unread_changes: usize,
    unnotified_changes: usize,
}

/// Snapshot returned by [`MatchedTracker::take`], mirroring
/// `rmw_matched_status_t`.
#[cfg(any(test, cerulion_has_matched_events))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct MatchedStatus {
    pub total_count: usize,
    pub total_count_change: usize,
    pub current_count: usize,
    pub current_count_change: i32,
}

#[cfg(any(test, cerulion_has_matched_events))]
impl MatchedTracker {
    /// Record a freshly probed live matched count. Returns `1` if the count
    /// changed (creating a new unread event), or `0` if unchanged.
    pub(crate) fn observe(&mut self, live_count: usize) -> usize {
        if live_count == self.current_count {
            return 0;
        }
        if live_count > self.current_count {
            let joined = live_count - self.current_count;
            self.total_count = self.total_count.saturating_add(joined);
        }
        self.current_count = live_count;
        self.unread_changes = self.unread_changes.saturating_add(1);
        self.unnotified_changes = self.unnotified_changes.saturating_add(1);
        1
    }

    pub(crate) fn is_ready(&self) -> bool {
        self.unread_changes > 0
    }

    pub(crate) fn take(&mut self) -> Option<MatchedStatus> {
        if self.unread_changes == 0 {
            return None;
        }
        let total_count_change = self.total_count.saturating_sub(self.last_taken_total);
        let delta = self.current_count as i128 - self.last_taken_current as i128;
        let current_count_change = delta.clamp(i32::MIN as i128, i32::MAX as i128) as i32;
        self.last_taken_total = self.total_count;
        self.last_taken_current = self.current_count;
        self.unread_changes = 0;
        self.unnotified_changes = 0;
        Some(MatchedStatus {
            total_count: self.total_count,
            total_count_change,
            current_count: self.current_count,
            current_count_change,
        })
    }

    #[cfg(any(test, cerulion_has_event_callback))]
    pub(crate) fn take_unnotified(&mut self) -> usize {
        let n = self.unnotified_changes;
        self.unnotified_changes = 0;
        n
    }
}

/// Static rcutils error string naming an unsupported `rmw_event_type_t`.
fn unsupported_event_error_cstr(event_type: ffi::rmw_event_type_t) -> &'static std::ffi::CStr {
    match event_type {
        ffi::RMW_EVENT_LIVELINESS_CHANGED => {
            c"rmw_cerulion does not support the RMW_EVENT_LIVELINESS_CHANGED event"
        }
        ffi::RMW_EVENT_REQUESTED_DEADLINE_MISSED => {
            c"rmw_cerulion does not support the RMW_EVENT_REQUESTED_DEADLINE_MISSED event"
        }
        ffi::RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE => {
            c"rmw_cerulion does not support the RMW_EVENT_REQUESTED_QOS_INCOMPATIBLE event"
        }
        #[cfg(cerulion_has_message_lost_event)]
        ffi::RMW_EVENT_MESSAGE_LOST => {
            c"rmw_cerulion does not support the RMW_EVENT_MESSAGE_LOST subscription event"
        }
        #[cfg(cerulion_has_matched_events)]
        ffi::RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE => {
            c"rmw_cerulion does not support the RMW_EVENT_SUBSCRIPTION_INCOMPATIBLE_TYPE event"
        }
        #[cfg(cerulion_has_matched_events)]
        ffi::RMW_EVENT_SUBSCRIPTION_MATCHED => {
            c"rmw_cerulion does not support RMW_EVENT_SUBSCRIPTION_MATCHED on a publisher"
        }
        ffi::RMW_EVENT_LIVELINESS_LOST => {
            c"rmw_cerulion does not support the RMW_EVENT_LIVELINESS_LOST event"
        }
        ffi::RMW_EVENT_OFFERED_DEADLINE_MISSED => {
            c"rmw_cerulion does not support the RMW_EVENT_OFFERED_DEADLINE_MISSED event"
        }
        ffi::RMW_EVENT_OFFERED_QOS_INCOMPATIBLE => {
            c"rmw_cerulion does not support the RMW_EVENT_OFFERED_QOS_INCOMPATIBLE event"
        }
        #[cfg(cerulion_has_matched_events)]
        ffi::RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE => {
            c"rmw_cerulion does not support the RMW_EVENT_PUBLISHER_INCOMPATIBLE_TYPE event"
        }
        #[cfg(cerulion_has_matched_events)]
        ffi::RMW_EVENT_PUBLICATION_MATCHED => {
            c"rmw_cerulion does not support RMW_EVENT_PUBLICATION_MATCHED on a subscription"
        }
        ffi::RMW_EVENT_INVALID => c"rmw_cerulion does not support RMW_EVENT_INVALID",
        _ => c"rmw_cerulion does not support the requested rmw_event_type_t",
    }
}

#[cfg(cerulion_has_matched_events)]
#[derive(Clone)]
enum MatchedKind {
    /// Publisher matched event. Stores the raw address of `PublisherData` as a
    /// lookup key into `Runtime::publishers` so we never dereference a
    /// destroyed publisher even if a caller tears down entities out of order.
    Publication { pub_ptr: usize },
    /// Subscription matched event. Queries `TransportManager::topic_publisher_count`
    /// directly by topic name.
    Subscription { topic: String },
}

#[cfg(cerulion_has_event_callback)]
#[derive(Clone, Copy)]
struct RegisteredCallback {
    callback: unsafe extern "C" fn(*const std::os::raw::c_void, usize),
    user_data: usize,
}

#[cfg(cerulion_has_matched_events)]
#[derive(Default)]
struct MatchedEventInner {
    tracker: MatchedTracker,
    #[cfg(cerulion_has_event_callback)]
    callback: Option<RegisteredCallback>,
}

#[cfg(cerulion_has_matched_events)]
pub(crate) struct EventData {
    kind: MatchedKind,
    state: Mutex<MatchedEventInner>,
    doorbell: Option<Doorbell>,
    finalized: AtomicBool,
}

#[cfg(cerulion_has_matched_events)]
impl EventData {
    fn new(kind: MatchedKind) -> Arc<Self> {
        Arc::new(Self {
            kind,
            state: Mutex::new(MatchedEventInner::default()),
            doorbell: Doorbell::new().ok(),
            finalized: AtomicBool::new(false),
        })
    }

    fn probe_live_count(&self) -> Option<usize> {
        let rt = runtime::runtime().ok()?;
        match &self.kind {
            MatchedKind::Publication { pub_ptr } => {
                let publishers = rt.publishers.lock().unwrap_or_else(|e| e.into_inner());
                let entry = publishers
                    .iter()
                    .find(|p| p.as_ptr() as usize == *pub_ptr)?;
                // SAFETY: `entry` is registered in `rt.publishers` and we hold
                // the `rt.publishers` lock, which `rmw_destroy_publisher`
                // acquires to unregister before freeing `PublisherData` (the
                // same invariant as `runtime::pump_publisher_events`).
                let data = unsafe { &*entry.as_ptr() };
                let inner = runtime::lock_unpoisoned(&data.inner)?;
                Some(inner.publisher.connected_subscribers().unwrap_or(0))
            }
            MatchedKind::Subscription { topic } => Some(rt.transport.topic_publisher_count(topic)),
        }
    }

    /// Probe the live matched count, update tracker state, ring the wait-set
    /// doorbell if a change occurred, and invoke any registered callback
    /// outside the state lock.
    fn refresh(&self) -> bool {
        if self.finalized.load(Ordering::Acquire) {
            return false;
        }
        let live = self.probe_live_count();

        #[cfg(cerulion_has_event_callback)]
        let mut to_notify: Option<(RegisteredCallback, usize)> = None;

        let (changed, ready) = {
            let mut inner = self.state.lock().unwrap_or_else(|e| e.into_inner());
            let changed = if let Some(count) = live {
                inner.tracker.observe(count) > 0
            } else {
                false
            };
            #[cfg(cerulion_has_event_callback)]
            if !self.finalized.load(Ordering::Acquire) {
                if let Some(cb) = inner.callback {
                    let n = inner.tracker.take_unnotified();
                    if n > 0 {
                        to_notify = Some((cb, n));
                    }
                }
            }
            (changed, inner.tracker.is_ready())
        };

        if changed {
            if let Some(d) = &self.doorbell {
                d.ring();
            }
        }

        #[cfg(cerulion_has_event_callback)]
        if let Some((cb, n)) = to_notify {
            if !self.finalized.load(Ordering::Acquire) {
                // SAFETY: `cb.callback` and `cb.user_data` were supplied by the
                // caller of `rmw_event_set_callback` and remain valid until
                // cleared or `rmw_event_fini`. Invoked outside `self.state` so
                // re-entrant `rmw_take_event` / `rmw_event_set_callback` cannot
                // deadlock.
                unsafe {
                    (cb.callback)(cb.user_data as *const std::os::raw::c_void, n);
                }
            }
        }

        ready
    }
}

#[cfg(cerulion_has_matched_events)]
struct MatchedMonitor {
    events: Mutex<Vec<Weak<EventData>>>,
    wake: Condvar,
}

#[cfg(cerulion_has_matched_events)]
static MATCHED_MONITOR: OnceLock<MatchedMonitor> = OnceLock::new();

#[cfg(cerulion_has_matched_events)]
fn monitor() -> &'static MatchedMonitor {
    MATCHED_MONITOR.get_or_init(|| {
        let mon = MatchedMonitor {
            events: Mutex::new(Vec::new()),
            wake: Condvar::new(),
        };
        let _ = std::thread::Builder::new()
            .name("rmw-matched-ev".to_string())
            .spawn(monitor_loop);
        mon
    })
}

#[cfg(cerulion_has_matched_events)]
fn register_event(ev: &Arc<EventData>) {
    let mon = monitor();
    let mut list = mon.events.lock().unwrap_or_else(|e| e.into_inner());
    list.push(Arc::downgrade(ev));
    mon.wake.notify_all();
}

#[cfg(cerulion_has_matched_events)]
fn unregister_event(ev: &Arc<EventData>) {
    if let Some(mon) = MATCHED_MONITOR.get() {
        let mut list = mon.events.lock().unwrap_or_else(|e| e.into_inner());
        let ptr = Arc::as_ptr(ev);
        list.retain(|w| w.as_ptr() != ptr && w.strong_count() > 0);
    }
}

#[cfg(cerulion_has_matched_events)]
fn monitor_loop() {
    let mut last_sweep = Instant::now()
        .checked_sub(DEAD_NODE_SWEEP_INTERVAL)
        .unwrap_or_else(Instant::now);

    loop {
        let mon = MATCHED_MONITOR.get().expect("monitor initialized");
        let snapshot: Vec<Arc<EventData>> = {
            let mut list = mon.events.lock().unwrap_or_else(|e| e.into_inner());
            list.retain(|w| w.strong_count() > 0);
            while list.is_empty() {
                list = mon.wake.wait(list).unwrap_or_else(|e| e.into_inner());
                list.retain(|w| w.strong_count() > 0);
            }
            list.iter().filter_map(Weak::upgrade).collect()
        };

        if last_sweep.elapsed() >= DEAD_NODE_SWEEP_INTERVAL {
            if let Ok(rt) = runtime::runtime() {
                let _ = cerulion_core::transport::dead_node_sweep::cleanup_dead_nodes_bounded(
                    &rt.transport.iox_config(),
                    DEAD_NODE_SWEEP_BUDGET,
                );
            }
            last_sweep = Instant::now();
        }

        for ev in &snapshot {
            let _ = ev.refresh();
        }

        let list = mon.events.lock().unwrap_or_else(|e| e.into_inner());
        if !list.is_empty() {
            let _ = mon.wake.wait_timeout(list, MONITOR_TICK);
        }
    }
}

/// Extract the `EventData` reference from a raw `rmw_events_t` entry (which in
/// ROS 2 `rcl` is a `*mut ffi::rmw_event_t`, NOT `rmw_event_t.data`).
///
/// # Safety
/// `handle` must be null or a valid `*const ffi::rmw_event_t` initialized by
/// `rmw_publisher_event_init` or `rmw_subscription_event_init`.
#[cfg(cerulion_has_matched_events)]
unsafe fn event_data_from_wait_handle<'a>(
    handle: *mut std::os::raw::c_void,
) -> Option<&'a EventData> {
    if handle.is_null() {
        return None;
    }
    // SAFETY: Caller guarantees `handle` is a valid `rmw_event_t` pointer.
    let ev = unsafe { &*(handle as *const ffi::rmw_event_t) };
    if !ffi::is_our_identifier(ev.implementation_identifier) || ev.data.is_null() {
        return None;
    }
    // SAFETY: `ev.data` was produced by `Arc::into_raw` in
    // `publisher_event_init` / `subscription_event_init` and stays valid until
    // `rmw_event_fini`.
    Some(unsafe { &*(ev.data as *const EventData) })
}

/// Poll fd for an event handle in `rmw_wait` (`None` when unsupported or no
/// doorbell).
///
/// # Safety
/// Same contract as `rmw_wait`.
pub(crate) unsafe fn event_doorbell_fd(
    handle: *mut std::os::raw::c_void,
) -> Option<std::os::fd::RawFd> {
    #[cfg(cerulion_has_matched_events)]
    {
        // SAFETY: Forwarded from `rmw_wait` contract.
        let data = unsafe { event_data_from_wait_handle(handle)? };
        data.doorbell.as_ref().map(Doorbell::poll_fd)
    }
    #[cfg(not(cerulion_has_matched_events))]
    {
        let _ = handle;
        None
    }
}

/// Drain an event handle's doorbell byte.
///
/// # Safety
/// Same contract as `rmw_wait`.
pub(crate) unsafe fn drain_event_doorbell(handle: *mut std::os::raw::c_void) {
    #[cfg(cerulion_has_matched_events)]
    {
        // SAFETY: Forwarded from `rmw_wait` contract.
        if let Some(data) = unsafe { event_data_from_wait_handle(handle) } {
            if let Some(d) = &data.doorbell {
                d.drain();
            }
        }
    }
    #[cfg(not(cerulion_has_matched_events))]
    {
        let _ = handle;
    }
}

/// Refresh and probe readiness of one event handle in `rmw_wait`.
///
/// # Safety
/// Same contract as `rmw_wait`.
pub(crate) unsafe fn probe_event_ready(handle: *mut std::os::raw::c_void) -> bool {
    #[cfg(cerulion_has_matched_events)]
    {
        // SAFETY: Forwarded from `rmw_wait` contract.
        match unsafe { event_data_from_wait_handle(handle) } {
            Some(data) => data.refresh(),
            None => false,
        }
    }
    #[cfg(not(cerulion_has_matched_events))]
    {
        let _ = handle;
        false
    }
}

pub(crate) fn event_type_is_supported(event_type: ffi::rmw_event_type_t) -> bool {
    #[cfg(cerulion_has_matched_events)]
    {
        event_type == ffi::RMW_EVENT_PUBLICATION_MATCHED
            || event_type == ffi::RMW_EVENT_SUBSCRIPTION_MATCHED
    }
    #[cfg(not(cerulion_has_matched_events))]
    {
        let _ = event_type;
        false
    }
}

/// # Safety
/// rmw ABI contract for `rmw_publisher_event_init`.
pub(crate) unsafe fn publisher_event_init(
    rmw_event: *mut ffi::rmw_event_t,
    publisher: *const ffi::rmw_publisher_t,
    event_type: ffi::rmw_event_type_t,
) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if rmw_event.is_null() || publisher.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        // SAFETY: `publisher` is non-null per the check above and valid per rmw
        // ABI contract.
        let pub_ref = unsafe { &*publisher };
        if !ffi::is_our_identifier(pub_ref.implementation_identifier) {
            return ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
        }
        if pub_ref.data.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        #[cfg(cerulion_has_matched_events)]
        if event_type == ffi::RMW_EVENT_PUBLICATION_MATCHED {
            // SAFETY: `pub_ref.data` is a live `PublisherData` created by
            // `rmw_create_publisher`.
            let pub_ptr = pub_ref.data as *const PublisherData as usize;
            let ev_data = EventData::new(MatchedKind::Publication { pub_ptr });
            // Observe any already-present subscribers immediately so a late-
            // starting publisher sees them without waiting for the first tick.
            let _ = ev_data.refresh();
            register_event(&ev_data);
            // SAFETY: `rmw_event` is non-null and writable per rmw ABI contract.
            unsafe {
                (*rmw_event).implementation_identifier = ffi::implementation_identifier_ptr();
                (*rmw_event).data = Arc::into_raw(ev_data) as *mut std::os::raw::c_void;
                (*rmw_event).event_type = event_type;
            }
            return RMW_RET_OK;
        }
        let _ = ffi::rcutils_set_error_state_cstr(unsupported_event_error_cstr(event_type));
        RMW_RET_UNSUPPORTED
    })
}

/// # Safety
/// rmw ABI contract for `rmw_subscription_event_init`.
pub(crate) unsafe fn subscription_event_init(
    rmw_event: *mut ffi::rmw_event_t,
    subscription: *const ffi::rmw_subscription_t,
    event_type: ffi::rmw_event_type_t,
) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if rmw_event.is_null() || subscription.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        // SAFETY: `subscription` is non-null per the check above and valid per
        // rmw ABI contract.
        let sub_ref = unsafe { &*subscription };
        if !ffi::is_our_identifier(sub_ref.implementation_identifier) {
            return ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
        }
        if sub_ref.data.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        #[cfg(cerulion_has_matched_events)]
        if event_type == ffi::RMW_EVENT_SUBSCRIPTION_MATCHED {
            // SAFETY: `sub_ref.data` is a live `SubscriptionData` created by
            // `rmw_create_subscription`.
            let sub_data = unsafe { &*(sub_ref.data as *const SubscriptionData) };
            let ev_data = EventData::new(MatchedKind::Subscription {
                topic: sub_data.topic.clone(),
            });
            // Observe any already-present publishers immediately.
            let _ = ev_data.refresh();
            register_event(&ev_data);
            // SAFETY: `rmw_event` is non-null and writable per rmw ABI contract.
            unsafe {
                (*rmw_event).implementation_identifier = ffi::implementation_identifier_ptr();
                (*rmw_event).data = Arc::into_raw(ev_data) as *mut std::os::raw::c_void;
                (*rmw_event).event_type = event_type;
            }
            return RMW_RET_OK;
        }
        let _ = ffi::rcutils_set_error_state_cstr(unsupported_event_error_cstr(event_type));
        RMW_RET_UNSUPPORTED
    })
}

/// # Safety
/// rmw ABI contract for `rmw_take_event`.
pub(crate) unsafe fn take_event(
    event_handle: *const ffi::rmw_event_t,
    event_info: *mut std::os::raw::c_void,
    taken: *mut bool,
) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if !taken.is_null() {
            // SAFETY: `taken` is non-null and writable per rmw ABI contract.
            unsafe {
                *taken = false;
            }
        }
        if event_handle.is_null() || event_info.is_null() || taken.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        // SAFETY: `event_handle` is non-null per the check above.
        let ev = unsafe { &*event_handle };
        if !ffi::is_our_identifier(ev.implementation_identifier) {
            return ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
        }
        #[cfg(cerulion_has_matched_events)]
        if ev.event_type == ffi::RMW_EVENT_PUBLICATION_MATCHED
            || ev.event_type == ffi::RMW_EVENT_SUBSCRIPTION_MATCHED
        {
            if ev.data.is_null() {
                return RMW_RET_INVALID_ARGUMENT;
            }
            // SAFETY: `ev.data` was produced by `Arc::into_raw` in
            // `publisher_event_init` / `subscription_event_init` and stays
            // valid until `rmw_event_fini`.
            let data = unsafe { &*(ev.data as *const EventData) };
            // Refresh before taking so direct `rmw_take_event` callers see
            // changes even without waiting for a monitor tick.
            let _ = data.refresh();
            let status = {
                let mut inner = data.state.lock().unwrap_or_else(|e| e.into_inner());
                inner.tracker.take()
            };
            if let Some(d) = &data.doorbell {
                d.drain();
            }
            if let Some(s) = status {
                // SAFETY: Per rmw ABI contract, `event_info` points to an
                // `rmw_matched_status_t` for matched events and `taken` is
                // non-null.
                unsafe {
                    let out = &mut *(event_info as *mut ffi::rmw_matched_status_t);
                    out.total_count = s.total_count;
                    out.total_count_change = s.total_count_change;
                    out.current_count = s.current_count;
                    out.current_count_change = s.current_count_change;
                    *taken = true;
                }
            }
            return RMW_RET_OK;
        }
        let _ = ffi::rcutils_set_error_state_cstr(unsupported_event_error_cstr(ev.event_type));
        RMW_RET_UNSUPPORTED
    })
}

/// # Safety
/// rmw ABI contract for `rmw_event_fini`.
pub(crate) unsafe fn event_fini(rmw_event: *mut ffi::rmw_event_t) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if rmw_event.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        #[cfg(cerulion_has_matched_events)]
        {
            // SAFETY: `rmw_event` is non-null per the check above.
            let ev = unsafe { &mut *rmw_event };
            if ffi::is_our_identifier(ev.implementation_identifier) && !ev.data.is_null() {
                let raw = ev.data as *const EventData;
                ev.data = std::ptr::null_mut();
                // SAFETY: `raw` was created by `Arc::into_raw` in
                // `publisher_event_init` / `subscription_event_init` and is
                // reclaimed exactly once here.
                let arc = unsafe { Arc::from_raw(raw) };
                arc.finalized.store(true, Ordering::Release);
                {
                    let mut inner = arc.state.lock().unwrap_or_else(|e| e.into_inner());
                    #[cfg(cerulion_has_event_callback)]
                    {
                        inner.callback = None;
                    }
                    let _ = &mut inner;
                }
                unregister_event(&arc);
                drop(arc);
            }
        }
        // SAFETY: `rmw_event` is non-null and writable per rmw ABI contract.
        unsafe {
            std::ptr::write_bytes(rmw_event, 0, 1);
        }
        RMW_RET_OK
    })
}

/// # Safety
/// rmw ABI contract for `rmw_event_set_callback`.
#[cfg(cerulion_has_event_callback)]
pub(crate) unsafe fn event_set_callback(
    event: *mut ffi::rmw_event_t,
    callback: ffi::rmw_event_callback_t,
    user_data: *const std::os::raw::c_void,
) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if event.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        // SAFETY: `event` is non-null per the check above.
        let ev = unsafe { &*event };
        if !ffi::is_our_identifier(ev.implementation_identifier) {
            return ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
        }
        #[cfg(cerulion_has_matched_events)]
        if (ev.event_type == ffi::RMW_EVENT_PUBLICATION_MATCHED
            || ev.event_type == ffi::RMW_EVENT_SUBSCRIPTION_MATCHED)
            && !ev.data.is_null()
        {
            // SAFETY: `ev.data` was produced by `Arc::into_raw` and stays valid
            // until `rmw_event_fini`.
            let data = unsafe { &*(ev.data as *const EventData) };
            let _ = data.refresh();
            let pending = {
                let mut inner = data.state.lock().unwrap_or_else(|e| e.into_inner());
                match callback {
                    Some(cb) => {
                        let reg = RegisteredCallback {
                            callback: cb,
                            user_data: user_data as usize,
                        };
                        inner.callback = Some(reg);
                        let n = inner.tracker.take_unnotified();
                        if n > 0 {
                            Some((reg, n))
                        } else {
                            None
                        }
                    }
                    None => {
                        inner.callback = None;
                        None
                    }
                }
            };
            if let Some((reg, n)) = pending {
                if !data.finalized.load(Ordering::Acquire) {
                    // SAFETY: Caller supplied `reg.callback` and `reg.user_data`
                    // under the rmw callback contract; invoked outside lock.
                    unsafe {
                        (reg.callback)(reg.user_data as *const std::os::raw::c_void, n);
                    }
                }
            }
            return RMW_RET_OK;
        }
        let _ = (callback, user_data);
        let _ = ffi::rcutils_set_error_state_cstr(unsupported_event_error_cstr(ev.event_type));
        RMW_RET_UNSUPPORTED
    })
}

// =====================================================================
// Entity event callbacks (Humble+ / Jazzy EventsExecutor support)
// =====================================================================

#[cfg(cerulion_has_event_callback)]
#[derive(Clone, Copy, PartialEq, Eq)]
enum EntityCallbackKind {
    Subscription,
    Service,
    Client,
}

#[cfg(cerulion_has_event_callback)]
#[derive(Clone, Copy)]
struct EntityCallbackEntry {
    /// Address of `SubscriptionData`, `ServiceData`, or `ClientData`.
    /// Removed under `EntityCallbackHub::entries` lock in `Drop` before any
    /// fields of the entity are dropped.
    data_ptr: usize,
    kind: EntityCallbackKind,
    callback: RegisteredCallback,
}

#[cfg(cerulion_has_event_callback)]
struct EntityCallbackHub {
    entries: Mutex<Vec<EntityCallbackEntry>>,
    wake_cv: Condvar,
    control: Option<Doorbell>,
}

#[cfg(cerulion_has_event_callback)]
static ENTITY_CALLBACK_HUB: OnceLock<EntityCallbackHub> = OnceLock::new();

#[cfg(cerulion_has_event_callback)]
static ACTIVE_ENTITY_CALLBACKS: AtomicUsize = AtomicUsize::new(0);

#[cfg(cerulion_has_event_callback)]
fn entity_callback_hub() -> &'static EntityCallbackHub {
    ENTITY_CALLBACK_HUB.get_or_init(|| {
        let hub = EntityCallbackHub {
            entries: Mutex::new(Vec::new()),
            wake_cv: Condvar::new(),
            control: Doorbell::new().ok(),
        };
        let _ = std::thread::Builder::new()
            .name("rmw-entity-cb".into())
            .spawn(entity_callback_loop);
        hub
    })
}

/// Inspect whether an active entity entry currently has pending data and
/// optionally drain its listener notification fd.
///
/// # Safety
/// Caller holds `EntityCallbackHub::entries` lock, so `Drop` on the owning
/// `SubscriptionData`/`ServiceData`/`ClientData` cannot finish while this runs.
#[cfg(cerulion_has_event_callback)]
unsafe fn entity_poll_and_drain(entry: EntityCallbackEntry, drain: bool) -> (Option<i32>, bool) {
    match entry.kind {
        EntityCallbackKind::Subscription => {
            // SAFETY: `entry.data_ptr` is a live `SubscriptionData` protected by
            // the `entries` lock and `SubscriptionData::drop`.
            let data = unsafe { &*(entry.data_ptr as *const SubscriptionData) };
            let Some(inner) = runtime::lock_unpoisoned(&data.inner) else {
                return (None, false);
            };
            let fd = inner.subscriber.event_listener_fd();
            if drain {
                let _ = inner.subscriber.drain_event_notifications();
            }
            (Some(fd), inner.subscriber.has_pending_sample())
        }
        EntityCallbackKind::Service => {
            // SAFETY: `entry.data_ptr` is a live `ServiceData` protected by the
            // `entries` lock and `ServiceData::drop`.
            let data = unsafe { &*(entry.data_ptr as *const ServiceData) };
            let Some(server) = runtime::lock_unpoisoned(&data.server) else {
                return (None, false);
            };
            let fd = server.request_subscriber().event_listener_fd();
            if drain {
                let _ = server.request_subscriber().drain_event_notifications();
            }
            (Some(fd), server.has_pending_request())
        }
        EntityCallbackKind::Client => {
            // SAFETY: `entry.data_ptr` is a live `ClientData` protected by the
            // `entries` lock and `ClientData::drop`.
            let data = unsafe { &*(entry.data_ptr as *const ClientData) };
            let Some(client) = runtime::lock_unpoisoned(&data.client) else {
                return (None, false);
            };
            let fd = client.reply_subscriber().event_listener_fd();
            if drain {
                let _ = client.reply_subscriber().drain_event_notifications();
            }
            (Some(fd), client.has_pending_response())
        }
    }
}

#[cfg(cerulion_has_event_callback)]
fn entity_callback_loop() {
    let mut fd_set = FdWakeSet::new();
    let tick = Duration::from_millis(runtime::PUMP_INTERVAL_MS);

    loop {
        let hub = ENTITY_CALLBACK_HUB
            .get()
            .expect("entity callback hub initialized");
        let mut to_invoke: Vec<RegisteredCallback> = Vec::new();
        {
            let mut entries = hub.entries.lock().unwrap_or_else(|e| e.into_inner());
            while entries.is_empty() {
                entries = hub.wake_cv.wait(entries).unwrap_or_else(|e| e.into_inner());
            }
            fd_set.clear();
            if let Some(ctrl) = &hub.control {
                ctrl.drain();
                fd_set.watch(ctrl.poll_fd());
            }
            for &entry in entries.iter() {
                // SAFETY: `entries` lock is held; see `entity_poll_and_drain`.
                let (fd_opt, _pending) = unsafe { entity_poll_and_drain(entry, false) };
                if let Some(fd) = fd_opt {
                    fd_set.watch(fd);
                }
            }
        }

        let _ = fd_set.wait(tick);

        {
            let entries = hub.entries.lock().unwrap_or_else(|e| e.into_inner());
            if let Some(ctrl) = &hub.control {
                ctrl.drain();
            }
            for &entry in entries.iter() {
                // SAFETY: `entries` lock is held; see `entity_poll_and_drain`.
                let (_fd_opt, pending) = unsafe { entity_poll_and_drain(entry, true) };
                if pending {
                    to_invoke.push(entry.callback);
                }
            }
        }

        for reg in to_invoke {
            // SAFETY: Caller supplied `reg.callback` and `reg.user_data` under
            // the rmw callback contract; invoked outside `entries` lock.
            unsafe {
                (reg.callback)(reg.user_data as *const std::os::raw::c_void, 1);
            }
        }
    }
}

/// Remove any registered entity callback for `data_ptr` before its fields are
/// dropped. Fast-paths to a single atomic load when no entity callbacks exist.
#[cfg(cerulion_has_event_callback)]
pub(crate) fn unregister_entity_callback(data_ptr: usize) {
    if ACTIVE_ENTITY_CALLBACKS.load(Ordering::Acquire) == 0 {
        return;
    }
    let Some(hub) = ENTITY_CALLBACK_HUB.get() else {
        return;
    };
    let mut entries = hub.entries.lock().unwrap_or_else(|e| e.into_inner());
    let before = entries.len();
    entries.retain(|e| e.data_ptr != data_ptr);
    let removed = before - entries.len();
    if removed > 0 {
        ACTIVE_ENTITY_CALLBACKS.fetch_sub(removed, Ordering::Release);
        if let Some(ctrl) = &hub.control {
            ctrl.ring();
        }
    }
}

#[cfg(cerulion_has_event_callback)]
fn set_entity_callback(
    data_ptr: usize,
    kind: EntityCallbackKind,
    callback: ffi::rmw_event_callback_t,
    user_data: *const std::os::raw::c_void,
) -> rmw_ret_t {
    if callback.is_none() {
        unregister_entity_callback(data_ptr);
        return RMW_RET_OK;
    }
    let cb = callback.expect("checked Some");
    let reg = RegisteredCallback {
        callback: cb,
        user_data: user_data as usize,
    };
    let entry = EntityCallbackEntry {
        data_ptr,
        kind,
        callback: reg,
    };
    let hub = entity_callback_hub();
    let deliver_now = {
        let mut entries = hub.entries.lock().unwrap_or_else(|e| e.into_inner());
        if let Some(existing) = entries.iter_mut().find(|e| e.data_ptr == data_ptr) {
            existing.callback = reg;
        } else {
            entries.push(entry);
            ACTIVE_ENTITY_CALLBACKS.fetch_add(1, Ordering::Release);
        }
        // SAFETY: `entries` lock is held and `data_ptr` is the live entity
        // passed to this FFI call.
        let (_fd_opt, pending) = unsafe { entity_poll_and_drain(entry, true) };
        hub.wake_cv.notify_one();
        if let Some(ctrl) = &hub.control {
            ctrl.ring();
        }
        pending
    };
    if deliver_now {
        // SAFETY: Caller supplied `reg.callback` and `reg.user_data` under the
        // rmw callback contract; invoked outside lock.
        unsafe {
            (reg.callback)(reg.user_data as *const std::os::raw::c_void, 1);
        }
    }
    RMW_RET_OK
}

/// # Safety
/// rmw ABI contract for `rmw_subscription_set_on_new_message_callback`.
#[cfg(cerulion_has_event_callback)]
pub(crate) unsafe fn subscription_set_on_new_message_callback(
    subscription: *mut ffi::rmw_subscription_t,
    callback: ffi::rmw_event_callback_t,
    user_data: *const std::os::raw::c_void,
) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if subscription.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        // SAFETY: `subscription` is non-null per the check above.
        let sub = unsafe { &*subscription };
        if !ffi::is_our_identifier(sub.implementation_identifier) {
            return ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
        }
        if sub.data.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        set_entity_callback(
            sub.data as usize,
            EntityCallbackKind::Subscription,
            callback,
            user_data,
        )
    })
}

/// # Safety
/// rmw ABI contract for `rmw_service_set_on_new_request_callback`.
#[cfg(cerulion_has_event_callback)]
pub(crate) unsafe fn service_set_on_new_request_callback(
    service: *mut ffi::rmw_service_t,
    callback: ffi::rmw_event_callback_t,
    user_data: *const std::os::raw::c_void,
) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if service.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        // SAFETY: `service` is non-null per the check above.
        let svc = unsafe { &*service };
        if !ffi::is_our_identifier(svc.implementation_identifier) {
            return ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
        }
        if svc.data.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        set_entity_callback(
            svc.data as usize,
            EntityCallbackKind::Service,
            callback,
            user_data,
        )
    })
}

/// # Safety
/// rmw ABI contract for `rmw_client_set_on_new_response_callback`.
#[cfg(cerulion_has_event_callback)]
pub(crate) unsafe fn client_set_on_new_response_callback(
    client: *mut ffi::rmw_client_t,
    callback: ffi::rmw_event_callback_t,
    user_data: *const std::os::raw::c_void,
) -> rmw_ret_t {
    ffi::ffi_guard(ffi::RMW_RET_ERROR, || {
        if client.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        // SAFETY: `client` is non-null per the check above.
        let cli = unsafe { &*client };
        if !ffi::is_our_identifier(cli.implementation_identifier) {
            return ffi::RMW_RET_INCORRECT_RMW_IMPLEMENTATION;
        }
        if cli.data.is_null() {
            return RMW_RET_INVALID_ARGUMENT;
        }
        set_entity_callback(
            cli.data as usize,
            EntityCallbackKind::Client,
            callback,
            user_data,
        )
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tracker_starts_unready_and_ignores_zero_to_zero() {
        let mut t = MatchedTracker::default();
        assert!(!t.is_ready());
        assert_eq!(t.observe(0), 0);
        assert!(!t.is_ready());
        assert_eq!(t.take(), None);
    }

    #[test]
    fn tracker_counts_join_leave_and_rejoin_accurately() {
        let mut t = MatchedTracker::default();
        assert_eq!(t.observe(1), 1);
        assert_eq!(t.take_unnotified(), 1);
        assert_eq!(t.take_unnotified(), 0);
        assert!(t.is_ready());
        assert_eq!(
            t.take(),
            Some(MatchedStatus {
                total_count: 1,
                total_count_change: 1,
                current_count: 1,
                current_count_change: 1,
            })
        );
        assert!(!t.is_ready());
        assert_eq!(t.take(), None);

        // Clean departure.
        assert_eq!(t.observe(0), 1);
        assert_eq!(
            t.take(),
            Some(MatchedStatus {
                total_count: 1,
                total_count_change: 0,
                current_count: 0,
                current_count_change: -1,
            })
        );

        // Two peers join before take, then one leaves before take.
        assert_eq!(t.observe(2), 1);
        assert_eq!(t.observe(1), 1);
        assert_eq!(
            t.take(),
            Some(MatchedStatus {
                total_count: 3,
                total_count_change: 2,
                current_count: 1,
                current_count_change: 1,
            })
        );
    }

    #[test]
    fn tracker_stays_ready_when_join_and_leave_cancel_before_take() {
        let mut t = MatchedTracker::default();
        assert_eq!(t.observe(1), 1);
        assert_eq!(t.observe(0), 1);
        assert!(t.is_ready());
        assert_eq!(
            t.take(),
            Some(MatchedStatus {
                total_count: 1,
                total_count_change: 1,
                current_count: 0,
                current_count_change: 0,
            })
        );
    }
}
