// SPDX-License-Identifier: AGPL-3.0-only
//! `Subscriber` - owned zero-copy frame reads over a `CerulionSubscriber`.
//!
//! `receive()` blocks by `poll(2)`ing the subscriber's EXISTING event-
//! listener fd (no second wake source), in ≤100 ms slices so Python
//! signals stay responsive; the GIL is released only around the poll -
//! the `CerulionSubscriber` itself never leaves the attached thread.
//! `wait_any()` parks the same way over several subscribers' fds with ONE
//! `poll(2)`; `fileno()` and `drain_events()` let an event loop do the
//! parking itself.

use crate::errors::{map_transport_err, BorrowLimitExceeded, TransportError as PyTransportError};
use crate::frame::{Frame, SlotHome};
use cerulion_core::clock::real_ns;
use cerulion_core::transport::failure_regime_latch::{
    lock_regime_latch, FailureRegimeLatch, RegimeDecision,
};
use cerulion_core::{CerulionSubscriber, TransportManager};
use pyo3::exceptions::PyRuntimeWarning;
use pyo3::prelude::*;
use std::cell::RefCell;
use std::ffi::CString;
use std::os::fd::RawFd;
use std::rc::Rc;
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// What draining a woken subscriber's fd left: `Degraded` means the fd may stay
/// readable with nobody able to drain it, so the caller stops polling it for
/// the rest of its wait.
#[derive(Clone, Copy, PartialEq, Eq)]
enum DrainOutcome {
    Drained,
    Degraded,
}

/// A subscriber on one topic with an iceoryx2 queue `depth` frames deep
/// (the core rejects 0 and >16).
#[pyclass(unsendable)]
pub struct Subscriber {
    sub: CerulionSubscriber,
    depth: usize,
    /// Flood suppression for `drain_event_notifications` failures -
    /// one per observing entity and condition (the shared latch's
    /// keying rule); `receive` is `&self`, so it lives behind a Mutex.
    drain_latch: Mutex<FailureRegimeLatch>,
    /// Parked samples and recycled export counters of this subscriber's
    /// frames.
    home: Rc<RefCell<SlotHome>>,
}

impl Subscriber {
    /// `poll(2)` timeout for `slice`: whole milliseconds, floored at 1 so a
    /// sub-millisecond remainder blocks instead of degrading to a zero-timeout
    /// spin, capped at `i32::MAX`.
    fn poll_timeout_ms(slice: Duration) -> i32 {
        slice.as_millis().clamp(1, i32::MAX as u128) as i32
    }

    /// Pop one frame, mapping the sample into a `Frame`. Shared by
    /// `try_receive` and the `receive` loop.
    fn receive_one(&self) -> PyResult<Option<Frame>> {
        self.home.borrow_mut().reap();
        let res = self
            .sub
            .try_receive_one_owned()
            .map_err(map_transport_err)?;
        match res {
            Some(sample) => {
                // Capture receive time BEFORE anything else - the value
                // is observability, and the header parse below must not
                // skew it.
                let recv_ns = real_ns();
                let header = sample.wire_header().ok_or_else(|| {
                    PyTransportError::new_err("received a frame with a malformed wire header")
                })?;
                Ok(Some(Frame::new(sample, header, recv_ns, &self.home)))
            }
            None => Ok(None),
        }
    }

    /// `poll(2)` the listener fds for up to `slice`. EINTR counts as an
    /// elapsed slice (the loop recomputes the deadline); any other errno
    /// surfaces as `TransportError` with the errno text. A negative `fd`
    /// is ignored by the kernel and reports no events.
    fn poll_fds(fds: &mut [libc::pollfd], slice: Duration) -> PyResult<()> {
        let timeout_ms = Self::poll_timeout_ms(slice);
        // SAFETY: `fds` is a valid pointer to `fds.len()` initialised
        // pollfds, and `nfds` is that length; each `fd` is a non-owning
        // snapshot of a subscriber's listener, alive for the whole call
        // because the caller holds a reference to every subscriber.
        let rc = unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, timeout_ms) };
        if rc < 0 {
            let err = std::io::Error::last_os_error();
            if err.kind() != std::io::ErrorKind::Interrupted {
                return Err(PyTransportError::new_err(format!(
                    "event listener poll failed: {err}"
                )));
            }
        }
        Ok(())
    }

    /// Drain this subscriber's wake notifications after a poll fired. A
    /// failure warns once per regime through the shared latch; warning
    /// emission can itself raise under `-W error`.
    fn drain_after_wake(&self, py: Python<'_>, what: &str) -> PyResult<DrainOutcome> {
        let Err(e) = self.sub.drain_event_notifications() else {
            if let Some(recovered) = lock_regime_latch(&self.drain_latch).on_success() {
                tracing::info!(recovered, "event-notification drain recovered");
            }
            return Ok(DrainOutcome::Drained);
        };
        let decision = lock_regime_latch(&self.drain_latch).on_failure();
        match decision {
            // First-of-regime and each decade boundary warn; repeats are
            // counted, not repeated.
            RegimeDecision::Suppressed { suppressed } => {
                tracing::debug!(suppressed, "event-notification drain still failing");
            }
            RegimeDecision::Loud => {
                tracing::warn!(
                    error = %e,
                    "event-notification drain failed; parking on sleeps for the rest of this wait"
                );
                let msg = CString::new(format!(
                    "cerulion subscriber event-notification drain failed ({e}); parking on \
                     sleeps for the rest of this {what}()"
                ))
                .unwrap_or_else(|_| {
                    c"cerulion subscriber event-notification drain failed".to_owned()
                });
                PyErr::warn(py, &py.get_type::<PyRuntimeWarning>(), &msg, 1)?;
            }
            // A decade boundary carries the counters, so a reader can tell the
            // thousandth failure from the first (Principle #3: counters, not
            // text).
            RegimeDecision::StillFailing { total, suppressed } => {
                tracing::warn!(
                    error = %e,
                    total_failures = total,
                    suppressed_count = suppressed,
                    "event-notification drain still failing; parking on sleeps for the rest of \
                     this wait"
                );
                let msg = CString::new(format!(
                    "cerulion subscriber event-notification drain still failing ({e}; \
                     total_failures={total} suppressed_count={suppressed}); parking on sleeps \
                     for the rest of this {what}()"
                ))
                .unwrap_or_else(|_| {
                    c"cerulion subscriber event-notification drain still failing".to_owned()
                });
                PyErr::warn(py, &py.get_type::<PyRuntimeWarning>(), &msg, 1)?;
            }
        }
        Ok(DrainOutcome::Degraded)
    }

    /// Settle a poll that reported `revents` for this subscriber's fd: drain
    /// it, and degrade it too when the fd reports an error condition. POLLERR,
    /// POLLHUP and POLLNVAL cannot be drained away, so a loop polling such an
    /// fd would return at once forever.
    fn settle_wake(
        &self,
        py: Python<'_>,
        what: &str,
        revents: libc::c_short,
    ) -> PyResult<DrainOutcome> {
        let drained = self.drain_after_wake(py, what)?;
        if revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) == 0 {
            return Ok(drained);
        }
        tracing::warn!(
            topic = %self.sub.topic(),
            revents,
            "event listener fd reports an error condition; parking on sleeps for the rest of \
             this wait"
        );
        Ok(DrainOutcome::Degraded)
    }

    /// The finite deadline of a wait that starts now; `None` for an unbounded
    /// one. A `timeout_ms` whose deadline is unrepresentable on this clock
    /// (`Instant::now() + ms` overflows, e.g. `2**64-1`) is unbounded rather
    /// than wrapping to a far-past instant.
    fn deadline_after(timeout_ms: Option<u64>) -> Option<Instant> {
        timeout_ms.and_then(|ms| Instant::now().checked_add(Duration::from_millis(ms)))
    }

    /// The next park slice: what remains until `deadline` capped at 100 ms, so
    /// Python signals land; `None` once the deadline has passed.
    fn next_slice(deadline: Option<Instant>) -> Option<Duration> {
        let slice = Duration::from_millis(100);
        match deadline {
            Some(d) => {
                let remaining = d.saturating_duration_since(Instant::now());
                if remaining.is_zero() {
                    None
                } else {
                    Some(remaining.min(slice))
                }
            }
            None => Some(slice),
        }
    }
}

#[pymethods]
impl Subscriber {
    /// `Subscriber(topic, depth)` - the core validates `depth`
    /// (0 and >16 rejected → `TransportError`).
    #[new]
    fn new(topic: &str, depth: usize) -> PyResult<Self> {
        let mgr = TransportManager::get().map_err(map_transport_err)?;
        let sub = mgr
            .create_subscriber_with_buffers(topic, mgr.default_topic_config(), depth)
            .map_err(map_transport_err)?;
        let home = SlotHome::shared(sub.max_borrowed_samples());
        Ok(Self {
            sub,
            depth,
            drain_latch: Mutex::new(FailureRegimeLatch::new()),
            home,
        })
    }

    /// Topic name this subscriber is bound to.
    #[getter]
    fn topic(&self) -> &str {
        self.sub.topic()
    }

    /// Receive-queue depth this subscriber was created with.
    #[getter]
    fn depth(&self) -> usize {
        self.depth
    }

    /// The service's `subscriber_max_borrowed_samples` budget - how many
    /// frames may be held (unreleased) at once before the next receive
    /// fails with `BorrowLimitExceeded`.
    #[getter]
    fn max_borrowed_samples(&self) -> usize {
        self.sub.max_borrowed_samples()
    }

    /// Pop at most one queued frame without blocking.
    fn try_receive(&self) -> PyResult<Option<Frame>> {
        self.receive_one()
    }

    /// The subscriber's event-listener file descriptor, readable while a
    /// wake notification is pending: hand it to `selectors`, `select` or
    /// `loop.add_reader`, and call `drain_events()` after it fires. It is
    /// owned by this subscriber: watch it, never read, write or close it,
    /// and treat it as dead once the subscriber is gone.
    ///
    /// # Errors
    ///
    /// `TransportError` when the descriptor is not valid.
    fn fileno(&self) -> PyResult<RawFd> {
        let fd = self.sub.event_listener_fd();
        if fd < 0 {
            return Err(PyTransportError::new_err(format!(
                "subscriber on {} has no valid event listener descriptor",
                self.sub.topic()
            )));
        }
        Ok(fd)
    }

    /// Consume this subscriber's pending wake notifications. Call it after
    /// the `fileno()` descriptor fired and before probing `try_receive()`
    /// again, or the descriptor stays readable and a loop on it spins. A
    /// notification can describe a frame already taken: only
    /// `try_receive()` says whether a frame is queued.
    ///
    /// # Errors
    ///
    /// `TransportError` when the notifications cannot be drained; the
    /// descriptor may then stay readable.
    fn drain_events(&self) -> PyResult<()> {
        self.sub
            .drain_event_notifications()
            .map_err(map_transport_err)
    }

    /// Pop the next frame, blocking up to `timeout_ms` (None = forever,
    /// 0 = exactly one non-blocking try). Releases the GIL while parked.
    ///
    /// A `timeout_ms` whose deadline is unrepresentable on this clock
    /// (`Instant::now() + ms` overflows, e.g. `2**64-1`) is treated as
    /// unbounded - the wait then behaves like `receive(None)`. Each wait
    /// slice is rounded up to at least one millisecond, so a finite deadline
    /// may be overshot by less than one millisecond.
    ///
    /// # Errors
    ///
    /// `poll(2)` failures other than EINTR raise `TransportError`. The
    /// FIRST `drain_event_notifications()` failure emits a
    /// `RuntimeWarning` carrying the error text and marks the wake fd
    /// degraded - per the core's caller contract it only means the fd
    /// may stay readable with nobody able to drain it, so the rest of
    /// this call parks on bounded sleeps instead of polling that fd
    /// (a readable undrainable fd would spin forever otherwise). The
    /// frame probe is unaffected: queued samples are still found on
    /// every iteration. Warning emission itself can raise - under a
    /// `-W error` filter the `RuntimeWarning` surfaces as an exception.
    #[pyo3(signature = (timeout_ms=None))]
    fn receive(&self, py: Python<'_>, timeout_ms: Option<u64>) -> PyResult<Option<Frame>> {
        if timeout_ms == Some(0) {
            return self.receive_one();
        }
        let deadline = Self::deadline_after(timeout_ms);
        // Set when `drain_event_notifications` fails once: the fd can no
        // longer be trusted drainable, so parking falls back to sleeping
        // the same bounded slice for the rest of this call.
        let mut fd_degraded = false;
        loop {
            // 1. A queued frame wins over the wait - and the drain below
            //    never precedes this try (a notify can describe a sample
            //    already taken; only data answers it).
            if let Some(frame) = self.receive_one()? {
                return Ok(Some(frame));
            }
            // 2. Deadline spent - report the miss.
            let Some(slice) = Self::next_slice(deadline) else {
                return Ok(None);
            };
            // 3. Park with the GIL off - on the subscriber's own event
            //    fd while it is drainable, else on a bounded sleep of
            //    the same slice (timeout pacing).
            let mut pfd = [libc::pollfd {
                fd: self.sub.event_listener_fd(),
                events: libc::POLLIN,
                revents: 0,
            }];
            if fd_degraded {
                py.detach(|| std::thread::sleep(slice));
            } else {
                py.detach(|| Self::poll_fds(&mut pfd, slice))?;
            }
            // 4. Let KeyboardInterrupt propagate.
            py.check_signals()?;
            // 5. Drain the wake's notifications AFTER the poll fired -
            //    never before step 1's try, and never left to re-fire a
            //    level-triggered fd forever. The first drain error marks
            //    the fd degraded for the rest of this call (see # Errors).
            if !fd_degraded && pfd[0].revents != 0 {
                fd_degraded =
                    self.settle_wake(py, "receive", pfd[0].revents)? == DrainOutcome::Degraded;
            }
        }
    }
}

/// The first frame a subscriber can deliver, probed in caller order. A
/// subscriber whose borrow budget is spent is skipped for this probe so a later
/// one can still deliver; when none can and one was skipped, the
/// `BorrowLimitExceeded` is raised rather than waiting on a frame that cannot
/// be taken.
fn first_queued(
    py: Python<'_>,
    subscribers: &[(usize, &Subscriber)],
) -> PyResult<Option<(usize, Frame)>> {
    let mut borrow_exhausted = None;
    for (index, subscriber) in subscribers {
        match subscriber.receive_one() {
            Ok(Some(frame)) => return Ok(Some((*index, frame))),
            Ok(None) => {}
            Err(e) if e.is_instance_of::<BorrowLimitExceeded>(py) => {
                borrow_exhausted.get_or_insert(e);
            }
            Err(e) => return Err(e),
        }
    }
    borrow_exhausted.map_or(Ok(None), Err)
}

/// Wait for a frame on any of `subscribers`; return `(index, frame)` where
/// `index` is the position of the subscriber in the argument list, or `None`
/// when `timeout_ms` passes first (None = forever, 0 = one non-blocking pass,
/// an empty list = `None` at once).
///
/// Every subscriber is probed in caller order first; one that already has a
/// frame wins and no other subscriber is consumed from. Otherwise ONE
/// `poll(2)` over all the subscribers' event fds parks the call in <= 100 ms
/// slices with the GIL released, the fds that fired are drained, and the
/// probe runs again in caller order. A subscriber listed twice counts once,
/// at its first position. A subscriber whose drain fails, or whose fd reports
/// an error condition, is left out of the poll for the rest of the call (its
/// frames are still found by the probe each slice); if every subscriber is
/// degraded the call parks on bounded sleeps, as `Subscriber.receive` does.
/// A subscriber that has spent its borrow budget does not hide a later one's
/// frame; with no frame to return, its `BorrowLimitExceeded` is raised.
#[pyfunction]
#[pyo3(signature = (subscribers, timeout_ms=None))]
pub fn wait_any(
    py: Python<'_>,
    subscribers: Vec<PyRef<'_, Subscriber>>,
    timeout_ms: Option<u64>,
) -> PyResult<Option<(usize, Frame)>> {
    let mut unique: Vec<(usize, &Subscriber)> = Vec::with_capacity(subscribers.len());
    for (index, subscriber) in subscribers.iter().enumerate() {
        let subscriber: &Subscriber = subscriber;
        if !unique
            .iter()
            .any(|(_, seen)| std::ptr::eq(*seen, subscriber))
        {
            unique.push((index, subscriber));
        }
    }
    if unique.is_empty() {
        return Ok(None);
    }
    if timeout_ms == Some(0) {
        return first_queued(py, &unique);
    }
    let deadline = Subscriber::deadline_after(timeout_ms);
    let mut pfds: Vec<libc::pollfd> = unique
        .iter()
        .map(|(_, subscriber)| libc::pollfd {
            fd: subscriber.sub.event_listener_fd(),
            events: libc::POLLIN,
            revents: 0,
        })
        .collect();
    loop {
        if let Some(hit) = first_queued(py, &unique)? {
            return Ok(Some(hit));
        }
        let Some(slice) = Subscriber::next_slice(deadline) else {
            return Ok(None);
        };
        // A degraded subscriber's fd is -1, which poll(2) skips.
        if pfds.iter().all(|pfd| pfd.fd < 0) {
            py.detach(|| std::thread::sleep(slice));
        } else {
            pfds.iter_mut().for_each(|pfd| pfd.revents = 0);
            py.detach(|| Subscriber::poll_fds(&mut pfds, slice))?;
        }
        py.check_signals()?;
        for ((_, subscriber), pfd) in unique.iter().zip(pfds.iter_mut()) {
            if pfd.fd < 0 || pfd.revents == 0 {
                continue;
            }
            if subscriber.settle_wake(py, "wait_any", pfd.revents)? == DrainOutcome::Degraded {
                pfd.fd = -1;
            }
        }
    }
}
