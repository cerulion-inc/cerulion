// SPDX-License-Identifier: AGPL-3.0-only
//! Multi-threaded executor detection and shared wait-set classification.
//!
//! Each multi-threaded executor kind leaves a distinct signature at the rmw:
//!
//! - **rclcpp `MultiThreadedExecutor`**: its worker threads take turns calling
//!   `rmw_wait` on the ONE wait set the executor owns, serialized by rclcpp's
//!   `wait_mutex_`. [`Detector::on_wait`] classifies the wait set as a shared
//!   wait-set lane rather than refusing it, so recording and replay group its
//!   worker threads under one wait-set lane.
//! - **rclpy `MultiThreadedExecutor`**: one thread waits and the callbacks run
//!   on a Python `ThreadPoolExecutor` whose threads never call `rmw_wait`, so
//!   the takes come from a thread that never waited while a waiting thread
//!   exists. That shape cannot be bracketed at `rmw_wait` and is still refused
//!   by name.
//!
//! Separate single-threaded executors on separate threads each own their own
//! wait set and take on their own thread, so each stays a single-thread lane.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// How a calling thread relates to the wait set it just entered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum WaitSetRole {
    /// First thread to wait on this wait set (or the same thread waiting again).
    Owner(u32),
    /// Another worker thread sharing a wait set whose canonical lane is `lane`.
    Shared { lane: u32 },
}

/// The per-process detector state.
#[derive(Default)]
pub(crate) struct Detector {
    /// Some thread has called `rmw_wait`.
    any_waiter: AtomicBool,
}

impl Detector {
    /// A `rmw_wait` call on the wait set whose owner slot is `owner` (0 =
    /// never waited on; otherwise the first waiting thread's index + 1), from
    /// the thread with index `thread`.
    pub(crate) fn on_wait(&self, owner: &AtomicU32, thread: u32) -> WaitSetRole {
        self.any_waiter.store(true, Ordering::Release);
        let me = thread.saturating_add(1);
        match owner.compare_exchange(0, me, Ordering::AcqRel, Ordering::Acquire) {
            Ok(_) => WaitSetRole::Owner(thread),
            Err(prev) if prev == me => WaitSetRole::Owner(thread),
            Err(prev) => WaitSetRole::Shared { lane: prev - 1 },
        }
    }

    /// Record that some thread has entered `rmw_wait` without mutating a
    /// wait-set owner slot (used when replay owns the slot for lane mapping).
    pub(crate) fn note_waiter(&self) {
        self.any_waiter.store(true, Ordering::Release);
    }

    /// A take from the thread with index `thread`; `has_waited` says whether
    /// that thread has ever called `rmw_wait`. Returns the detail when the take
    /// comes from a thread that never waited while another thread waits.
    pub(crate) fn on_take(&self, thread: u32, has_waited: bool) -> Option<String> {
        if has_waited || !self.any_waiter.load(Ordering::Acquire) {
            return None;
        }
        Some(format!(
            "thread {thread} takes deliveries but never waits, while another thread waits \
             (an rclpy MultiThreadedExecutor runs its callbacks on a thread pool)"
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_thread_per_wait_set_is_its_own_owner() {
        let d = Detector::default();
        let a = AtomicU32::new(0);
        let b = AtomicU32::new(0);
        for _ in 0..3 {
            assert_eq!(d.on_wait(&a, 0), WaitSetRole::Owner(0));
            assert_eq!(
                d.on_wait(&b, 1),
                WaitSetRole::Owner(1),
                "a second executor owns its own wait set"
            );
        }
        assert_eq!(d.on_take(0, true), None);
        assert_eq!(d.on_take(1, true), None);
    }

    #[test]
    fn two_threads_on_one_wait_set_share_the_first_threads_lane() {
        let d = Detector::default();
        let ws = AtomicU32::new(0);
        assert_eq!(d.on_wait(&ws, 0), WaitSetRole::Owner(0));
        assert_eq!(d.on_wait(&ws, 3), WaitSetRole::Shared { lane: 0 });
        assert_eq!(d.on_wait(&ws, 5), WaitSetRole::Shared { lane: 0 });
        assert_eq!(d.on_wait(&ws, 0), WaitSetRole::Owner(0));
    }

    #[test]
    fn a_take_from_a_thread_that_never_waits_is_the_rclpy_mark() {
        let d = Detector::default();
        // Before anything waits, a take (construction-time) is not flagged.
        assert_eq!(d.on_take(5, false), None);
        let ws = AtomicU32::new(0);
        d.on_wait(&ws, 0);
        let detail = d.on_take(5, false).expect("pool-thread take flagged");
        assert!(detail.contains("rclpy MultiThreadedExecutor"), "{detail}");
        assert_eq!(
            d.on_take(0, true),
            None,
            "the waiting thread's own take is fine"
        );
    }
}
