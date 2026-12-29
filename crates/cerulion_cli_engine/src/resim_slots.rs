// SPDX-License-Identifier: AGPL-3.0-only
//! CLI sweep surface over the shared private replay namespace slots in
//! [`cerulion_core::resim_slots`].
//!
//! Slot constants, lock ownership, reclaim, and process-wide slot claiming live
//! once in `cerulion_core::resim_slots` so native `bag play --resim` and
//! `rmw_cerulion` delivery replay share one namespace pool. This module adds
//! the CLI sweep reporting consumed by `cerulion clean`, `cerulion doctor`,
//! and `graph run` exit hygiene.

use std::path::Path;
use std::time::Duration;

#[cfg(unix)]
use std::collections::BTreeSet;
#[cfg(unix)]
use std::ops::Range;
#[cfg(unix)]
use std::time::Instant;

use iceoryx2::config::Config;

#[cfg(unix)]
use iceoryx2::node::NodeState;

use crate::ipc_cleanup::SweepMode;

pub use cerulion_core::resim_slots::{
    resim_ix_config, resim_namespace_prefix, resim_namespace_slot, resim_segment_dir,
    resim_slot_lock_dir, RESIM_NAMESPACE_MARKER, RESIM_NAMESPACE_SLOTS,
};

#[cfg(unix)]
pub(crate) use cerulion_core::resim_slots::{
    is_segment_file, list_nodes_guarded, panic_payload_message, remove_leftover_segment,
    run_guarded_registry_walk, try_lock_existing_slot, ExistingLockAttempt, OwnerRegistry,
    ReclaimWalkOps, SegmentRemoval, SlotLock, SlotLockOwner, SlotOwnerRecord,
};

#[cfg(all(test, unix))]
pub(crate) use cerulion_core::resim_slots::{
    check_slot_lock_owner, claim_and_reclaim_resim_slot, claim_and_reclaim_resim_slot_in_range,
    claim_and_reclaim_resim_slot_with_scanner, claim_resim_slot, count_slot_segments_bounded,
    reclaim_resim_slot, reclaim_resim_slot_with_ops, scan_all_slot_segments_bounded,
    LegacySegmentScanOps, RealLegacySegmentScanOps, ResimSlot, SegmentScanError, SlotPassedOver,
    SlotReclaim, SEGMENT_NAME_DIR,
};

/// What a sweep across lockable resim namespace slots found and did.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ResimSweepReport {
    /// Slots whose lock file existed and was locked for inspection or cleanup.
    pub slots_checked: u64,
    /// Slots skipped because a running resim holds the lock (`WOULDBLOCK`).
    pub slots_in_use: u64,
    /// Dead nodes classified across lockable resim slots.
    pub dead_nodes: u64,
    /// Dead nodes successfully reaped (`SweepMode::Remove` only).
    pub cleaned_nodes: u64,
    /// Dead-node cleanup attempts that failed (`SweepMode::Remove` only).
    pub failed_node_cleanups: u64,
    /// Dead nodes deferred when a wall budget ran out (`SweepMode::Remove` with budget).
    pub deferred_nodes: u64,
    /// Registry-listing failures encountered across lockable resim slots.
    pub registry_errors: u64,
    /// Leftover slot segments seen on lockable slots with no live or unknown nodes.
    pub leftover_segments: u64,
    /// Leftover slot segments removed (`SweepMode::Remove` only).
    pub segments_removed: u64,
    /// Leftover slot segments that could not be removed (`SweepMode::Remove` only).
    pub segments_failed: u64,
    /// Errors encountered while locking slots, listing slot registries,
    /// listing the segment directory, or removing segments.
    pub errors: Vec<String>,
    /// Whether a wall-clock budget cut the sweep short.
    pub truncated: bool,
}

impl ResimSweepReport {
    /// Did every lockable resim slot's node registry converge with no refused,
    /// deferred, or unlistable dead nodes?
    ///
    /// Used by `cerulion clean` and graceful exit hygiene to gate macOS
    /// `.shm_state` reclamation alongside the default-namespace convergence check.
    #[must_use]
    pub fn nodes_converged(&self) -> bool {
        self.failed_node_cleanups == 0
            && self.deferred_nodes == 0
            && self.registry_errors == 0
            && !self.truncated
    }

    /// Total failure count across node cleanups, segment removals, and
    /// lock/registry/directory errors, without double-counting segment
    /// failures that are also recorded in [`Self::errors`].
    #[must_use]
    pub fn total_failures(&self) -> u64 {
        self.failed_node_cleanups
            .saturating_add(self.segments_failed.max(self.errors.len() as u64))
    }
}

#[cfg(unix)]
fn sweep_dead_nodes_guarded(
    ix_config: &Config,
) -> Result<crate::ipc_cleanup::CleanupReport, String> {
    run_guarded_registry_walk(|| {
        Ok(crate::ipc_cleanup::sweep_dead_nodes_with_config(
            ix_config,
            SweepMode::Remove,
        ))
    })
}

#[cfg(unix)]
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
struct NodeCounts {
    dead: u64,
    non_dead: u64,
}

#[cfg(unix)]
trait RegistryWalkOps: ReclaimWalkOps {
    fn count_nodes(&self, ix_config: &Config) -> Result<NodeCounts, String>;
    fn sweep_unbounded(
        &self,
        ix_config: &Config,
    ) -> Result<crate::ipc_cleanup::CleanupReport, String>;
}

#[cfg(unix)]
use cerulion_core::resim_slots::RealReclaimWalkOps as RealRegistryWalkOps;

#[cfg(unix)]
impl RegistryWalkOps for RealRegistryWalkOps {
    fn count_nodes(&self, ix_config: &Config) -> Result<NodeCounts, String> {
        let mut counts = NodeCounts::default();
        list_nodes_guarded(ix_config, |state| match state {
            NodeState::Dead(_) => counts.dead += 1,
            NodeState::Alive(_) | NodeState::Inaccessible(_) | NodeState::Undefined(_) => {
                counts.non_dead += 1;
            }
        })?;
        Ok(counts)
    }

    fn sweep_unbounded(
        &self,
        ix_config: &Config,
    ) -> Result<crate::ipc_cleanup::CleanupReport, String> {
        sweep_dead_nodes_guarded(ix_config)
    }
}

#[cfg(unix)]
fn process_segment_batch(
    batch: &mut Vec<(u32, SlotLock)>,
    segment_dir: Option<&Path>,
    mode: SweepMode,
    started: Instant,
    budget: Option<Duration>,
    report: &mut ResimSweepReport,
) {
    if batch.is_empty() {
        return;
    }
    let Some(dir) = segment_dir else {
        batch.clear();
        return;
    };
    if budget.is_some_and(|b| started.elapsed() >= b) {
        report.truncated = true;
        batch.clear();
        return;
    }
    let batch_slots: BTreeSet<u32> = batch.iter().map(|(slot, _)| *slot).collect();
    match std::fs::read_dir(dir) {
        Ok(entries) => {
            for entry in entries {
                if budget.is_some_and(|b| started.elapsed() >= b) {
                    report.truncated = true;
                    break;
                }
                let entry = match entry {
                    Ok(entry) => entry,
                    Err(error) => {
                        report.errors.push(format!("{}: {error}", dir.display()));
                        continue;
                    }
                };
                let Some(slot) = entry.file_name().to_str().and_then(resim_namespace_slot) else {
                    continue;
                };
                if !batch_slots.contains(&slot) {
                    continue;
                }
                let path = entry.path();
                match mode {
                    SweepMode::ReportOnly => {
                        if is_segment_file(&path) {
                            report.leftover_segments += 1;
                        }
                    }
                    SweepMode::Remove => match remove_leftover_segment(&path) {
                        SegmentRemoval::Removed => {
                            report.leftover_segments += 1;
                            report.segments_removed += 1;
                        }
                        SegmentRemoval::NotASegment => {}
                        SegmentRemoval::Failed(error) => {
                            report.leftover_segments += 1;
                            report.segments_failed += 1;
                            report.errors.push(error);
                        }
                    },
                }
            }
        }
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
        Err(error) => {
            report.errors.push(format!("{}: {error}", dir.display()));
        }
    }
    batch.clear();
}

/// Sweep every lockable resim namespace slot (`0..RESIM_NAMESPACE_SLOTS`)
/// against `base`, `lock_dir`, and `segment_dir`.
///
/// Slots whose lock file does not exist are skipped without creating files.
/// Slots whose lock is held by a running resim (`WOULDBLOCK`) are skipped and
/// counted in [`ResimSweepReport::slots_in_use`]. Symlink, non-regular, and
/// foreign-owned lock files are refused and recorded in
/// [`ResimSweepReport::errors`].
///
/// In [`SweepMode::ReportOnly`], nothing on disk is created or removed: dead
/// nodes and reclaimable leftover segments are counted only. In
/// [`SweepMode::Remove`], dead nodes in each lockable slot are reaped and,
/// once `nodes_left == Ok(0)`, leftover segments carrying that slot's prefix
/// (including `.global_mgmt`) are removed.
#[must_use]
pub fn sweep_resim_slots(
    base: &Config,
    lock_dir: &Path,
    segment_dir: Option<&Path>,
    mode: SweepMode,
    budget: Option<Duration>,
) -> ResimSweepReport {
    #[cfg(not(unix))]
    {
        let _ = (base, lock_dir, segment_dir, mode, budget);
        ResimSweepReport::default()
    }
    #[cfg(unix)]
    {
        sweep_resim_slot_range_with_ops(
            base,
            lock_dir,
            segment_dir,
            0..RESIM_NAMESPACE_SLOTS,
            mode,
            budget,
            &RealRegistryWalkOps,
        )
    }
}

#[cfg(unix)]
fn sweep_resim_slot_range_with_ops(
    base: &Config,
    lock_dir: &Path,
    segment_dir: Option<&Path>,
    slots: Range<u32>,
    mode: SweepMode,
    budget: Option<Duration>,
    ops: &dyn RegistryWalkOps,
) -> ResimSweepReport {
    const SEGMENT_BATCH_LIMIT: usize = 32;
    let started = Instant::now();
    let mut report = ResimSweepReport::default();
    if budget.is_some_and(|b| b.is_zero()) {
        report.truncated = true;
        return report;
    }
    let expected_euid = cerulion_hygiene::euid();
    let base_owner = SlotOwnerRecord::from_config(base);
    let mut segment_batch: Vec<(u32, SlotLock)> = Vec::new();

    for slot in slots {
        if budget.is_some_and(|b| started.elapsed() >= b) {
            report.truncated = true;
            break;
        }
        let lock_path = lock_dir.join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock"));
        let lock = match try_lock_existing_slot(&lock_path, expected_euid) {
            Ok(ExistingLockAttempt::Absent) => continue,
            Ok(ExistingLockAttempt::HeldByLiveResim) => {
                report.slots_in_use += 1;
                continue;
            }
            Ok(ExistingLockAttempt::Acquired(lock)) => lock,
            Err(error) => {
                report.errors.push(error);
                continue;
            }
        };
        report.slots_checked += 1;

        let base_ix_config = match resim_ix_config(base, slot) {
            Ok(cfg) => cfg,
            Err(error) => {
                report.errors.push(error);
                continue;
            }
        };

        let owner = lock.read_owner();
        let (configs_to_check, require_base_dead_for_segments) = match &owner {
            SlotLockOwner::Unrecognized(error) => {
                report.registry_errors += 1;
                report.errors.push(format!("slot {slot}: {error}"));
                continue;
            }
            SlotLockOwner::Recorded(owner_rec) => {
                let mut configs = Vec::with_capacity(2);
                if !owner_rec.same_registry(&base_owner) {
                    match owner_rec.resolve_owner_registry(base, slot) {
                        Ok(OwnerRegistry::Config(owner_ix)) => configs.push(*owner_ix),
                        Ok(OwnerRegistry::Absent) => {}
                        Err(error) => {
                            report.registry_errors += 1;
                            report.errors.push(format!("slot {slot}: {error}"));
                            continue;
                        }
                    }
                }
                configs.push(base_ix_config);
                (configs, false)
            }
            SlotLockOwner::LegacyEmpty => (vec![base_ix_config], true),
        };

        match mode {
            SweepMode::ReportOnly => {
                let mut dead = 0u64;
                let mut non_dead = 0u64;
                let mut all_ok = true;
                for cfg in &configs_to_check {
                    match ops.count_nodes(cfg) {
                        Ok(counts) => {
                            dead += counts.dead;
                            non_dead += counts.non_dead;
                        }
                        Err(error) => {
                            all_ok = false;
                            report.registry_errors += 1;
                            report
                                .errors
                                .push(format!("slot {slot}: could not list nodes ({error})"));
                        }
                    }
                }
                report.dead_nodes += dead;
                let owner_verified = !require_base_dead_for_segments || dead > 0;
                if all_ok && non_dead == 0 && owner_verified {
                    segment_batch.push((slot, lock));
                }
            }
            SweepMode::Remove => {
                let mut saw_dead = 0u64;
                let mut all_listed_ok = true;
                let mut total_nodes_left = 0u64;
                for cfg in &configs_to_check {
                    if let Some(total_budget) = budget {
                        let remaining = total_budget.saturating_sub(started.elapsed());
                        let cleaned = ops.sweep_bounded(cfg, remaining);
                        let cfg_dead =
                            cleaned.cleanups + cleaned.failed_cleanups + cleaned.deferred;
                        saw_dead += cfg_dead;
                        report.dead_nodes += cfg_dead;
                        report.cleaned_nodes += cleaned.cleanups;
                        report.failed_node_cleanups += cleaned.failed_cleanups;
                        report.deferred_nodes += cleaned.deferred;
                        if cleaned.deferred > 0 {
                            report.truncated = true;
                        }
                    } else {
                        match ops.sweep_unbounded(cfg) {
                            Ok(swept) => {
                                let cfg_dead = swept.dead_nodes.len() as u64;
                                saw_dead += cfg_dead;
                                report.dead_nodes += cfg_dead;
                                report.cleaned_nodes += swept.cleanups;
                                report.failed_node_cleanups += swept.failed_cleanups;
                                for err in swept.registry_errors {
                                    all_listed_ok = false;
                                    report.registry_errors += 1;
                                    report.errors.push(format!("slot {slot}: {err}"));
                                }
                            }
                            Err(error) => {
                                all_listed_ok = false;
                                report.registry_errors += 1;
                                report.errors.push(format!(
                                    "slot {slot}: could not sweep dead nodes ({error})"
                                ));
                            }
                        }
                    }
                    match ops.list_node_count(cfg) {
                        Ok(nodes_left) => {
                            total_nodes_left += nodes_left;
                        }
                        Err(error) => {
                            all_listed_ok = false;
                            report.registry_errors += 1;
                            report.errors.push(format!(
                                "slot {slot}: could not list nodes after sweep ({error})"
                            ));
                        }
                    }
                }
                let owner_verified = !require_base_dead_for_segments || saw_dead > 0;
                if all_listed_ok && total_nodes_left == 0 && owner_verified {
                    segment_batch.push((slot, lock));
                }
            }
        }

        if segment_batch.len() >= SEGMENT_BATCH_LIMIT {
            process_segment_batch(
                &mut segment_batch,
                segment_dir,
                mode,
                started,
                budget,
                &mut report,
            );
        }
    }

    process_segment_batch(
        &mut segment_batch,
        segment_dir,
        mode,
        started,
        budget,
        &mut report,
    );
    report
}

/// Sweep every lockable resim namespace slot on the host's resolved global
/// iceoryx2 config.
#[must_use]
pub fn sweep_resim_slots_global(mode: SweepMode, budget: Option<Duration>) -> ResimSweepReport {
    #[cfg(not(unix))]
    {
        let _ = (mode, budget);
        ResimSweepReport::default()
    }
    #[cfg(unix)]
    {
        match std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            let base = Config::global_config();
            let lock_dir = resim_slot_lock_dir(base);
            sweep_resim_slots(base, &lock_dir, resim_segment_dir(), mode, budget)
        })) {
            Ok(report) => report,
            Err(payload) => {
                let msg = format!(
                    "global resim slot sweep panicked: {}",
                    panic_payload_message(payload)
                );
                tracing::warn!(
                    error = %msg,
                    "resim slot sweep panicked while resolving global config or walking registry"
                );
                ResimSweepReport {
                    registry_errors: 1,
                    errors: vec![msg],
                    ..ResimSweepReport::default()
                }
            }
        }
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use cerulion_core::testing::IsolatedRoot;
    use iceoryx2::service::ipc_threadsafe::Service as CerService;
    use std::collections::BTreeMap;
    use std::path::PathBuf;

    #[test]
    fn sweep_resim_slots_refuses_symlink_lock_and_respects_zero_budget() {
        let root = IsolatedRoot::mint("rslotsweepunit");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");

        let zero = sweep_resim_slots(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            SweepMode::ReportOnly,
            Some(Duration::ZERO),
        );
        assert!(zero.truncated);
        assert!(!zero.nodes_converged());
        assert_eq!(zero.slots_checked, 0);

        let empty = sweep_resim_slots(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            SweepMode::ReportOnly,
            None,
        );
        assert_eq!(empty, ResimSweepReport::default());
        assert!(empty.nodes_converged());
        assert_eq!(
            std::fs::read_dir(locks.path()).expect("read locks").count(),
            0,
            "ReportOnly must create no lock files"
        );

        let target = locks.path().join("victim");
        std::fs::write(&target, b"keep").expect("write victim");
        let symlink = locks.path().join("cer_resim_00000000.lock");
        std::os::unix::fs::symlink(&target, &symlink).expect("create symlink");
        let report = sweep_resim_slots(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            SweepMode::Remove,
            None,
        );
        assert_eq!(report.slots_checked, 0);
        assert_eq!(report.errors.len(), 1, "{report:?}");
        assert!(
            report.errors[0].contains(&symlink.display().to_string()),
            "{:?}",
            report.errors
        );
        assert_eq!(std::fs::read(&target).expect("victim intact"), b"keep");
    }

    #[test]
    fn fifo_lock_file_is_refused_without_blocking_in_claim_and_sweep() {
        let root = IsolatedRoot::mint("rslotfifo");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let fifo = locks.path().join("cer_resim_00000000.lock");
        let status = std::process::Command::new("mkfifo")
            .arg(&fifo)
            .status()
            .expect("spawn mkfifo");
        assert!(status.success(), "mkfifo failed for {}", fifo.display());

        let (tx, rx) = std::sync::mpsc::channel();
        let cfg = root.config();
        let locks_path = locks.path().to_path_buf();
        let segs_path = segments.path().to_path_buf();
        let handle = std::thread::spawn(move || {
            let sweep = sweep_resim_slots(
                &cfg,
                &locks_path,
                Some(&segs_path),
                SweepMode::ReportOnly,
                None,
            );
            let claimed = claim_resim_slot(&locks_path, 2, |_| Ok(())).map(|s| s.slot);
            let _ = tx.send((sweep, claimed));
        });
        let (sweep, claimed) = rx
            .recv_timeout(Duration::from_secs(10))
            .expect("FIFO lock file must not block sweep or claim");
        handle.join().expect("fifo worker thread panicked");
        assert_eq!(sweep.slots_checked, 0);
        assert_eq!(sweep.errors.len(), 1, "{sweep:?}");
        assert!(
            sweep.errors[0].contains("not a regular file"),
            "{:?}",
            sweep.errors
        );
        assert_eq!(
            claimed,
            Ok(1),
            "claim must pass over the FIFO at slot 0 and take slot 1"
        );
    }

    #[test]
    fn total_failures_does_not_double_count_segment_errors() {
        let seg_only = ResimSweepReport {
            segments_failed: 1,
            errors: vec!["seg: EACCES".to_string()],
            ..ResimSweepReport::default()
        };
        assert_eq!(seg_only.total_failures(), 1);

        let mixed = ResimSweepReport {
            failed_node_cleanups: 2,
            segments_failed: 1,
            errors: vec!["seg: EACCES".to_string(), "lock: ELOOP".to_string()],
            ..ResimSweepReport::default()
        };
        assert_eq!(mixed.total_failures(), 4);

        let synthetic_no_errors = ResimSweepReport {
            failed_node_cleanups: 1,
            segments_failed: 2,
            ..ResimSweepReport::default()
        };
        assert_eq!(synthetic_no_errors.total_failures(), 3);
    }

    fn test_only_slot(offset: u32) -> u32 {
        RESIM_NAMESPACE_SLOTS + (std::process::id() & 0x00ff_ffff) * 8 + offset
    }

    /// Clean up any host `.global_mgmt` segment left by a unit test's real node
    /// on a test-only slot outside `0..RESIM_NAMESPACE_SLOTS`.
    fn remove_test_only_host_segments(slot: u32) {
        assert!(
            slot >= RESIM_NAMESPACE_SLOTS,
            "only test-only slots may be cleaned up without a host lock"
        );
        let Some(dir) = resim_segment_dir() else {
            return;
        };
        let Ok(entries) = std::fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            if entry.file_name().to_str().and_then(resim_namespace_slot) == Some(slot) {
                let _ = remove_leftover_segment(&entry.path());
            }
        }
    }

    #[test]
    fn sweep_on_different_root_preserves_segments_for_owning_registry() {
        let root_a = IsolatedRoot::mint("rslotcrossa");
        let root_b = IsolatedRoot::mint("rslotcrossb");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let slot = test_only_slot(0);

        let claimed = claim_and_reclaim_resim_slot_in_range(
            &root_a.config(),
            locks.path(),
            Some(segments.path()),
            slot..slot + 2,
            Duration::from_secs(10),
        )
        .expect("root A claims test slot");
        assert_eq!(claimed.slot, slot);

        let ix_a = resim_ix_config(&root_a.config(), slot).expect("root A slot config");
        let node_a = iceoryx2::node::NodeBuilder::new()
            .config(&ix_a)
            .create::<CerService>()
            .expect("register node on root A slot");

        let seg = segments
            .path()
            .join(format!("{}node.shm_state", resim_namespace_prefix(slot)));
        std::fs::write(&seg, b"").expect("plant slot segment");

        drop(claimed);

        let swept = sweep_resim_slot_range_with_ops(
            &root_b.config(),
            locks.path(),
            Some(segments.path()),
            slot..slot + 1,
            SweepMode::Remove,
            None,
            &RealRegistryWalkOps,
        );
        assert!(
            seg.exists(),
            "root B must not delete slot's segment while root A still has a registered node: \
             {swept:?}"
        );
        assert_eq!(swept.segments_removed, 0, "{swept:?}");

        let claimed_b = claim_and_reclaim_resim_slot_in_range(
            &root_b.config(),
            locks.path(),
            Some(segments.path()),
            slot..slot + 2,
            Duration::from_secs(10),
        )
        .expect("root B passes over occupied slot and claims next");
        assert_eq!(claimed_b.slot, slot + 1);
        assert!(
            seg.exists(),
            "passing over the slot on claim must leave root A's segment intact"
        );
        drop(claimed_b);

        drop(node_a);
        let cleaned = sweep_resim_slot_range_with_ops(
            &root_b.config(),
            locks.path(),
            Some(segments.path()),
            slot..slot + 1,
            SweepMode::Remove,
            None,
            &RealRegistryWalkOps,
        );
        assert!(
            !seg.exists(),
            "once root A is empty, root B removes the leftover segment: {cleaned:?}"
        );
        assert_eq!(cleaned.segments_removed, 1, "{cleaned:?}");
        remove_test_only_host_segments(slot);
    }

    #[test]
    fn sweep_on_different_root_preserves_segments_for_legacy_empty_lock_file() {
        let root_a = IsolatedRoot::mint("rslotlega");
        let root_b = IsolatedRoot::mint("rslotlegb");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let slot = test_only_slot(2);

        let lock_path = locks
            .path()
            .join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock"));
        std::fs::write(&lock_path, b"").expect("write legacy empty lock file");
        let ix_a = resim_ix_config(&root_a.config(), slot).expect("root A slot config");
        let node_a = iceoryx2::node::NodeBuilder::new()
            .config(&ix_a)
            .create::<CerService>()
            .expect("register node on root A slot");

        let seg = segments
            .path()
            .join(format!("{}legacy.shm_state", resim_namespace_prefix(slot)));
        std::fs::write(&seg, b"").expect("plant legacy slot segment");

        let swept = sweep_resim_slot_range_with_ops(
            &root_b.config(),
            locks.path(),
            Some(segments.path()),
            slot..slot + 1,
            SweepMode::Remove,
            None,
            &RealRegistryWalkOps,
        );
        assert!(
            seg.exists(),
            "legacy 0-byte lock with empty base root must preserve mappings: {swept:?}"
        );
        assert_eq!(swept.segments_removed, 0, "{swept:?}");

        let claimed_b = claim_and_reclaim_resim_slot_in_range(
            &root_b.config(),
            locks.path(),
            Some(segments.path()),
            slot..slot + 2,
            Duration::from_secs(10),
        )
        .expect("root B skips legacy slot with leftover segments");
        assert_eq!(claimed_b.slot, slot + 1);
        assert!(
            seg.exists(),
            "legacy slot segment must stay intact on claim"
        );
        drop(claimed_b);
        drop(node_a);
        remove_test_only_host_segments(slot);
    }

    #[test]
    fn corrupt_or_unknown_lock_metadata_fails_closed_without_removing_segments() {
        let root = IsolatedRoot::mint("rslotcorrupt");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let lock_path = locks.path().join("cer_resim_00000000.lock");
        std::fs::write(&lock_path, b"not-json-metadata").expect("write corrupt metadata");
        let seg = segments
            .path()
            .join(format!("{}seg.shm_state", resim_namespace_prefix(0)));
        std::fs::write(&seg, b"").expect("plant segment");

        let swept = sweep_resim_slots(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            SweepMode::Remove,
            None,
        );
        assert_eq!(swept.registry_errors, 1, "{swept:?}");
        assert!(!swept.nodes_converged(), "{swept:?}");
        assert!(seg.exists(), "corrupt lock metadata must preserve segments");
    }

    #[test]
    fn unknown_key_in_slot_lock_metadata_fails_closed_without_removing_segments() {
        let root = IsolatedRoot::mint("rslotunkkey");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let owner = SlotOwnerRecord::from_config(&root.config());
        let raw_with_unknown = format!(
            "{{\"version\":{},\"root_path\":{},\"node_dir\":{},\"service_dir\":{},\"extra_key\":\"unexpected\"}}",
            owner.version,
            serde_json::to_string(&owner.root_path).expect("quote root_path"),
            serde_json::to_string(&owner.node_dir).expect("quote node_dir"),
            serde_json::to_string(&owner.service_dir).expect("quote service_dir"),
        );
        let lock_path = locks.path().join("cer_resim_00000000.lock");
        std::fs::write(&lock_path, raw_with_unknown.as_bytes()).expect("write lock with extra key");
        let seg = segments
            .path()
            .join(format!("{}seg.shm_state", resim_namespace_prefix(0)));
        std::fs::write(&seg, b"").expect("plant segment");

        let report_only = sweep_resim_slots(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            SweepMode::ReportOnly,
            None,
        );
        assert_eq!(report_only.registry_errors, 1, "{report_only:?}");
        assert!(!report_only.nodes_converged(), "{report_only:?}");
        assert!(
            report_only
                .errors
                .iter()
                .any(|e| e.contains("unknown field")),
            "expected unknown field error, got: {:?}",
            report_only.errors
        );
        assert!(seg.exists(), "ReportOnly must preserve segments");

        let removed = sweep_resim_slots(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            SweepMode::Remove,
            None,
        );
        assert_eq!(removed.registry_errors, 1, "{removed:?}");
        assert_eq!(removed.segments_removed, 0, "{removed:?}");
        assert!(!removed.nodes_converged(), "{removed:?}");
        assert!(
            seg.exists(),
            "unknown key in lock metadata must fail closed without removing segments"
        );
        let removed_again = sweep_resim_slots(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            SweepMode::Remove,
            None,
        );
        assert_eq!(removed, removed_again);

        let claimed = claim_and_reclaim_resim_slot_in_range(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..2,
            Duration::from_secs(10),
        )
        .expect("claim skips slot with unknown lock key and takes slot 1");
        assert_eq!(claimed.slot, 1);
        assert!(seg.exists(), "claim must preserve slot 0 segment");
        assert_eq!(
            std::fs::read_to_string(&lock_path).expect("read slot 0 lock"),
            raw_with_unknown,
            "passing over slot 0 must not overwrite its lock file"
        );
        drop(claimed);

        let err = claim_and_reclaim_resim_slot_in_range(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..1,
            Duration::from_secs(10),
        )
        .expect_err("slot 0 with unknown key must be refused");
        assert!(
            err.contains("unknown field"),
            "claim refusal must name unknown field: {err}"
        );
        assert!(seg.exists(), "refused claim must preserve slot 0 segment");
    }

    #[test]
    fn legacy_empty_slot_locks_respect_startup_budget_without_removing_segments() {
        let root = IsolatedRoot::mint("rslotbudget");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let legacy_slots = 16u32;
        for slot in 0..legacy_slots {
            let lock_path = locks
                .path()
                .join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock"));
            std::fs::write(&lock_path, b"").expect("write legacy empty lock");
        }

        let err_empty = claim_and_reclaim_resim_slot_in_range(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..legacy_slots,
            Duration::ZERO,
        )
        .expect_err("zero startup budget must refuse legacy empty locks");
        assert!(
            err_empty.contains("budget"),
            "refusal must explain startup budget expiry: {err_empty}"
        );
        for slot in 0..legacy_slots {
            let lock_path = locks
                .path()
                .join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock"));
            assert_eq!(
                std::fs::read(&lock_path).expect("read legacy lock"),
                b"",
                "refused legacy lock must not be overwritten"
            );
        }

        let mut planted = Vec::new();
        for slot in 0..legacy_slots {
            let seg = segments
                .path()
                .join(format!("{}seg.shm_state", resim_namespace_prefix(slot)));
            std::fs::write(&seg, b"").expect("plant legacy segment");
            planted.push(seg);
        }
        let err_with_segs = claim_and_reclaim_resim_slot_in_range(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..legacy_slots,
            Duration::ZERO,
        )
        .expect_err("zero startup budget must refuse legacy empty locks with segments");
        assert!(
            err_with_segs.contains("budget"),
            "refusal must explain startup budget expiry: {err_with_segs}"
        );
        for seg in &planted {
            assert!(seg.exists(), "budget-refused slot must preserve segment");
        }
    }

    #[test]
    fn legacy_empty_locks_share_one_bounded_segment_scan() {
        use std::cell::Cell;

        struct CountingScanner {
            scan_all_calls: Cell<usize>,
            count_slot_calls: Cell<usize>,
            plant_on_confirm: Option<(u32, PathBuf)>,
            force_budget_exhausted: bool,
        }

        impl LegacySegmentScanOps for CountingScanner {
            fn scan_all(
                &self,
                segment_dir: Option<&Path>,
                started: Instant,
                budget: Duration,
            ) -> Result<BTreeMap<u32, u64>, SegmentScanError> {
                self.scan_all_calls.set(self.scan_all_calls.get() + 1);
                if self.force_budget_exhausted {
                    return Err(SegmentScanError::BudgetExhausted);
                }
                RealLegacySegmentScanOps.scan_all(segment_dir, started, budget)
            }

            fn count_slot(
                &self,
                segment_dir: Option<&Path>,
                slot: u32,
                started: Instant,
                budget: Duration,
            ) -> Result<u64, SegmentScanError> {
                self.count_slot_calls.set(self.count_slot_calls.get() + 1);
                if let Some((target_slot, ref seg_path)) = self.plant_on_confirm {
                    if slot == target_slot {
                        std::fs::write(seg_path, b"").expect("plant racing segment");
                    }
                }
                RealLegacySegmentScanOps.count_slot(segment_dir, slot, started, budget)
            }
        }

        let root = IsolatedRoot::mint("rslotshare");

        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let mut planted = Vec::new();
        for slot in 0..20u32 {
            let lock_path = locks
                .path()
                .join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock"));
            std::fs::write(&lock_path, b"").expect("write legacy lock");
            let seg = segments
                .path()
                .join(format!("{}seg.shm_state", resim_namespace_prefix(slot)));
            std::fs::write(&seg, b"").expect("plant segment");
            planted.push(seg);
        }
        let scanner = CountingScanner {
            scan_all_calls: Cell::new(0),
            count_slot_calls: Cell::new(0),
            plant_on_confirm: None,
            force_budget_exhausted: false,
        };
        let claimed = claim_and_reclaim_resim_slot_with_scanner(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..21,
            Duration::from_secs(10),
            &scanner,
        )
        .expect("fresh slot 20 claimed after skipping 20 legacy locks");
        assert_eq!(claimed.slot, 20);
        assert_eq!(
            scanner.scan_all_calls.get(),
            1,
            "all 20 legacy empty locks must share one segment directory scan"
        );
        assert_eq!(scanner.count_slot_calls.get(), 0);
        for seg in &planted {
            assert!(seg.exists(), "legacy segment must remain intact");
        }
        drop(claimed);

        let locks_b = tempfile::tempdir().expect("lock dir b");
        let segments_b = tempfile::tempdir().expect("segment dir b");
        for slot in 0..2u32 {
            std::fs::write(
                locks_b
                    .path()
                    .join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock")),
                b"",
            )
            .expect("write legacy lock");
        }
        let seg0 = segments_b
            .path()
            .join(format!("{}seg.shm_state", resim_namespace_prefix(0)));
        std::fs::write(&seg0, b"").expect("plant slot 0 segment");
        let scanner_b = CountingScanner {
            scan_all_calls: Cell::new(0),
            count_slot_calls: Cell::new(0),
            plant_on_confirm: None,
            force_budget_exhausted: false,
        };
        let claimed_b = claim_and_reclaim_resim_slot_with_scanner(
            &root.config(),
            locks_b.path(),
            Some(segments_b.path()),
            0..2,
            Duration::from_secs(10),
            &scanner_b,
        )
        .expect("clean legacy slot 1 claimed");
        assert_eq!(claimed_b.slot, 1);
        assert_eq!(scanner_b.scan_all_calls.get(), 1);
        assert_eq!(scanner_b.count_slot_calls.get(), 1);
        assert!(seg0.exists(), "slot 0 segment must remain intact");
        drop(claimed_b);

        let locks_c = tempfile::tempdir().expect("lock dir c");
        let segments_c = tempfile::tempdir().expect("segment dir c");
        std::fs::write(locks_c.path().join("cer_resim_00000000.lock"), b"")
            .expect("write legacy lock 0");
        let scanner_c = CountingScanner {
            scan_all_calls: Cell::new(0),
            count_slot_calls: Cell::new(0),
            plant_on_confirm: None,
            force_budget_exhausted: false,
        };
        let claimed_c = claim_and_reclaim_resim_slot_with_scanner(
            &root.config(),
            locks_c.path(),
            Some(segments_c.path()),
            0..2,
            Duration::from_secs(10),
            &scanner_c,
        )
        .expect("clean legacy slot 0 claimed");
        assert_eq!(claimed_c.slot, 0);
        assert_eq!(scanner_c.scan_all_calls.get(), 1);
        assert_eq!(scanner_c.count_slot_calls.get(), 0);
        drop(claimed_c);

        let locks_d = tempfile::tempdir().expect("lock dir d");
        let segments_d = tempfile::tempdir().expect("segment dir d");
        for slot in 0..2u32 {
            std::fs::write(
                locks_d
                    .path()
                    .join(format!("{RESIM_NAMESPACE_MARKER}{slot:08x}.lock")),
                b"",
            )
            .expect("write legacy lock");
        }
        let seg_d0 = segments_d
            .path()
            .join(format!("{}seg.shm_state", resim_namespace_prefix(0)));
        std::fs::write(&seg_d0, b"").expect("plant slot 0 segment");
        let seg_d1 = segments_d
            .path()
            .join(format!("{}race.shm_state", resim_namespace_prefix(1)));
        let scanner_d = CountingScanner {
            scan_all_calls: Cell::new(0),
            count_slot_calls: Cell::new(0),
            plant_on_confirm: Some((1, seg_d1.clone())),
            force_budget_exhausted: false,
        };
        let claimed_d = claim_and_reclaim_resim_slot_with_scanner(
            &root.config(),
            locks_d.path(),
            Some(segments_d.path()),
            0..3,
            Duration::from_secs(10),
            &scanner_d,
        )
        .expect("raced slot 1 skipped and slot 2 claimed");
        assert_eq!(claimed_d.slot, 2);
        assert_eq!(scanner_d.scan_all_calls.get(), 1);
        assert_eq!(scanner_d.count_slot_calls.get(), 1);
        assert!(seg_d0.exists());
        assert!(seg_d1.exists(), "racing legacy segment must be preserved");
        drop(claimed_d);

        let not_a_dir = locks_d.path().join("regular_file_not_a_dir");
        std::fs::write(&not_a_dir, b"x").expect("write non-dir");
        let scanner_e = CountingScanner {
            scan_all_calls: Cell::new(0),
            count_slot_calls: Cell::new(0),
            plant_on_confirm: None,
            force_budget_exhausted: false,
        };
        let err_e = claim_and_reclaim_resim_slot_with_scanner(
            &root.config(),
            locks_d.path(),
            Some(&not_a_dir),
            0..2,
            Duration::from_secs(10),
            &scanner_e,
        )
        .expect_err("non-directory segment_dir must fail closed");
        assert!(
            err_e.contains("segment directory could not be inspected"),
            "{err_e}"
        );
        assert_eq!(scanner_e.scan_all_calls.get(), 1);

        let scanner_f = CountingScanner {
            scan_all_calls: Cell::new(0),
            count_slot_calls: Cell::new(0),
            plant_on_confirm: None,
            force_budget_exhausted: true,
        };
        let err_f = claim_and_reclaim_resim_slot_with_scanner(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..20,
            Duration::from_secs(10),
            &scanner_f,
        )
        .expect_err("budget exhaustion must refuse all legacy locks");
        assert!(err_f.contains("budget"), "{err_f}");
        assert_eq!(scanner_f.scan_all_calls.get(), 1);
        assert_eq!(scanner_f.count_slot_calls.get(), 0);
    }

    #[test]
    fn bounded_segment_scan_stops_early_when_budget_expires_mid_directory() {
        let dir = tempfile::tempdir().expect("segment dir");
        for i in 0..64u32 {
            let name = format!("unrelated_entry_{i:03}.tmp");
            std::fs::write(dir.path().join(name), b"").expect("write entry");
        }
        std::fs::write(
            dir.path()
                .join(format!("{}seg.shm_state", resim_namespace_prefix(0))),
            b"",
        )
        .expect("write slot segment");

        let mut checks_all = 0usize;
        let res_all = scan_all_slot_segments_bounded(Some(dir.path()), || {
            checks_all += 1;
            checks_all >= 5
        });
        assert_eq!(res_all, Err(SegmentScanError::BudgetExhausted));
        assert_eq!(
            checks_all, 5,
            "scan_all must stop immediately on budget expiry"
        );

        let mut checks_one = 0usize;
        let res_one = count_slot_segments_bounded(Some(dir.path()), 0, || {
            checks_one += 1;
            checks_one >= 5
        });
        assert_eq!(res_one, Err(SegmentScanError::BudgetExhausted));
        assert_eq!(
            checks_one, 5,
            "count_slot must stop immediately on budget expiry"
        );

        let not_a_dir = dir.path().join("unrelated_entry_000.tmp");
        let mut pre_checks = 0usize;
        let res_pre = scan_all_slot_segments_bounded(Some(&not_a_dir), || {
            pre_checks += 1;
            true
        });
        assert_eq!(res_pre, Err(SegmentScanError::BudgetExhausted));
        assert_eq!(pre_checks, 1);

        let full = scan_all_slot_segments_bounded(Some(dir.path()), || false)
            .expect("unexpired scan succeeds");
        assert_eq!(full.get(&0), Some(&1));
        assert_eq!(full.len(), 1);
    }

    #[test]
    fn registry_walk_panic_is_contained_in_report_only_remove_and_reclaim() {
        struct PanickingOps;
        impl ReclaimWalkOps for PanickingOps {
            fn list_node_count(&self, _ix_config: &Config) -> Result<u64, String> {
                run_guarded_registry_walk(|| -> Result<u64, String> {
                    panic!("stray filename in post-sweep walk");
                })
            }

            fn sweep_bounded(
                &self,
                _ix_config: &Config,
                _budget: Duration,
            ) -> cerulion_core::transport::dead_node_sweep::BoundedCleanup {
                cerulion_core::transport::dead_node_sweep::BoundedCleanup::default()
            }
        }
        impl RegistryWalkOps for PanickingOps {
            fn count_nodes(&self, _ix_config: &Config) -> Result<NodeCounts, String> {
                run_guarded_registry_walk(|| -> Result<NodeCounts, String> {
                    panic!("stray filename in report-only walk");
                })
            }

            fn sweep_unbounded(
                &self,
                _ix_config: &Config,
            ) -> Result<crate::ipc_cleanup::CleanupReport, String> {
                run_guarded_registry_walk(
                    || -> Result<crate::ipc_cleanup::CleanupReport, String> {
                        panic!("stray filename in unbounded sweep");
                    },
                )
            }
        }

        let root = IsolatedRoot::mint("rslotpanic");
        let locks = tempfile::tempdir().expect("lock dir");
        let segments = tempfile::tempdir().expect("segment dir");
        let lock_path = locks.path().join("cer_resim_00000000.lock");
        let owner = SlotOwnerRecord::from_config(&root.config());
        std::fs::write(
            &lock_path,
            serde_json::to_vec(&owner).expect("encode owner"),
        )
        .expect("write owner lock");
        let seg = segments
            .path()
            .join(format!("{}seg.shm_state", resim_namespace_prefix(0)));
        std::fs::write(&seg, b"").expect("plant segment");

        let report_only = sweep_resim_slot_range_with_ops(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..1,
            SweepMode::ReportOnly,
            None,
            &PanickingOps,
        );
        assert_eq!(report_only.registry_errors, 1, "{report_only:?}");
        assert!(!report_only.nodes_converged());
        assert!(
            report_only
                .errors
                .iter()
                .any(|e| e.contains("stray filename in report-only walk")),
            "{:?}",
            report_only.errors
        );
        assert!(seg.exists());

        let bounded_remove = sweep_resim_slot_range_with_ops(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..1,
            SweepMode::Remove,
            Some(Duration::from_secs(5)),
            &PanickingOps,
        );
        assert_eq!(bounded_remove.registry_errors, 1, "{bounded_remove:?}");
        assert!(!bounded_remove.nodes_converged());
        assert!(
            bounded_remove
                .errors
                .iter()
                .any(|e| e.contains("stray filename in post-sweep walk")),
            "{:?}",
            bounded_remove.errors
        );
        assert!(seg.exists(), "panicked walk must not remove segments");

        let unbounded_remove = sweep_resim_slot_range_with_ops(
            &root.config(),
            locks.path(),
            Some(segments.path()),
            0..1,
            SweepMode::Remove,
            None,
            &PanickingOps,
        );
        assert_eq!(unbounded_remove.registry_errors, 2, "{unbounded_remove:?}");
        assert!(!unbounded_remove.nodes_converged());
        assert!(
            unbounded_remove
                .errors
                .iter()
                .any(|e| e.contains("stray filename in unbounded sweep")),
            "{:?}",
            unbounded_remove.errors
        );
        assert!(
            seg.exists(),
            "panicked unbounded sweep must not remove segments"
        );

        let ix = resim_ix_config(&root.config(), 0).expect("slot 0 config");
        let reclaim = reclaim_resim_slot_with_ops(
            &ix,
            0,
            Some(segments.path()),
            Duration::from_secs(5),
            &PanickingOps,
        );
        let refusal = reclaim.refusal().expect("panicked reclaim refuses slot");
        assert!(
            refusal.contains("stray filename in post-sweep walk"),
            "{refusal}"
        );
        assert!(seg.exists(), "panicked reclaim must not remove segments");
    }

    #[test]
    fn every_node_list_call_in_resim_slots_goes_through_guarded_helper() {
        let src: String = include_str!("resim_slots.rs")
            .lines()
            .map(|l| match l.find("//") {
                Some(i) => &l[..i],
                None => l,
            })
            .collect::<Vec<_>>()
            .join("\n");
        let production_src = src
            .split("mod tests {")
            .next()
            .expect("resim_slots production source");
        assert_eq!(
            production_src.matches("Node::<CerService>::list(").count(),
            0,
            "cli_engine resim_slots.rs delegates all Node::list walks to cerulion_core::resim_slots::list_nodes_guarded"
        );
        assert_eq!(
            production_src
                .matches("sweep_dead_nodes_with_config(")
                .count(),
            1,
            "all unbounded dead-node sweeps in resim_slots.rs must route through the guarded helper"
        );
        assert!(
            production_src.contains("list_nodes_guarded"),
            "resim_slots.rs must route node listings through cerulion_core::resim_slots::list_nodes_guarded"
        );
        assert!(
            production_src.contains("fn sweep_dead_nodes_guarded("),
            "resim_slots.rs must define sweep_dead_nodes_guarded"
        );
        let global_fn = production_src
            .split("pub fn sweep_resim_slots_global(")
            .nth(1)
            .expect("sweep_resim_slots_global exists");
        let catch_pos = global_fn
            .find("catch_unwind(")
            .expect("sweep_resim_slots_global wraps in catch_unwind");
        let config_pos = global_fn
            .find("Config::global_config()")
            .expect("sweep_resim_slots_global resolves global config");
        assert!(
            catch_pos < config_pos,
            "Config::global_config() must stay inside catch_unwind"
        );
    }

    #[cfg(target_os = "macos")]
    #[test]
    fn core_macos_segment_dir_matches_shm_state_directory() {
        assert_eq!(
            cerulion_core::resim_slots::SEGMENT_NAME_DIR,
            Some(crate::shm_state::SHM_STATE_DIRECTORY),
            "cerulion_core::resim_slots macOS segment dir must match shm_state::SHM_STATE_DIRECTORY"
        );
    }
}
