// SPDX-License-Identifier: AGPL-3.0-only
//! Caps the default slice ceiling of large-message rmw topics so the
//! publisher data segments of one process fit a small virtual address space.
//!
//! A publisher's data segment reserves one slice-ceiling-sized slot per pool
//! entry: max_subscribers * (subscriber buffer + borrowed samples) + retained
//! history + loaned samples. The reservation is demand-paged, so it costs
//! virtual address space, and every process that subscribes maps every
//! publisher's segment too. On a kernel whose user address space is 39 bits
//! (512 GiB), or under a bounded RLIMIT_AS, a few dozen 128 MiB publishers
//! exhaust it and publisher creation fails.
//!
//! Every function here is pure. The caller passes the budget from
//! cerulion_core::transport::usable_address_space_bytes, read once on a cold
//! path. Nothing here runs per publish.
//!
//! The slice ceiling is a per-publisher port setting
//! (initial_max_slice_len), not a service requirement, so endpoints of one
//! topic in processes with different caps still attach to each other.

use cerulion_core::wire::MaxSliceLen;

/// Large-message publishers one process is sized to hold.
pub(crate) const LARGE_PUBLISHERS_SIZED_FOR: u64 = 32;

/// Share of the budget left for everything that is not a publisher data
/// segment (libraries, heap, stacks, event segments, a subscriber's own
/// mappings): half.
const BUDGET_SHARE_DIVISOR: u64 = 2;

/// Slots in one large-message publisher's data segment, worst case at the
/// rmw defaults: 8 subscriber slots * (16 buffer + 4 borrowed) + 12 history
/// + 4 loaned = 176.
const WORST_SLOTS_PER_PUBLISHER: u64 = 176;

/// The smallest ceiling a cap produces: the 16 MiB tier.
const MIN_CAPPED_SLICE: u32 = 16 * 1024 * 1024;

const MIB: u64 = 1024 * 1024;

/// A slice ceiling after the address-space cap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct CappedSlice {
    /// The ceiling to use.
    pub(crate) slice_len: MaxSliceLen,
    /// The ceiling before the cap, for the warning and for the subscriber
    /// floor, which stays derived from the uncapped ceiling so a smaller
    /// slice never raises the subscriber slot count.
    pub(crate) uncapped: MaxSliceLen,
}

impl CappedSlice {
    /// Whether the cap reduced the ceiling.
    pub(crate) fn was_capped(self) -> bool {
        self.slice_len != self.uncapped
    }
}

/// The largest slice ceiling, in whole MiB, at which
/// LARGE_PUBLISHERS_SIZED_FOR publisher segments fit in half of budget.
/// None when budget is unknown.
pub(crate) fn slice_ceiling_cap_for_budget(budget: Option<u64>) -> Option<u32> {
    let budget = budget?;
    let per_publisher = budget / BUDGET_SHARE_DIVISOR / LARGE_PUBLISHERS_SIZED_FOR;
    let slice = per_publisher / WORST_SLOTS_PER_PUBLISHER / MIB * MIB;
    Some(u32::try_from(slice.max(u64::from(MIN_CAPPED_SLICE))).unwrap_or(u32::MAX))
}

/// Apply the address-space cap to a resolved slice ceiling.
///
/// explicit_override is true when CERULION_RMW_SLICE_CEILING names the
/// type; an explicit override is returned unchanged. A ceiling at or below
/// the cap, an unknown budget, and a budget large enough for the default
/// (every 42-bit and wider address space at the 128 MiB tier) all return the
/// ceiling unchanged.
pub(crate) fn cap_slice_ceiling(
    resolved: MaxSliceLen,
    explicit_override: bool,
    budget: Option<u64>,
) -> CappedSlice {
    let unchanged = CappedSlice {
        slice_len: resolved,
        uncapped: resolved,
    };
    if explicit_override {
        return unchanged;
    }
    let Some(cap) = slice_ceiling_cap_for_budget(budget) else {
        return unchanged;
    };
    if resolved.get() <= cap {
        return unchanged;
    }
    match MaxSliceLen::try_new(cap) {
        Some(slice_len) => CappedSlice {
            slice_len,
            uncapped: resolved,
        },
        None => unchanged,
    }
}

/// The one warning emitted per process when a default ceiling is capped: the
/// detected limit, the default, the capped value, and how to override it.
pub(crate) fn capped_slice_warning(capped: CappedSlice, budget: Option<u64>) -> String {
    format!(
        "rmw slice ceiling capped: this process can map {} bytes of virtual address space          (the kernel user address size, or a lower RLIMIT_AS), so default slice ceilings above          {} bytes are reduced to fit; the first capped topic went from {} to {} bytes. Messages          larger than a topic's capped ceiling are refused. To keep a larger ceiling for a type,          set CERULION_RMW_SLICE_CEILING=<pkg/Type>:<bytes>, which is never capped. Later capped          topics in this process are not logged.",
        budget.map_or_else(|| "an unknown number of".to_string(), |b| b.to_string()),
        capped.slice_len.get(),
        capped.uncapped.get(),
        capped.slice_len.get(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    const MIB_U32: u32 = 1024 * 1024;
    const HUGE: MaxSliceLen = MaxSliceLen::const_new(128 * MIB_U32);
    const LARGE: MaxSliceLen = MaxSliceLen::const_new(16 * MIB_U32);

    #[test]
    fn cap_table_by_budget() {
        // budget, expected cap in bytes (None = unknown budget)
        let rows: [(Option<u64>, Option<u32>); 9] = [
            (None, None),
            (Some(1 << 56), Some(6_100_805 * MIB_U32)),
            (Some(1 << 48), Some(23_831 * MIB_U32)),
            (Some(1 << 47), Some(11_915 * MIB_U32)),
            (Some(1 << 42), Some(372 * MIB_U32)),
            (Some(1 << 39), Some(46 * MIB_U32)),
            // a 47-bit host under a 512 GiB RLIMIT_AS behaves as 39-bit
            (Some(512 * 1024 * MIB_U32 as u64), Some(46 * MIB_U32)),
            (Some(1 << 36), Some(16 * MIB_U32)),
            (Some(0), Some(16 * MIB_U32)),
        ];
        for (budget, expect) in rows {
            assert_eq!(
                slice_ceiling_cap_for_budget(budget),
                expect,
                "budget {budget:?}"
            );
        }
    }

    #[test]
    fn defaults_on_42_bit_and_wider_address_spaces_are_unchanged() {
        for budget in [
            None,
            Some(1 << 42),
            Some(1 << 47),
            Some(1 << 48),
            Some(1 << 56),
        ] {
            for slice in [HUGE, LARGE, MaxSliceLen::const_new(4 * MIB_U32)] {
                let out = cap_slice_ceiling(slice, false, budget);
                assert_eq!(out.slice_len, slice, "budget {budget:?}");
                assert!(!out.was_capped());
            }
        }
    }

    #[test]
    fn a_39_bit_budget_caps_the_128_mib_tier_to_46_mib() {
        let out = cap_slice_ceiling(HUGE, false, Some(1 << 39));
        assert_eq!(out.slice_len.get(), 46 * MIB_U32);
        assert_eq!(out.uncapped, HUGE);
        assert!(out.was_capped());
        // the 16 MiB tier is below the cap and stays
        assert!(!cap_slice_ceiling(LARGE, false, Some(1 << 39)).was_capped());
    }

    #[test]
    fn an_explicit_override_is_never_capped() {
        let wide = MaxSliceLen::const_new(256 * MIB_U32);
        for slice in [HUGE, wide] {
            let out = cap_slice_ceiling(slice, true, Some(1 << 39));
            assert_eq!(out.slice_len, slice);
            assert!(!out.was_capped());
        }
    }

    #[test]
    fn capped_publishers_fit_the_budget() {
        let budget = 1_u64 << 39;
        let cap = u64::from(cap_slice_ceiling(HUGE, false, Some(budget)).slice_len.get());
        let total = LARGE_PUBLISHERS_SIZED_FOR * WORST_SLOTS_PER_PUBLISHER * cap;
        assert!(
            total <= budget / 2,
            "{total} bytes exceeds half of {budget}"
        );
        // and today's default does not fit 32 publishers in 512 GiB
        assert!(
            LARGE_PUBLISHERS_SIZED_FOR * WORST_SLOTS_PER_PUBLISHER * u64::from(HUGE.get()) > budget
        );
    }

    #[test]
    fn warning_names_limit_default_capped_value_and_override() {
        let out = cap_slice_ceiling(HUGE, false, Some(1 << 39));
        let text = capped_slice_warning(out, Some(1 << 39));
        assert!(
            text.contains("can map 549755813888 bytes of virtual address space"),
            "{text}"
        );
        assert!(
            text.contains("default slice ceilings above 48234496 bytes"),
            "{text}"
        );
        assert!(text.contains("from 134217728 to 48234496 bytes"), "{text}");
        assert!(text.contains("CERULION_RMW_SLICE_CEILING"), "{text}");
    }
}
