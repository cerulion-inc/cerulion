// SPDX-License-Identifier: AGPL-3.0-only
//! Singleton TransportManager owning the iceoryx2 Node.
//!
//! Runtime internals, not node-author API. The graph runtime creates one
//! publisher or subscriber per port from the graph file and hands them to
//! the node; inside `tick` a node reads and writes `self.<port>` and never
//! sees a `TransportManager`, a publisher or a subscriber.
//!
//! # Design
//!
//! One iceoryx2 `Node` per process (Principle #8). The `TransportManager` owns this
//! node and provides factory methods for creating publishers and subscribers.
//!
//! # Two Services Per Topic
//!
//! Each topic creates two iceoryx2 services:
//! - `{topic}/data` — `publish_subscribe::<[u8]>()` for message data
//! - `{topic}/event` — `event()` for bidirectional notification signaling
//!
//! Both publisher and subscriber create Notifier + Listener on the same event
//! service. The `PubSubEvent` discriminant carries direction.
//!
//! # Service Name Limits
//!
//! iceoryx2 limits service names to 255 characters. Since we append `/data` (5 chars)
//! and `/event` (6 chars), topic names are limited to 249 characters —
//! INCLUDING the canonical leading slash, so the
//! `{prefix}/{node}/{output}` body has 248 usable characters.

pub mod accumulate;
pub mod adaptive_sizer;
pub mod bounded_view;
pub mod bridge;
pub mod carrier;
pub mod cerulion_q;
pub mod dead_node_sweep;
pub mod demand_authorizer;
pub mod discovery;
pub(crate) mod drain_clip_latch;
pub mod egress_scope;
pub(crate) mod egress_send;
pub mod events;
pub mod failure_regime_latch;
pub mod fill_from;
pub mod frame_drop_latch;
pub mod gateway;
pub mod hosted_runs;
pub mod ingress_build;
pub mod input_view;
pub mod kind;
pub mod liveness;
pub(crate) mod marker_teardown;
pub mod mirror_origin;
pub mod mirror_registry;
pub mod network;
pub mod notify_delivery_latch;
pub mod output_discard_latch;
pub mod output_proxy;
#[doc(hidden)]
pub mod plugin_lease;
pub mod publisher;
pub mod reg_channel;
pub mod rmw_graph_registry;
pub mod run_artifacts;
pub mod run_registry;
pub mod service;
pub(crate) mod shm_guard;
mod shm_sample;
pub mod subscriber;
pub mod team_auth;
#[cfg(any(test, feature = "test-helpers"))]
pub mod test_ca;
pub mod uds_write;
pub mod wire_header_attribute;

pub use kind::{TransportKind, TRANSPORT_KIND};
pub use marker_teardown::TeardownWait;
#[doc(hidden)]
pub use shm_guard::{shm_pool_advice_scans_run, shm_safety_checks_run};

use std::sync::{Arc, OnceLock};
// Only the test-only `LivelinessCleaner` invocation
// counter uses these — cfg-gate the import so production builds stay free of
// the atomic AND of an unused-import error.
#[cfg(any(test, feature = "test-helpers"))]
use std::sync::atomic::{AtomicU64, Ordering};

use iceoryx2::node::Node;
use iceoryx2::prelude::*;

// THE transport Service type. The default uses cross-process shared memory;
// `local-transport` selects process-local storage with thread-safe ports.
// Under `local-transport` nothing maps shared memory, so every shm-safety
// check and pool advice (`check_and_warn_shm_safety`,
// `advise_shm_pools_no_hugepage`) no-ops instead of warning about pools that
// cannot exist.
#[cfg(not(feature = "local-transport"))]
pub(crate) use iceoryx2::service::ipc_threadsafe::Service as CerService;
#[cfg(feature = "local-transport")]
pub(crate) use iceoryx2::service::local_threadsafe::Service as CerService;

/// A topic's data-service factory on [`CerService`].
pub(crate) type DataServiceFactory =
    iceoryx2::service::port_factory::publish_subscribe::PortFactory<CerService, [u8], ()>;

/// The `event_id_max_value` EVERY Cerulion event service is created with.
///
/// The highest `EventId` the transport mints is
/// `PubSubEvent::PublisherDisconnected` (6), and iceoryx2's default ceiling is
/// 255. The ceiling sizes a shared-memory counting bitset that a listener walks
/// entry by entry on every wait, so the default charges each wait 256 atomic
/// read-modify-writes to carry 7 ids. Sized from the event enum itself, so a
/// new variant moves the ceiling with it.
///
/// A service is created with the ceiling of whichever process gets there first,
/// and an open only fails when the EXISTING ceiling is below the one requested,
/// so every creation site in the transport passes this and none may be left
/// out: one uncapped creator restores the 255-wide walk for every later opener.
/// `event_services_are_created_with_the_event_id_ceiling` pins that.
const CERULION_MAX_EVENT_ID: usize = crate::transport::events::PubSubEvent::MAX_ID;

use crate::clock::{Clock, RealClock};
use crate::error::{NodeNameRefusal, TransportError, TransportResult};
use crate::message::ShmMessage;
use crate::wire::{MaxSliceLen, WireHeader};
use bridge::TopicBridgeManager;
use network::{IngressInjector, NetworkConfig, NetworkManager};
use publisher::{CerulionPublisher, CerulionPublisherConfig};
use subscriber::{CerulionSubscriber, DataOnlySubscriber};

/// Maximum topic name length (255 - "/event" suffix = 249).
pub(crate) const MAX_TOPIC_LEN: usize = 249;

/// Refuse node/transport startup when this process's iceoryx2 build lacks
/// Android shared-memory support (stock iceoryx2 has no `shm_open` on
/// bionic). No-op off Android. `pub` because a hand-written `--raw-ffi`
/// cdylib links its own `cerulion_core` copy: its own PAL is the one that
/// must be probed, and this is the call the generated template makes.
/// Android-facing, stability-exempt.
#[inline]
pub fn refuse_unsupported_android_shm(node_name: &str) -> TransportResult<()> {
    #[cfg(feature = "local-transport")]
    let _ = node_name;

    #[cfg(not(feature = "local-transport"))]
    {
        #[cfg(target_os = "android")]
        {
            static SHM_SUPPORTED: OnceLock<bool> = OnceLock::new();
            let supported = *SHM_SUPPORTED.get_or_init(|| {
                // SAFETY: the probe name is NUL-terminated and static; `close` receives
                // only a nonnegative descriptor returned by `shm_open`.
                unsafe {
                    let fd = iceoryx2_pal_posix::posix::shm_open(
                        b"/cerulion_shm_probe\0".as_ptr().cast(),
                        iceoryx2_pal_posix::posix::O_RDONLY,
                        0,
                    );
                    if fd >= 0 {
                        let _ = iceoryx2_pal_posix::posix::close(fd);
                        true
                    } else {
                        iceoryx2_pal_posix::posix::Errno::get()
                            != iceoryx2_pal_posix::posix::Errno::ENOSYS
                    }
                }
            });
            if !supported {
                return Err(TransportError::NodeCreation {
                    node_name: node_name.to_owned(),
                    reason:
                        "the binary links an iceoryx2 build without Android shared-memory support; \
                         build the workspace with the iceoryx2 fork [patch.crates-io] block \
                         (see docs/android.md)"
                            .to_owned(),
                });
            }
        }

        #[cfg(not(target_os = "android"))]
        let _ = node_name;
    }

    Ok(())
}

/// Maximum concurrent clients (publishers) on a service REQUEST topic.
///
/// Every client of a service publishes to the single shared
/// `svc/{service}/request` topic, so iceoryx2's default `max_publishers`
/// (2) fails the THIRD client's `PublisherCreation` (MoveIt hits
/// `/get_planning_scene` from rviz + move_group + planners). 16 covers
/// MoveIt-scale fan-in with headroom. Applied ONLY to request topics —
/// graph topics keep iceoryx2's single-writer-friendly defaults and reply
/// topics are single-server-writer (see
/// [`TopicServiceConfig::for_service_request`] /
/// [`TopicServiceConfig::for_service_reply`]).
const MAX_SERVICE_REQUEST_CLIENTS: usize = 16;

/// Default subscriber buffer size (number of samples).
const DEFAULT_SUBSCRIBER_BUFFER_SIZE: usize = 16;

/// The iceoryx2 0.9.1 service default for
/// `subscriber_max_borrowed_samples` (the per-connection sample-borrow
/// ceiling). Pinned because [`SUBSCRIBER_MAX_BORROWED_HELD`] budgets exactly
/// one above it. The drift-guard test
/// `non_trigger_hold_iox2_test::iceoryx2_default_borrowed_samples_is_two`
/// reads the value back off a freshly-created default service, so an upstream
/// iceoryx2 default bump fails loudly instead of silently under-provisioning
/// the held-sample headroom.
pub(crate) const ICEORYX2_DEFAULT_BORROWED_SAMPLES: usize = 2;

/// `subscriber_max_borrowed_samples` provisioned on a topic that
/// feeds a non-trigger latest-value input of a macro snapshot consumer.
/// Such a consumer HOLDS the last-delivered sample across steps, so its
/// per-connection borrow peak during a multi-sample burst is held(1) +
/// latest(1) + receive-transient(1) = 3 — one above the iceoryx2 default
/// of 2. Defined as `default + 1` so the "held + latest + transient =
/// default + 1" rationale is self-documenting (and tracks the default if it
/// ever changes, guarded by the drift-guard test). Armed as an open
/// requirement ONLY on snapshot-source topics and on the source topics of
/// `consume = latest` trigger inputs, whose unread frozen frame is held the
/// same way (see [`TopicServiceConfig::subscriber_max_borrowed_samples`]); a
/// topic the graph owns is CREATED at it as a floor. Public so a runtime that
/// creates a topic before the graph that reads it (the Android embedded
/// runtime's app publishers) can create it at the same floor through
/// [`TopicServiceConfig::create_borrow_floor`].
pub const SUBSCRIBER_MAX_BORROWED_HELD: usize = ICEORYX2_DEFAULT_BORROWED_SAMPLES + 1;

/// Drift-guard hook (test-only): iceoryx2's LIVE create-default
/// `max_subscribers` for a publish-subscribe service — the subscriber cap a
/// service gets when it is created with NO explicit subscriber requirement,
/// which is exactly what a consumer-first worker's create-or-open leg mints
/// (the under-provisioned service a later producer worker dies opening).
///
/// Read from the SAME resolved config every default-namespace
/// [`TransportManager`] node is built from (`Config::global_config()`, which
/// falls back to iceoryx2's compiled-in default only when no config file is
/// found), so BOTH drift classes surface: an iceoryx2 upgrade changing the
/// compiled-in default, AND a local/CI config file overriding it.
///
/// Tests that must state the number as a literal — `cerulion_cli`'s
/// `mp_consumer_first_spawn_e2e_test`, whose entire discriminator is a CROSSING
/// of this cap — assert their mirror against this accessor, so a stale mirror
/// fails LOUDLY instead of quietly measuring something else. There is no public
/// iceoryx2 constant for it, hence the accessor rather than a `const`.
#[cfg(any(test, feature = "test-helpers"))]
#[must_use]
pub fn iceoryx2_default_max_subscribers() -> usize {
    iceoryx2::config::Config::global_config()
        .defaults
        .publish_subscribe
        .max_subscribers
}

/// The per-tap held-BATCH budget — how many owned samples one
/// recorded tap accumulates before an at-budget flush hands the batch off to be
/// written. This is the pre-writer-thread held budget (`8 - 1 = 7`), so the flush
/// cadence — hence the bag's chunk boundaries — is UNCHANGED by the writer-thread
/// pivot (a quiet, no-stall recording produces byte-identical chunks). bagd caps
/// its per-tap `held` Vec at this value regardless of the (larger) provisioned
/// borrow ceiling.
pub const RECORDING_TAP_HELD_BUDGET: usize = 7;

/// Peak concurrent in-flight held-batches per recorded tap once the
/// drain is decoupled from the writev. During a writer stall a tap's borrowed
/// SHM samples span up to THREE batches AT ONCE: the drain thread's batch being
/// filled (1) + the bounded hand-off channel (bound
/// [`RECORDING_WRITER_CHANNEL_BOUND`] = 1) + the writer thread's batch being
/// `writev`'d (1). Every [`OwnedInboundSample`](crate::transport::subscriber::OwnedInboundSample)
/// in all three pins one unit of the tap subscriber's borrow budget
/// simultaneously — hence the ceiling below is sized for their sum.
pub const RECORDING_WRITER_INFLIGHT_BATCHES: usize = 3;

/// The bounded drain→writer hand-off channel capacity (in whole
/// flush-batches). One queued batch plus the writer's in-flight batch lets the
/// writer fall a full flush behind a transient disk stall without the drain
/// blocking; a deeper channel would only raise the borrow ceiling (each queued
/// batch pins live SHM borrows) with no headroom the deep receive queue
/// does not already provide.
///
/// Defer-not-drop: kept at 1 deliberately. When this channel
/// fills, the drain does not DROP the batch — it RETAINS the frames in their
/// taps and retries next cycle (see `Recorder::flush_threaded` in cerulion_bagd),
/// so the deep receive queue (not this channel) is the real burst
/// absorber. Raising this bound would only add borrow-budget / apparent-SHM cost
/// (`RECORDING_SUBSCRIBER_MAX_BORROWED` scales with it) for no absorption the
/// receive queue does not already provide — measured on an x86 machine (humanoid @1MB,
/// 65 MB/s, 199 GB bag), defer-not-drop takes `dropped_unwritten` from ~2% of
/// frames to 0 with this bound unchanged.
pub const RECORDING_WRITER_CHANNEL_BOUND: usize = RECORDING_WRITER_INFLIGHT_BATCHES - 2;

/// The `subscriber_max_borrowed_samples` a topic is raised to
/// when it is RECORDED (`graph run --record`). The `bagd` recorder taps each
/// recorded topic as an EXTRA subscriber.
///
/// # The derivation, and why it does not describe the recorder
///
/// The arithmetic is [`RECORDING_TAP_HELD_BUDGET`] ×
/// [`RECORDING_WRITER_INFLIGHT_BATCHES`] + 1 = `7×3 + 1 = 22`.
/// It assumes a staged frame
/// stays a BORROWED shared-memory sample until its disk write finishes, so a
/// tap's live borrows span every concurrently in-flight batch at once, plus
/// one reserved for the `receive` in progress.
///
/// **That premise does not hold.** The recorder copies each payload into the
/// MCAP chunk arena at drain time and drops the sample inside the same loop, so
/// at most ONE borrow is live per tap at any instant, whatever the writer is
/// doing. The recorder is therefore affordable at any budget `>= 1` — which is
/// the point: the 71 `ros2 attach` bridge routes on a Go2 are provisioned by
/// their OWN producers at the stock 2, and no recording-side raise can
/// reach them.
///
/// The VALUE is deliberately 22 rather than what the recorder
/// needs, because the constant buys the recorder nothing and
/// shrinking it is not free of consequence: it is applied at SERVICE CREATION by
/// `graph run --record`, so it also sets the ceiling every OTHER subscriber of
/// that topic may request, and the pool slots it reserves are lazily
/// demand-paged so an unused raise costs no resident memory.
///
/// # Right-sizing was MEASURED, and the measurement said don't
///
/// Right-sizing is behaviour-visible, so it was measured
/// rather than argued, via `firehose_bench`'s `FH_BORROW` knob — which
/// sweeps the PRODUCER's `subscriber_max_borrowed_samples`, i.e. exactly what
/// this constant sets, without mutating the constant. At the bench's
/// discriminating shape (64 topics x 3000 Hz x 64 B = 17.5 MB/s), macOS desk,
/// three reps per budget, loss read as the conservation identity
/// (published - recorded):
///
/// | budget | rep 1 | rep 2 | rep 3 |
/// |--------|-------|-------|-------|
/// | 22     | 1.37% | 3.70% | 3.12% |
/// | 8      | 6.21% | 3.97% | 1.86% |
/// | 4      | 0.20% | 19.50%| 1.05% |
/// | 2      | 0.16% | 0.19% | 0.00% |
///
/// The ranges OVERLAP completely and the ordering is not even monotone — the
/// stock budget of 2 posted the best three runs of the sweep. The correct
/// reading is NOT "smaller is better"; it is that **the borrow budget is not
/// the binding term at this shape**, and that this shape sits at the desk's
/// saturation KNEE (past saturation, batching does not
/// help), which is precisely where a measurement is least able to resolve a
/// second-order term. A single run can show 32% at budget 2 and 0% at 22;
/// the repetitions show that is ambient load, not the budget. Nothing here
/// supports a reduction, so the value stays.
///
/// The bench also cannot see the reason that actually pins the FLOOR, because
/// it runs no consumers: this value is the ceiling every OTHER subscriber may
/// request, and a non-trigger latest-value (snapshot) input needs
/// `subscriber_max_borrowed_samples >= 3`. So 2 is unsafe outright on a
/// recorded topic a snapshot consumer reads, and 4 leaves exactly one slot
/// above that floor for the recorder's tap plus every introspection consumer.
///
/// To re-measure: run it on an idle machine, at a rate well INSIDE the
/// recorder's capability rather than at the knee, and with the floor as
/// the hard lower bound rather than 1.
///
/// Applied ONLY under `--record` (the zero-behavior-change firewall) — a
/// non-recording run never raises it, and because the recorder copies at drain
/// time, a tap whose service was NOT recording-provisioned records exactly like
/// one that was.
pub const RECORDING_SUBSCRIBER_MAX_BORROWED: usize =
    RECORDING_TAP_HELD_BUDGET * RECORDING_WRITER_INFLIGHT_BATCHES + 1;

/// The target receive-queue depth (`subscriber_max_buffer_size`) a
/// RECORDED topic's service ceiling is raised to under `graph run --record`, for
/// a small (typical control-loop) payload.
///
/// # The bug this fixes
///
/// bagd taps each recorded topic OPEN-ONLY, so its subscriber port inherits the
/// SERVICE ceiling as its queue depth (a `buffer_size: None` port resolves to
/// the service's `subscriber_max_buffer_size` — see
/// [`TransportManager::create_subscriber_open_only`]). At
/// the stock ceiling `DEFAULT_SUBSCRIBER_BUFFER_SIZE` (16), a transient bagd drain stall lets the
/// producer outrun the tap's 16-deep queue; iceoryx2 reclaims (drop-oldest) the
/// unread head BEFORE bagd's drain sees it. The frames vanish and bagd's
/// `dropped_unwritten` counter (which only counts post-pickup losses) stays 0,
/// so the bag finalizes "healthy" while silently missing frames. Measured:
/// an 8-core Jetson loses 1-6 frames on a single 200 Hz topic and
/// enough on a 7×~1 kHz-topic graph that replay cannot produce a verdict.
///
/// A 4096-deep tap queue turns a 16-frame stall budget into ~4096 frames — at
/// 1 kHz that is ~4 s of slack, at 200 Hz ~20 s — swamping any realistic
/// per-flush drain hiccup. (4096 rather than 1024:
/// only ~1 s of absorption at 1 kHz is too tight for
/// disk-stall-prone recorders like the Jetson.)
///
/// # SHM cost (justified)
///
/// iceoryx2 sizes a publisher's data-segment pool from the SERVICE ceiling ×
/// `max_subscribers` (each slot is a full `max_slice_len` bucket), so raising the
/// ceiling multiplies the APPARENT reservation. But iceoryx2 `Static` pools are
/// lazily demand-paged on Linux (reference: resident ≈ working set; the apparent
/// reservation is virtual address space, not RAM), so a deep queue costs almost
/// nothing resident on a healthy recording — only the frames actually in flight
/// fault in. The genuine cost is virtual-address-space / `RLIMIT_AS` pressure on
/// huge-`max_slice_len` topics, which [`recording_tap_buffer_depth`] bounds with
/// a per-topic scaling rule (see there).
///
/// # This depth is the `--record` HALF of a split contract
///
/// Everything above is about an EXPLICIT `graph run --record`, and there it
/// stands unchanged: a replay-grade recording is lossless-by-provisioning, and
/// this ceiling is what makes that true.
///
/// The always-on **window-only** Flashback recorder does NOT take this depth. It
/// runs on every serving graph whether or not anybody asked to record, so the
/// cost it has to bound is a STANDING one nobody opted into, and it opens its
/// taps through [`flashback_tap_buffer_depth`] instead — a byte budget over the
/// REAL slot size, floored at 2 and capped by the topic's own ceiling. What it
/// gives up is absorbance, and it gives it up out loud: the budget is a declared
/// knob and the resident cost is reported as `shm_pinned_bytes`.
///
/// The two are different recorders with different promises, and the choice is a
/// structural mode gate rather than a caller's discipline (see
/// [`TransportManager::create_data_only_subscriber_budgeted`]).
pub const RECORDING_TAP_BUFFER_DEPTH: usize = 4096;

/// The FLOOR of the per-topic scaled recording tap-queue depth
/// ([`recording_tap_buffer_depth`]). Even the largest-payload recorded topic
/// keeps at least this much tap queue so a realistic drain stall never silently
/// drops frames. 64 frames ≈ 64 ms at 1 kHz / 320 ms at 200 Hz — comfortably
/// above a per-flush hiccup (`DEFAULT_FLUSH_INTERVAL_MS` = 100 ms is the bagd
/// flush cadence, but a stall is a small multiple of that at worst).
pub const RECORDING_TAP_BUFFER_DEPTH_FLOOR: usize = 64;

/// The per-topic APPARENT-SHM budget the recording tap-depth scaling
/// rule holds the ceiling raise to — depth is scaled so `depth × max_slice_len ≤`
/// this (per subscriber slot; multiply by `max_subscribers` for the whole pool).
/// 1 GiB keeps a normal (≤ 256 KiB) topic at the full [`RECORDING_TAP_BUFFER_DEPTH`]
/// while scaling a multi-MiB camera topic down.
///
/// Raised from 256 MiB to 1 GiB (paired with the 1024 → 4096
/// [`RECORDING_TAP_BUFFER_DEPTH`] cap raise) to buy ~4× more drain-stall
/// absorption. The apparent-size cost is acceptable because iceoryx2 `Static`
/// SHM pools are LAZY / demand-paged on Linux AND macOS (measured:
/// resident ≈ working set — a 54.8 GiB apparent multi-pool reservation faulted
/// in at 0.84 MiB resident on a 15 GiB Jetson). So even a 1 GiB apparent tap
/// slot costs ~0 real RAM on a healthy recording; only frames actually queued
/// fault in. Because pools are lazily demand-paged this is a VIRTUAL-footprint /
/// `RLIMIT_AS` guard, not a RAM guard.
const RECORDING_TAP_APPARENT_BUDGET_BYTES: usize = 1024 * 1024 * 1024;

/// The recording tap queue depth (== the raised service ceiling) for a
/// recorded topic whose publisher loans `max_slice_len`-byte slots.
///
/// # Scaling rule (per-topic, huge-slice-aware)
///
/// A flat 4096-deep ceiling on a 2 MiB camera topic reserves 4096 × 2 MiB =
/// 8 GiB apparent PER SUBSCRIBER SLOT (× `max_subscribers` for the pool). Lazily
/// paged, that is near-free in RAM — but it is real virtual address space, so
/// this scales the depth DOWN for large slices while never dropping below
/// [`RECORDING_TAP_BUFFER_DEPTH_FLOOR`]:
///
/// ```text
/// depth = clamp( RECORDING_TAP_APPARENT_BUDGET_BYTES / max_slice_len,
///                FLOOR = 64, TARGET = 4096 )
/// ```
///
/// Worked examples (apparent bytes = depth × max_slice_len, PER subscriber slot;
/// the pool is this × `max_subscribers` = in-graph subscribers + introspection
/// headroom):
///
/// | max_slice_len | depth | apparent/slot | note                              |
/// |---------------|-------|---------------|-----------------------------------|
/// | 256 B (IMU)   | 4096  | 1 MiB         | full target — trivially free      |
/// | 64 KiB        | 4096  | 256 MiB       | full target                       |
/// | 256 KiB       | 4096  | 1 GiB         | the budget knee                   |
/// | 1 MiB         | 1024  | 1 GiB         | scaled to the budget              |
/// | 2 MiB (1080p) | 512   | 1 GiB         | scaled to the budget              |
/// | 4 MiB         | 256   | 1 GiB         | scaled to the budget              |
/// | 16 MiB (4K)   | 64    | 1 GiB         | at the floor (budget knee)        |
/// | 128 MiB (tier-3 default) | 64 | 8 GiB | floor governs — prefer explicit `max_slice_len:` |
///
/// The floor deliberately WINS over the budget for very large slices (> 16 MiB):
/// such topics are inherently low-rate (you do not publish 16 MiB frames at
/// 1 kHz), so 64 frames of queue is generous in wall-time, and the apparent cost
/// stays lazily-paged virtual memory. On a 64-bit host (128 TiB of address
/// space) even the 8 GiB pathological case is fine; a misconfigured tier-3
/// (128 MiB) default topic should set an explicit `max_slice_len:` regardless
/// (the recorded-tap raise loudly warns on the 128 MiB default — see the
/// floored-depth warn in `GraphRuntime`'s recorded-topics raise).
pub fn recording_tap_buffer_depth(max_slice_len: usize) -> usize {
    if max_slice_len == 0 {
        // Defensive: MaxSliceLen is always >= WireHeader::SIZE, so this is
        // unreachable from real topics — full target rather than a div-by-zero.
        return RECORDING_TAP_BUFFER_DEPTH;
    }
    let by_budget = RECORDING_TAP_APPARENT_BUDGET_BYTES / max_slice_len;
    by_budget.clamp(RECORDING_TAP_BUFFER_DEPTH_FLOOR, RECORDING_TAP_BUFFER_DEPTH)
}

/// The CAP of the per-route ingress receive-queue depth
/// ([`ingress_route_buffer_depth`]).
///
/// 1024 frames is ~0.6 s of absorption for a 1.66 kHz stream and ~2 s for a
/// 500 Hz one — far past any drain stall a recorder or a desk consumer can
/// plausibly have, so the per-route BUDGET below is what governs for every
/// realistic slice size and this is a backstop, not the operating point.
pub const INGRESS_ROUTE_BUFFER_DEPTH: usize = 1024;

/// The per-route APPARENT-SHM budget the ingress depth scaling holds
/// `depth × max_slice_len` to, per subscriber slot.
///
/// # Where 64 MiB comes from — MEASURED, not chosen for roundness
///
/// A `ros2 attach` route's slice is `dds_bridge`'s `DEFAULT_RAW_MAX_SLICE_LEN` =
/// 1 MiB (the generated bridge config never emits `max_slice_len:`), so this
/// budget puts a bridge route at **depth 64** = 38.6 ms of absorption at
/// 1.66 kHz, and that is sized directly off the measured Go2 rate.
///
/// The robot's EFFECTIVE drain gap follows from its own numbers with no model
/// fitting at all. For a bimodal gap distribution the loss fraction is
/// `1 - D/(R*G)` — the long-gap FREQUENCY cancels — so its 70.9 % at `R` =
/// 1.66 kHz and `D` = 16 inverts to `G = 16 / (1660 * 0.291)` = **33.1 ms**.
/// 64 frames covers that whole 33.1 ms; the stock 16 covers 9.6 ms and loses
/// 71 %. (Cross-check on the same arithmetic: this desk's bench reads 20.2 %,
/// giving `G` = 12.1 ms = one 10 ms idle tick plus ~2 ms of pass work, which is
/// what its histogram independently shows.)
///
/// Note what is deliberately NOT claimed. At least 10 ms of the robot's 33.1 ms
/// is `bagd`'s idle tick, which the recorder-side pacing fix removes, but the
/// COMPOSITION of the remaining ~23 ms is not decomposable from off-robot data,
/// so this budget is sized against the FULL measured gap rather than against a
/// residual that would have to be inferred. Depth 64 therefore closes the
/// robot's gap on its own (1.16x), and the pacing fix is additional margin
/// (>= 1.67x) rather than a load-bearing assumption.
///
/// # The apparent cost, and why it is affordable
///
/// iceoryx2 sizes a publisher pool as
/// `max_subscribers × (buffer + borrowed) + history + max_loaned` slots of
/// `max_slice_len` each. Because this rule holds `depth × slice` roughly
/// CONSTANT, the per-route pool is ~`8 × 64 MiB` = ~530 MiB whatever the slice
/// size, so the TOTAL scales with ROUTE COUNT alone: ~52 GiB apparent at the
/// Go2's 102 routes. That sits just inside a measured envelope:
/// a 54.8 GiB apparent multi-pool reservation
/// faulted in at 0.84 MiB resident on a 15 GiB Jetson, because `Static` pools
/// are lazily demand-paged. It is an `RLIMIT_AS` / address-space cost, not RAM.
///
/// # The cost that is NOT free, stated plainly
///
/// RESIDENT memory grows with OCCUPANCY, and a saturated depth-64 route at a
/// 1 MiB slice faults in 64 MiB — against 16 MiB at the stock depth. A queue only saturates
/// while the recorder is stalled, and it drains immediately after, so this is a
/// transient; but on a robot with ~100 routes all stalling at once it is real.
///
/// The durable remedy for that is right-sizing `max_slice_len` per route: a 700-byte
/// Odometry frame occupies a 1 MiB slot by default, wasting 1500x. This rule is
/// deliberately SLICE-AWARE so that right-sizing is REWARDED rather than merely
/// permitted — a route that declares a 4 KiB slice gets the full 1024-frame cap
/// (0.6 s of absorption at 1.66 kHz) for 33 MiB of apparent pool, i.e. a deeper
/// queue AND 16x less memory than the 1 MiB default slice costs.
const INGRESS_ROUTE_APPARENT_BUDGET_BYTES: usize = 64 * 1024 * 1024;

/// The receive-queue depth an INGRESS route's iceoryx2 service is
/// created with — the ceiling every consumer of that route inherits, including
/// the recorder's `create_data_only_subscriber` tap, which passes
/// `buffer_size: None`.
///
/// # Why ingress routes need their own rule
///
/// A bridge route is a producer of a FOREIGN stream at a rate nobody declared,
/// and `DEFAULT_SUBSCRIBER_BUFFER_SIZE` (16) is a general-purpose
/// default, never a considered choice for this shape. A DECLARED graph topic
/// under `--record` gets up to 4096 via [`recording_tap_buffer_depth`];
/// an ingress route at 16, measured on a Go2, cost two 1.66 kHz Point-LIO
/// outputs **70.9 %** and **70.8 %** of their frames while a 700 Hz topic on the
/// same recorder lost 0.13 % — the entire difference being that 16 frames
/// absorbs 9.6 ms at one rate and 22.9 ms at the other.
///
/// The depth CANNOT be fixed later: iceoryx2 pins a service's
/// `subscriber_max_buffer_size` at CREATE, and an opener asking for more is
/// rejected (`DoesNotSupportRequestedMinBufferSize`) while one asking for less
/// silently inherits the existing ceiling. So the only place this can be got
/// right is here, before the first frame.
///
/// # The rule
///
/// ```text
/// depth = clamp( INGRESS_ROUTE_APPARENT_BUDGET_BYTES / max_slice_len,
///                FLOOR = DEFAULT_SUBSCRIBER_BUFFER_SIZE, CAP = 1024 )
/// ```
///
/// It is RATE-INDEPENDENT on purpose. The obvious alternative — provision from
/// the route's observed arrival rate — cannot be built: the bridge has no rate
/// at create time (Cerulion's SEDP summary carries reliability and durability
/// only, never DEADLINE or any period), it measures none at runtime, and by the
/// time one could be measured the service is already created and immutable.
/// Sizing by SLICE instead bounds the SHM cost directly, which is the constraint
/// that actually binds at 100+ routes.
///
/// | max_slice_len | depth | apparent/slot | pool/route | absorbs @1.66 kHz |
/// |---|---|---|---|---|
/// | 256 B | 1024 (cap) | 256 KiB | 2 MiB | 617 ms |
/// | 4 KiB | 1024 (cap) | 4 MiB | 33 MiB | 617 ms |
/// | 64 KiB | 1024 (cap) | 64 MiB | 528 MiB | 617 ms |
/// | 1 MiB (bridge default) | 64 | 64 MiB | 530 MiB | 38.6 ms |
/// | 4 MiB | 16 (floor) | 64 MiB | 576 MiB | 9.6 ms |
/// | 16 MiB | 16 (floor) | 256 MiB | 2.3 GiB | 9.6 ms |
///
/// The FLOOR is the stock ceiling, so this rule can only ever RAISE a route's
/// depth — a huge-slice route stays at the stock depth rather than
/// being made worse. Such topics are also inherently low-rate (nobody publishes
/// 16 MiB frames at 1.66 kHz), so 16 frames is generous in wall time for them.
///
/// # What this deliberately does NOT touch, and the residual that leaves
///
/// `create_ingress_publisher` has two production callers, and the floor scopes
/// the raise to one of them:
///
/// * the `ros2 attach` **bridge route**, at a 1 MiB slice → raised 16 → **64**.
///   This is the class this rule exists for.
/// * `cerulion-netd`'s **desk mirror**, whose `MIRROR_MAX_SLICE_LEN` is derived
///   from `graph::config::DEFAULT_MAX_SLICE_LEN` = **128 MiB** → the budget
///   cannot buy a single frame past the floor, so a mirror is provisioned
///   at the stock depth.
///
/// That second row is a real residual, not a free pass: a desk mirroring a kHz
/// robot topic keeps a 16-frame queue and can overflow it the same way. This
/// rule does not address it (it targets the recorder on the robot), and it is
/// NOT fixable by widening the budget — 128 MiB × 64 frames is 8 GiB per mirror
/// per subscriber slot. The remedy there is a smaller default mirror slot
/// (netd's constant), not a deeper queue.
pub fn ingress_route_buffer_depth(max_slice_len: usize) -> usize {
    if max_slice_len == 0 {
        // Defensive: `MaxSliceLen` is always >= WireHeader::SIZE, so this is
        // unreachable from a real route — the cap rather than a div-by-zero.
        return INGRESS_ROUTE_BUFFER_DEPTH;
    }
    (INGRESS_ROUTE_APPARENT_BUDGET_BYTES / max_slice_len)
        .clamp(DEFAULT_SUBSCRIBER_BUFFER_SIZE, INGRESS_ROUTE_BUFFER_DEPTH)
}

// `usize::clamp` panics if min > max, and a rule whose floor exceeded
// the stock ceiling would LOWER a route's depth rather than raise it. Pin both
// at compile time so a constant edit fails here rather than at a runtime panic
// or, worse, as a silent regression of the very thing this fixes.
const _: () = assert!(
    DEFAULT_SUBSCRIBER_BUFFER_SIZE <= INGRESS_ROUTE_BUFFER_DEPTH,
    "the ingress depth FLOOR must not exceed its CAP (clamp invariant)"
);
const _: () = assert!(
    INGRESS_ROUTE_APPARENT_BUDGET_BYTES / (1024 * 1024) >= 32,
    "the ingress budget must leave a 1 MiB-slice bridge route at least 32 frames \
     — below that it cannot absorb the measured pass-work stall"
);

// The clamp in `recording_tap_buffer_depth` requires FLOOR <= TARGET
// (`usize::clamp` panics if min > max) — and the raise must never LOWER the stock
// ceiling. Pin both at compile time so a future constant edit fails loudly here
// rather than at a runtime `clamp` panic / silent ceiling regression.
const _: () = assert!(
    RECORDING_TAP_BUFFER_DEPTH_FLOOR <= RECORDING_TAP_BUFFER_DEPTH,
    "recording tap-depth FLOOR must not exceed the TARGET (clamp invariant)"
);
const _: () = assert!(
    RECORDING_TAP_BUFFER_DEPTH_FLOOR >= DEFAULT_SUBSCRIBER_BUFFER_SIZE,
    "the recording tap-depth floor must be >= the stock ceiling so the \
     --record raise never LOWERS a topic's buffer"
);

/// The REAL per-slot byte cost of one iceoryx2 data-segment
/// chunk for a `publish_subscribe::<[u8]>()` service whose publisher loans
/// `max_slice_len` bytes.
///
/// # Why this is not `max_slice_len`
///
/// A pool bucket is not the payload — it is `[Header][UserHeader][Payload]`,
/// sized by iceoryx2's own `MessageTypeDetails::sample_layout`
/// (`iceoryx2-0.9.1/src/service/static_config/message_type_details.rs:147`):
///
/// ```text
/// align( header.size + user_header.size + user_header.alignment - 1
///        + payload.size * number_of_elements + payload.alignment - 1,
///        header.alignment )
/// ```
///
/// and that `Layout` becomes the pool's `bucket_layout` verbatim
/// (`iceoryx2-0.9.1/src/port/details/data_segment.rs:87`), with the allocator's
/// hand-out stride equal to `bucket_layout.size()`
/// (`iceoryx2-bb-memory-0.9.1/src/pool_allocator.rs:207`). There is no
/// power-of-two rounding on this path: `AllocationStrategy::Static` is the
/// default (`iceoryx2-0.9.1/src/config.rs:346`) and `resize_hint`'s
/// power-of-two arm belongs to the RESIZABLE segment.
///
/// Every Cerulion data service is `publish_subscribe::<[u8]>()` with the DEFAULT
/// user header `()` (`service/builder/mod.rs`, the `publish_subscribe` entry), and
/// nothing in this repo calls `.payload_alignment()`, so two of the four terms
/// vanish — `user_header.size + user_header.alignment - 1 == 0` and
/// `payload.alignment - 1 == 0` for `u8` — leaving the closed form below.
///
/// # The header size is READ, never written down
///
/// `IOX2_SAMPLE_HEADER_BYTES` is `size_of::<iceoryx2 publish-subscribe Header>()`
/// rather than a transcribed number, so an iceoryx2 bump that grows the header
/// moves this rule with it instead of leaving a stale literal behind. (The size
/// the type reports on the pinned release, currently 48 bytes at align 8, is
/// asserted against a hand value in this module's own tests.)
///
/// # Scope, stated because the number is small
///
/// The gap between this and the nominal slice is one header per slot (plus at
/// most 7 of tail padding), not a percentage — a 16 MiB slice really does cost
/// 16 MiB + 48 B, and any figure claiming ~5 % for that class is a MiB/MB unit
/// confusion (16 MiB *is* 16.78 **MB**). It is nonetheless the difference
/// between a budget that fits N slots and one that fits N−1: at a 64 MiB budget
/// a 1 MiB slice admits **63** slots, not 64, and a 16 MiB slice admits **3**,
/// not 4. A rule that divides by the nominal slice therefore over-commits by one
/// slot at every exact power-of-two slice size — which is precisely where real
/// robots sit.
///
/// This models ONE SLOT. The whole data segment additionally carries
/// `header.alignment - 1` of start slack plus `4 * (slots + 1) + 3` bytes of
/// pool-index management — per SEGMENT, amortised, and deliberately not folded
/// in here: a caller dividing a budget by a per-slot cost wants the per-slot
/// cost.
pub fn iceoryx2_slot_bytes(max_slice_len: usize) -> usize {
    let unaligned = IOX2_SAMPLE_HEADER_BYTES.saturating_add(max_slice_len);
    // `align()` from `iceoryx2-bb-elementary`, transliterated: round UP to the
    // header's alignment. Saturating so a caller handing in a slice near
    // `usize::MAX` cannot wrap into a tiny slot (which would then admit a huge
    // depth — the inversion this whole rule exists to prevent).
    let rem = unaligned % IOX2_SAMPLE_HEADER_ALIGN;
    if rem == 0 {
        unaligned
    } else {
        unaligned.saturating_add(IOX2_SAMPLE_HEADER_ALIGN - rem)
    }
}

/// `size_of` of iceoryx2's publish-subscribe sample header — the per-slot
/// overhead [`iceoryx2_slot_bytes`] adds to the payload. Read from the type, so
/// an upstream bump cannot leave a stale literal here.
const IOX2_SAMPLE_HEADER_BYTES: usize =
    std::mem::size_of::<iceoryx2::service::header::publish_subscribe::Header>();

/// `align_of` of the same header — the alignment `sample_layout` rounds the
/// whole bucket up to.
const IOX2_SAMPLE_HEADER_ALIGN: usize =
    std::mem::align_of::<iceoryx2::service::header::publish_subscribe::Header>();

// A zero alignment would divide by zero in `iceoryx2_slot_bytes`; an alignment
// that is not a power of two would mean the transliteration of `align()` above
// no longer matches upstream's. Neither is reachable on a `repr(C)` type, but
// the rule reads a FOREIGN type's layout and a compile-time refusal is cheaper
// than discovering it at runtime.
const _: () = assert!(
    IOX2_SAMPLE_HEADER_ALIGN > 0 && IOX2_SAMPLE_HEADER_ALIGN.is_power_of_two(),
    "the iceoryx2 sample header's alignment must be a non-zero power of two"
);

/// The FLOOR of a Flashback (window-only) recorder's tap
/// depth.
///
/// TWO, not one, and not the stock 16. One is a tap that can hold nothing while
/// the recorder is between drains — every frame published inside a single drive
/// pass but the last would be reclaimed before the tap saw it. Two is the
/// minimum at which a drain and a concurrent publish do not collide, and it is
/// the same floor the liveness observer uses for the same reason
/// ([`LIVENESS_TAP_BUFFER_SIZE`](liveness::LIVENESS_TAP_BUFFER_SIZE)).
///
/// It is deliberately BELOW `DEFAULT_SUBSCRIBER_BUFFER_SIZE`: this rule exists
/// to bound a STANDING footprint on every serving graph, so a huge-slice topic
/// must be allowed to go shallower than the stock default rather than being
/// floored at a depth whose byte cost is what the budget is refusing.
pub const FLASHBACK_TAP_BUFFER_DEPTH_FLOOR: usize = 2;

// The two constant relationships the rule's doc leans on, at COMPILE time — the
// repo's `const _: () = assert!(..)` drift-guard idiom rather than a `#[test]`,
// which is both stronger (a bad edit fails the BUILD) and the only form clippy's
// `assertions_on_constants` accepts.
const _: () = assert!(
    FLASHBACK_TAP_BUFFER_DEPTH_FLOOR < DEFAULT_SUBSCRIBER_BUFFER_SIZE,
    "a window-only tap must be allowed shallower than the stock default — \
     flooring it at the default would refuse exactly the byte cost the budget \
     exists to refuse"
);
const _: () = assert!(
    FLASHBACK_TAP_BUFFER_DEPTH_FLOOR >= 2,
    "one is a queue that holds nothing between drains"
);

/// The receive-queue depth a
/// **window-only** Flashback tap opens with.
///
/// ```text
/// depth = clamp( budget_bytes / iceoryx2_slot_bytes(max_slice_len),
///                FLOOR = 2, ceiling )
/// ```
///
/// # The contract SPLIT this half of
///
/// An explicit `--record` recorder keeps its ceiling-deep tap: it is a
/// replay-grade recording, lossless-by-provisioning, and that ceiling was sized
/// from a measured drain stall. The always-on window-only plane trades
/// bounded ABSORBANCE for a bounded STANDING footprint — it runs on every
/// serving graph whether or not anybody asked to record, so the cost it must
/// bound is the one nobody opted into. The two are different recorders with
/// different promises, and the mode gate is what keeps them apart (see
/// [`TransportManager::create_data_only_subscriber_budgeted`]).
///
/// # `ceiling` is the SERVICE's, not a constant
///
/// A tap can never open deeper than `subscriber_max_buffer_size` (iceoryx2 pins
/// it at create and rejects a deeper opener), so the budget can only ever
/// SHALLOW a tap below what the topic already provisioned. On a topic whose
/// ceiling is already under the budgeted depth this rule is a no-op.
///
/// # The divisor is the REAL slot, and the difference is a whole slot
///
/// See [`iceoryx2_slot_bytes`]: at the shipped 64 MiB budget a 1 MiB-slice topic
/// admits 63 slots and a 16 MiB one admits 3, where a nominal divisor would
/// promise 64 and 4 and over-commit the budget by one slot each.
///
/// # WHAT THIS BOUNDS — resident pinning, NOT the apparent reservation
///
/// Said once, here, because the number an operator sees first is the wrong one.
/// A publisher's pool is sized from the SERVICE's static config and its own
/// retained history:
/// `max_subscribers * (subscriber_max_buffer_size + subscriber_max_borrowed_samples)
/// + retained history + max_loaned` slots, where the retained history is the
/// service's `history_size`, or the publisher's own on a floored service when
/// the iceoryx2 build has a per-publisher history size
/// (`iceoryx2/src/service/static_config/publish_subscribe.rs:82-91` in the
/// workspace's fork), and a
/// SUBSCRIBER's own depth is not a term in it. So shallowing a tap does not move
/// the pool by one byte: **VIRT stays at the topic's provisioned slot count
/// (~112 slots for a `--record`-raised topic) whatever this rule returns.**
///
/// What it bounds is what the tap can PIN: a queued chunk is a slot the tap is
/// holding, and a held slot is faulted-in RAM (`Static` pools are
/// lazily demand-paged, so resident tracks occupancy, not reservation). That is
/// the standing cost of an always-on window, and it is the one this budget
/// answers for — reported as `shm_pinned_bytes`. Reading the apparent
/// reservation as the bill will say this rule changed nothing; it is measuring
/// the wrong quantity.
pub fn flashback_tap_buffer_depth(
    budget_bytes: u64,
    max_slice_len: usize,
    ceiling: usize,
) -> usize {
    let slot = iceoryx2_slot_bytes(max_slice_len);
    // `iceoryx2_slot_bytes` is >= IOX2_SAMPLE_HEADER_BYTES > 0 for every input,
    // so this cannot divide by zero — but the header size is read from a foreign
    // type, so guard rather than rely on it.
    let by_budget = if slot == 0 {
        ceiling
    } else {
        (budget_bytes / slot as u64).min(usize::MAX as u64) as usize
    };
    // The ceiling wins outright when it is BELOW the floor: a service
    // provisioned at depth 1 cannot be opened at 2, and `clamp` would panic on
    // an inverted range.
    by_budget.clamp(FLASHBACK_TAP_BUFFER_DEPTH_FLOOR.min(ceiling), ceiling)
}

/// Upper bound on the iceoryx2 service buffer ceiling provisioned for a
/// window-only Flashback topic.
///
/// Matches [`INGRESS_ROUTE_BUFFER_DEPTH`] (1024): ~2 s of stall absorption at
/// 500 Hz and ~1 s at 1 kHz, while keeping virtual SHM pools bounded.
pub const FLASHBACK_TAP_BUFFER_CEILING_CAP: usize = INGRESS_ROUTE_BUFFER_DEPTH;

/// Create-leg buffer floor for `External` topics in a window-only Flashback
/// graph when no producer `max_slice_len` is declared in the graph.
///
/// Matches [`RECORDING_TAP_BUFFER_DEPTH_FLOOR`] (64): 128 ms at 500 Hz and
/// safe even if the external producer uses a 1 MiB bridge slice.
pub const FLASHBACK_EXTERNAL_CREATE_BUFFER_FLOOR: usize = RECORDING_TAP_BUFFER_DEPTH_FLOOR;

const _: () = assert!(
    FLASHBACK_TAP_BUFFER_CEILING_CAP >= DEFAULT_SUBSCRIBER_BUFFER_SIZE,
    "the Flashback service buffer ceiling cap must cover the stock subscriber buffer default"
);
const _: () = assert!(
    FLASHBACK_EXTERNAL_CREATE_BUFFER_FLOOR >= DEFAULT_SUBSCRIBER_BUFFER_SIZE
        && FLASHBACK_EXTERNAL_CREATE_BUFFER_FLOOR <= FLASHBACK_TAP_BUFFER_CEILING_CAP,
    "the Flashback external create floor must stay within [DEFAULT_SUBSCRIBER_BUFFER_SIZE, FLASHBACK_TAP_BUFFER_CEILING_CAP]"
);

/// Service-level `subscriber_max_buffer_size` ceiling provisioned for a
/// window-only Flashback topic whose publisher loans `max_slice_len`-byte
/// slots under a per-topic tap budget of `budget_bytes`.
///
/// Bounded above by [`FLASHBACK_TAP_BUFFER_CEILING_CAP`] and by
/// `budget_bytes / iceoryx2_slot_bytes(max_slice_len)`, and never below
/// `DEFAULT_SUBSCRIBER_BUFFER_SIZE`. Huge-slice topics stay at the stock
/// ceiling (16) so their SHM pools are not inflated, while small/medium kHz
/// topics (such as 500 Hz telemetry) get up to 1024 slots so
/// [`flashback_tap_buffer_depth`] is no longer clamped to 16.
pub fn flashback_service_buffer_ceiling(budget_bytes: u64, max_slice_len: usize) -> usize {
    flashback_tap_buffer_depth(
        budget_bytes,
        max_slice_len,
        FLASHBACK_TAP_BUFFER_CEILING_CAP,
    )
    .max(DEFAULT_SUBSCRIBER_BUFFER_SIZE)
}

/// How a data-only tap picks its receive-queue depth.
///
/// A THREE-way choice rather than an `Option<usize>`, because the third arm is a
/// different KIND of request: `Fixed` names a depth the caller already decided,
/// while `Budget` names a byte ceiling the transport prices against the topic's
/// real slot layout — a decision only the transport can take, since the slice
/// lives on the publisher's dynamic config.
///
/// It is private: the choice is expressed by WHICH constructor a caller reaches
/// for, which is what makes the `--record` / window-only mode gate structural.
enum TapDepth {
    /// The service ceiling — the deepest view the topic provisioned. The
    /// explicit `--record` recorder's tap, lossless-by-provisioning.
    Ceiling,
    /// An explicit depth, clamped into `1 ..= ceiling` (the liveness observer).
    Fixed(usize),
    /// A BYTE budget priced over [`iceoryx2_slot_bytes`]:
    /// the always-on window-only Flashback recorder's tap.
    Budget(u64),
}

static INSTANCE: OnceLock<Arc<TransportManager>> = OnceLock::new();
/// Serializes the first construction of [`INSTANCE`]. `OnceLock` has no stable
/// fallible initializer, and node creation can fail, so the builder takes this
/// lock, checks [`INSTANCE`] again and installs only a manager it finished
/// building. Reads go to [`INSTANCE`] alone and never take it.
static INSTANCE_INIT: std::sync::Mutex<()> = std::sync::Mutex::new(());

/// The network EGRESS posture a `graph run` resolves — the
/// default-visibility policy for a graph with no `network:` block.
///
/// HOW IT REACHES THE PLAN: as an EXPLICIT ARGUMENT, not through a manager.
/// [`compute_gateway_plan`](crate::graph::runtime::compute_gateway_plan) takes the
/// posture as its fourth parameter, and a `graph run` carries it to the
/// `run-gateway` child inside the gateway handoff — which is also where the plan
/// it decides is computed, supervisor-side.
///
/// The [`TransportManager`] carries NO copy of it. Do not
/// add a manager-side copy: nothing in the graph build would read it, the
/// manager's field set is part of the cdylib `init()` closure (so a field
/// added or removed there costs an ABI bump), and a posture the plan does not
/// consult is a
/// setting that silently does nothing.
///
/// It is not a [`TransportConfig`] field either: `TransportConfig` is constructed
/// with exhaustive struct literals across many crates (and cannot derive serde —
/// it holds `Arc<dyn Clock>`), so a new required field would break every
/// literal.
///
/// `Strict` is the default (today's behavior: an unpartitioned no-`network:`
/// graph runs LOCAL-only, nothing egresses). `PermissiveDefault` is the
/// opt-in the CLI selects for real-clock single-process `graph run`: with a
/// network session configured AND no enabled `network:` block, the build opens
/// egress to every produced topic (AllowAll + announce) until pairing
/// lands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum NetworkPosture {
    /// Local-only default — nothing egresses without an explicit `network:`
    /// block. Today's behavior.
    #[default]
    Strict,
    /// Opt-in: a network-configured, no-`network:`-block graph opens
    /// egress to every produced topic (default-permissive) until pairing lands.
    PermissiveDefault,
}

/// Configuration for the transport manager.
pub struct TransportConfig {
    /// Node name for the iceoryx2 node.
    pub node_name: String,
    /// Clock implementation for timestamps.
    pub clock: Arc<dyn Clock>,
    /// Subscriber buffer size (number of samples buffered per subscriber).
    pub subscriber_buffer_size: usize,
    /// Network configuration. `Some` enables zenoh network transport (lazy).
    /// `None` means local-only mode (no zenoh session created).
    pub network: Option<NetworkConfig>,
}

impl Default for TransportConfig {
    fn default() -> Self {
        Self {
            node_name: "cerulion".to_string(),
            clock: Arc::new(RealClock),
            subscriber_buffer_size: DEFAULT_SUBSCRIBER_BUFFER_SIZE,
            // Local-only by default — a graph run populates this
            // from its `network:` block via
            // `GraphConfig::network_transport_config()` (the CLI does).
            network: None,
        }
    }
}

/// What a publisher's send does at a connected subscriber whose queue is
/// full, on a topic whose data service was created with safe overflow
/// disabled. On a service created with safe overflow enabled the send
/// replaces the oldest queued sample under either value.
///
/// [`TransportManager::create_ingress_publisher_with`],
/// [`TransportManager::create_ingress_injector_with`] and
/// [`TransportManager::create_service_client_with`] take it; every other
/// publisher constructor builds its port as [`FullQueueSend::ConfigDefault`]
/// does.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum FullQueueSend {
    /// The publisher port is built with no backpressure setting, so it takes
    /// the strategy of the iceoryx2 config the node was built from
    /// (`RetryUntilDelivered` in iceoryx2's defaults). Under
    /// `RetryUntilDelivered` the send waits, with no deadline, until that
    /// subscriber takes a sample, disconnects or closes its channel.
    #[default]
    ConfigDefault,
    /// The publisher port is built with
    /// `BackpressureStrategy::DiscardData` and no backpressure handler, so
    /// iceoryx2 delivers to each subscriber with its non-waiting `try_send`:
    /// the send skips a subscriber whose queue is full, and the recipient
    /// count it returns leaves that subscriber out.
    Discard,
}

enum SubscriberQueue {
    ServicePolicy,
    KeepLast,
}

/// Per-topic iceoryx2 SERVICE configuration,
/// computed by the graph runtime from the topology.
///
/// iceoryx2 service settings are agreed between ALL openers of a service:
/// `open_or_create` treats them as requirements, so an opener demanding
/// more than the creator provisioned fails (for the buffer ceiling:
/// `DoesNotSupportRequestedMinBufferSize`). The
/// graph runtime therefore computes ONE `TopicServiceConfig` per topic and
/// threads the identical value through every open site — the publisher,
/// each consumer's body subscriber, and the data-trigger drain subscriber.
/// Non-graph openers (CLI introspection, raw transport users, tests) go
/// through [`TransportManager::default_topic_config`], whose values are
/// guaranteed ≤ any topology-derived config (see field docs), so they can
/// always open a graph-created service.
///
/// `max_subscribers` and `max_publishers` extend this
/// struct — it exists so every per-topic knob lands in ONE place that all
/// open sites share by construction. `#[non_exhaustive]` so adding those
/// fields breaks no external constructor; build values via
/// [`Self::for_topology`] or start from
/// [`TransportManager::default_topic_config`] and mutate fields.
#[non_exhaustive]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TopicServiceConfig {
    /// Service-level `subscriber_max_buffer_size`: the largest buffer any
    /// subscriber of this topic may request. The runtime computes
    /// `max(global default, largest declared consumer depth)` — never
    /// BELOW the global default, so default openers (which require the
    /// global value) always succeed on graph-created services.
    pub subscriber_max_buffer_size: usize,
    /// The iceoryx2 `subscriber_max_borrowed_samples` for this topic.
    /// `None` = use the iceoryx2 default (2). `Some(3)` is set on topics
    /// that feed a non-trigger latest-value input of a macro node (a
    /// snapshot consumer): such a consumer HOLDS the last-delivered
    /// sample across steps, so the drain peak is held(1) +
    /// latest(1) + receive-transient(1) = 3 borrowed per connection. A
    /// burst (≥2 queued) would exceed the default 2 → `ExceedsMaxBorrows`.
    /// The source topic of a `consume = latest` trigger input gets `Some(3)`
    /// too: its subscriber holds a frame no tick has read through the next
    /// drain. A topic none of whose consumers holds a frame keeps the
    /// default 2, and a recorded topic takes the recorder's own raise.
    pub subscriber_max_borrowed_samples: Option<usize>,
    /// A CREATE-leg-only borrow floor — the `subscriber_max_borrowed_samples`
    /// a service THIS opener creates is raised to, WITHOUT arming any open-time
    /// requirement (the field above stays the open requirement; a pre-existing
    /// smaller service is still attached, degraded-tolerantly, per the
    /// create-vs-open asymmetry — see `Self::create_borrowed_samples`,
    /// pub(crate) and deliberately not linked to keep the rustdoc gate green).
    ///
    /// Set by `rmw_cerulion`'s publisher/subscription create paths for
    /// loanable (recursively-fixed) types: an rmw loaned take
    /// (`rmw_take_loaned_message`) HOLDS an [`OwnedInboundSample`](subscriber::OwnedInboundSample)
    /// across the C ABI until rclcpp returns it, so the per-connection borrow
    /// peak is the held-loan count — above the iceoryx2 default of
    /// `ICEORYX2_DEFAULT_BORROWED_SAMPLES` (2). That rmw floor differs from the
    /// owned-topic floor (which is keyed on [`PublisherProvisioning`] and pinned
    /// at [`SUBSCRIBER_MAX_BORROWED_HELD`] = 3) in both trigger and value, so
    /// this is its own knob, and each caller picks its value.
    ///
    /// Also set by the Android embedded runtime on every app publisher, at
    /// [`SUBSCRIBER_MAX_BORROWED_HELD`]: the app creates its topics before the
    /// graph builds, so a graph node that holds an app topic as a latest-value
    /// input needs the topic created at the owned-topic floor.
    ///
    /// A floor at or below the iceoryx2 default is a no-op (`None`-equivalent);
    /// `None` (the default everywhere) changes nothing.
    pub create_borrow_floor: Option<usize>,
    /// A CREATE-leg-only publisher-slot floor: the `max_publishers` a
    /// service THIS opener creates is raised to, WITHOUT arming an open-time
    /// requirement ([`Self::max_publishers`] stays the open requirement). A
    /// pre-existing service with fewer slots is still attached, and its
    /// slots bind at publisher-port creation.
    ///
    /// Set by `rmw_cerulion`'s publisher and subscription create paths: a
    /// ROS topic carries one publisher per node (every node publishes
    /// `/rosout`), more than iceoryx2's create default of 2. When an opener
    /// with a floor and no port requirement creates the event service, it
    /// creates it with `publishers + 2 x subscribers` notifier and listener
    /// slots, read from the live data service and never below iceoryx2's
    /// event defaults: one per data port, plus the standalone listener a
    /// graph's unified data-trigger input adds beside its subscriber. A
    /// floored create also sets the data and event services' `max_nodes`
    /// (attached processes) to `publishers + subscribers`, never below the
    /// node config's defaults; see `Self::create_node_cap` (pub(crate)).
    ///
    /// The create value is `max(floor, max_publishers or the node's
    /// create default)`, so a floor can only raise. A floor at or below that
    /// value is a no-op; `None` (the default everywhere) changes nothing.
    /// When `Some`, the value must be in `1..=`[`MAX_REASONABLE_PORTS`], and
    /// `create_publisher_floor + 2 x create_subscriber_floor` must not exceed
    /// it either, enforced at the `open_topic_services` choke point.
    pub create_publisher_floor: Option<usize>,
    /// The subscriber-slot twin of [`Self::create_publisher_floor`]: the
    /// `max_subscribers` a service THIS opener creates is raised to, with no
    /// open-time requirement. Each unit adds
    /// `subscriber_max_buffer_size + subscriber_max_borrowed_samples` slots
    /// to every publisher's pool on the topic; those slots are demand-paged,
    /// so the cost is virtual address space, not resident memory.
    pub create_subscriber_floor: Option<usize>,
    /// A CREATE-leg-only native history floor: a service THIS opener creates
    /// gets `history_size = max(history_size, floor)` and a subscriber buffer
    /// ceiling of at least `(floor * 4).div_ceil(3)`, the smallest ceiling
    /// whose three quarters holds `floor`. Neither value arms an open-time
    /// requirement: the open leg keeps [`Self::history_size`] and
    /// [`Self::subscriber_max_buffer_size`]. Set by `rmw_cerulion`'s publisher
    /// and subscription create paths, so every rmw endpoint creates a ROS
    /// topic with the same history and buffer and a later opener is never
    /// refused for asking more than the first opener did. A service created
    /// with a floor carries `cerulion.history_floor`, and a publisher on it
    /// retains only its own `history_size` of sent frames where the iceoryx2
    /// build supports it (see `retain_own_history`), so a publisher that asks
    /// for none keeps no sent frame out of its pool. A pre-existing service
    /// below the floor still attaches and is warned about once. `None` (the
    /// default everywhere) changes nothing.
    pub create_history_floor: Option<usize>,
    /// A CREATE-leg-only subscriber buffer ceiling floor: a service THIS
    /// opener creates gets `subscriber_max_buffer_size >= floor` without
    /// arming an open-time minimum buffer requirement on the open leg.
    ///
    /// Used for `External` topics in window-only Flashback graphs so a
    /// consumer graph that boots before an external publisher creates the
    /// service deep enough for the Flashback tap, while still attaching to
    /// an already-existing service created at a smaller depth.
    pub create_buffer_floor: Option<usize>,
    /// Service-level `max_subscribers`. `Some(n)`
    /// provisions the topic for at most `n` subscribers AND requires ≥ `n`
    /// when opening an existing service; `None` leaves the setter uncalled
    /// — iceoryx2's config default (8) applies on create and NO
    /// requirement is verified on open, so default openers always pass
    /// the OPEN-time verification regardless of how the graph provisioned
    /// the topic (no dominance rule needed, unlike the buffer ceiling);
    /// subscriber-PORT creation can still hit slot exhaustion once the
    /// provisioned slots are all attached — see
    /// [`INTROSPECTION_SUBSCRIBER_HEADROOM`]. The graph runtime computes
    /// `in-graph subscribers (body + trigger drains) +
    /// `[`INTROSPECTION_SUBSCRIBER_HEADROOM`] introspection
    /// headroom — the term that bounds the publisher pool's
    /// ×max_subscribers multiplier (see the pool breadcrumb).
    /// When `Some`, the value must be in `1..=`[`MAX_REASONABLE_PORTS`] —
    /// enforced at the `open_topic_services` choke point.
    pub max_subscribers: Option<usize>,
    /// Service-level `max_publishers`. `Some(1)` for
    /// every graph topic with an in-graph producer — SERVICE-level
    /// single-writer enforcement: the topology already rejects
    /// double-producers at build, and this makes iceoryx2 itself reject a
    /// rogue second publisher (another graph, a raw transport user) at
    /// PORT creation. `None` = setter uncalled — the node config's
    /// create-default (stock iceoryx2: 2) applies and no requirement is
    /// verified on open; used by default
    /// openers AND by producer-less external topics (an external publisher
    /// must be able to attach; absolute topic names make such topics
    /// expressible). The
    /// `multi_publisher_topics:` opt-in relaxes owned topics to
    /// `Some(`[`MULTI_PUBLISHER_LOOSE_MAX`]`)` (a shared loose constant,
    /// NOT an exact declared count — see the `Multi` variant doc). When
    /// `Some`, the value must be in `1..=`[`MAX_REASONABLE_PORTS`] —
    /// enforced at the `open_topic_services` choke point.
    pub max_publishers: Option<usize>,
    /// Cross-graph collision guard: the
    /// topology's declared publisher-side intent, carried alongside the
    /// numbers it derives so enforcement sites read intent, never
    /// reconstruct it from a magnitude. The single-writer active-publisher
    /// pre-check in `create_publisher_with_topic_config` keys on THIS
    /// field (`== SingleWriter`), not on `max_publishers == Some(1)` —
    /// hand-mutating `max_publishers` does not import cross-graph
    /// rejection semantics, and a future provisioning change (e.g. the
    /// `multi_publisher_topics` opt-in's looser counts) extends the enum
    /// match instead of silently dodging a magic-value comparison.
    pub publisher_provisioning: PublisherProvisioning,
    /// Service-level iceoryx2 NATIVE history size — the
    /// number of most-recent sent frames the publisher port retains (by SHM
    /// offset, zero-copy) for automatic delivery to late joiners. Set ONLY at
    /// the CREATOR/precreate service-builder call (`.history_size(N)` when
    /// `> 0`); openers (body sub, trigger drain, introspection) leave the
    /// setter UNCALLED, so they impose no open-time requirement (iceoryx2
    /// open-verification is at-least and fires only for openers that
    /// themselves call `.history_size()`). The runtime sets this to the max
    /// `history_size` declared across the topic's producing outputs (0 =
    /// disabled). Default ([`TransportManager::default_topic_config`]) is 0.
    pub history_size: usize,
    /// EXTRA event-service listener slots to provision on
    /// top of the live data-service-derived budget (`live_subs + live_pubs`),
    /// for standalone listener-only `Listener`s that have NO backing
    /// subscriber port. Unified data-trigger provisioning is right-sized:
    /// a UNIFIED data-trigger input contributes +1 SUBSCRIBER (body only,
    /// not the +2 of a dual-subscriber path), so its WaitSet wake
    /// source — the standalone listener created by
    /// `TransportManager::create_trigger_listener` — does not ride a
    /// provisioned-but-unused second subscriber's listener half. This term
    /// re-adds exactly that listener slot per unified input WITHOUT the
    /// payload-sized subscriber SHM-pool slot a dual-subscriber over-count reserves.
    /// Summed by the runtime per topic (`trigger_listeners_by_topic`) and
    /// added to the armed event-port budget in `TransportManager::open_topic_services`
    /// BEFORE the [`MAX_REASONABLE_PORTS`] clamp. EXTERNAL topics leave this
    /// 0 — the foreign creator owns the event caps and the standalone
    /// listener opens the existing event service open-only on a default slot.
    /// Default ([`TransportManager::default_topic_config`]) is 0.
    pub extra_event_listeners: usize,
    /// The iceoryx2 `publisher_max_loaned_samples` for
    /// the publisher PORT this config creates. `None` = leave the setter
    /// uncalled — iceoryx2's config default (2) applies. `Some(n)` calls
    /// `.max_loaned_samples(n)` on the publisher builder in
    /// `finish_publisher`, raising how many samples the publisher can hold
    /// LOANED simultaneously before `loan_slice_uninit` fails
    /// `LoanError::ExceedsMaxLoans` (the rmw borrow-window publish path
    /// needs ~4 outstanding loans per adoption-enabled publisher).
    ///
    /// Unlike every other knob on this struct this is a PORT-level value, not
    /// a service-level one: it is baked into the ONE publisher port built from
    /// this config, imposes NO open-time requirement on any other opener of
    /// the service, and needs no cross-opener agreement (so there is no
    /// create-vs-open asymmetry and no `create_borrowed_samples`-style
    /// two-phase). It also deliberately does NOT enter the
    /// `TopicRequirements` harvest — the producer-owning worker's own local
    /// config is the only place the value matters.
    ///
    /// # Cost
    ///
    /// Each unit is one more term in the publisher's SHM pool size
    /// (`max_subscribers * (buffer + borrowed) + history_size + max_loaned` —
    /// `iceoryx2-0.9.1/src/service/static_config/publish_subscribe.rs:79`),
    /// sized at the publisher's SLICE CEILING — so each unit adds one APPARENT
    /// slot of `max_slice_len` bytes. That is virtual address space (an
    /// `RLIMIT_AS` term), not resident RAM: iceoryx2 `Static` pools are
    /// demand-paged, so an unheld slot costs ~0 real memory.
    ///
    /// When `Some`, the value must be in `1..=`[`MAX_REASONABLE_PORTS`] —
    /// enforced at the `finish_publisher` choke point (a zero would make
    /// EVERY loan fail at runtime; a garbage value becomes a giant pool
    /// reservation failing as a bare create error).
    pub publisher_max_loaned_samples: Option<usize>,
}

/// The slot-exhaustion error's extra clause for an opener whose create floor
/// did not apply: the service was created by an earlier opener with `slots`
/// slots, fewer than `floor`. Empty otherwise.
fn below_create_floor_hint(kind: &str, slots: usize, floor: Option<usize>) -> String {
    match floor {
        Some(floor) if floor > slots => format!(
            "; an earlier opener created this topic's service with {slots} {kind} \
             slots, fewer than this opener's create floor of {floor}; stop that \
             opener and start this one first to get {floor}"
        ),
        _ => String::new(),
    }
}

/// What an open attempt's error tells [`open_then_create`] to do next.
enum OpenStep {
    /// The service does not exist: try to create it.
    Create,
    /// The service is hanging in creation or marked for destruction: wait a
    /// tick and open again.
    Wait,
    /// Anything else is returned as is.
    Fail,
}

/// The wait between attempts in [`open_then_create`], iceoryx2 0.10's
/// `IO_TICK_TIME` (crate-private there).
const OPEN_THEN_CREATE_TICK: std::time::Duration = std::time::Duration::from_millis(25);

/// After iceoryx2 0.10's `open_or_create` loop (same open and create error
/// classification, tick and timeout), with the open and create calls
/// supplied separately, so the two can carry different builder settings (the
/// create-vs-open asymmetry of `TransportManager::open_topic_services`).
/// Open first; on `OpenStep::Create` try to create, and retry on a create
/// error `create_retries` accepts (lost the race); on `OpenStep::Wait` wait
/// and open again. Between attempts it sleeps one tick, which a signal does not
/// cut short. Once `creation_timeout` has elapsed it returns `system_in_flux`
/// when more than one create was tried, else the most recent error.
fn open_then_create<S, OE, CE, E>(
    creation_timeout: std::time::Duration,
    system_in_flux: E,
    mut open: impl FnMut() -> Result<S, OE>,
    open_step: impl Fn(&OE) -> OpenStep,
    mut create: impl FnMut() -> Result<S, CE>,
    create_retries: impl Fn(&CE) -> bool,
) -> Result<S, E>
where
    E: From<OE> + From<CE>,
{
    let start = std::time::Instant::now();
    let mut creates = 0usize;
    // Every path that reaches the timeout check below assigns this first.
    let mut last: E;
    loop {
        match open() {
            Ok(service) => return Ok(service),
            Err(e) => match open_step(&e) {
                OpenStep::Fail => return Err(e.into()),
                OpenStep::Wait => last = e.into(),
                OpenStep::Create => {
                    creates += 1;
                    match create() {
                        Ok(service) => return Ok(service),
                        Err(e) if create_retries(&e) => last = e.into(),
                        Err(e) => return Err(e.into()),
                    }
                }
            },
        }
        if start.elapsed() >= creation_timeout {
            return Err(if creates <= 1 { last } else { system_in_flux });
        }
        std::thread::sleep(OPEN_THEN_CREATE_TICK);
    }
}

/// The knobs that differ between the OPEN and CREATE legs of a data-service
/// acquisition in `TransportManager::open_topic_services` (every other
/// builder setting is identical across legs). `None` leaves that setter
/// uncalled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DataLeg {
    borrowed_samples: Option<usize>,
    history_size: usize,
    subscriber_max_buffer_size: usize,
    max_publishers: Option<usize>,
    max_subscribers: Option<usize>,
    max_nodes: Option<usize>,
}

/// An RAII handle that keeps a pre-created topic's
/// iceoryx2 data + event services alive on THIS process's `Node`, from
/// pre-create until the graph's node loop attaches the real ports.
///
/// iceoryx2 counts a service's liveness by NODE registration, not by port
/// count or `PortFactory`-handle count (verified against vendored 0.9.1:
/// `service/mod.rs` `ServiceState::drop` routes through the `Node`'s
/// `RegisteredServices`, which removes the SHM service only when this Node's
/// last handle to it drops). So dropping the factory with zero ports
/// attached — the only registrant being this fresh build — would tear the
/// just-created SHM service down, undoing the pre-create. The graph runtime
/// therefore holds these handles for its whole life (see
/// [`TransportManager::precreate_topic_services`]).
#[must_use = "dropping a PrecreatedService releases its services before the ports attach"]
pub struct PrecreatedService {
    _data: iceoryx2::service::port_factory::publish_subscribe::PortFactory<CerService, [u8], ()>,
    _event: iceoryx2::service::port_factory::event::PortFactory<CerService>,
}

/// Appended to a `DoesNotExist` error when the graph node
/// loop opens an OWNED topic's service that should have been created by
/// [`TransportManager::precreate_topic_services`] before any port wiring.
const OWNED_TOPIC_NOT_PRECREATED_HINT: &str =
    " — internal: this graph-owned topic's iceoryx2 service was expected to \
     exist (the build pre-creates every owned topic's services at \
     build start, before wiring ports) but does not. Either an owned topic \
     escaped the pre-create pass (a build invariant — please report) or a \
     peer removed the service mid-startup; retry, and if it persists, report \
     it with the graph file";

/// Spare subscriber slots provisioned on every graph
/// topic beyond the graph's own attaches — room for `cerulion topic
/// echo` / `hz` and late tooling without re-provisioning the service.
///
/// # Why 5, not 4
///
/// Four of these are the genuinely-SPARE tooling slots the constant was
/// introduced for: `bagd` (`graph run --record`), `cerulion topic
/// echo`/`hz`/`info`, and a vizd attach. The fifth pays for a STANDING
/// consumer: the
/// [`TopicLivenessObserver`](liveness::TopicLivenessObserver) holds one
/// listener-less tap per topic on the robot's gateway for as long as the
/// gateway runs, so that the desk can tell a registered-but-dead route
/// from a streaming one. Left at 4 that observer would silently consume
/// one of the four, and an operator who ran `--record` while `topic
/// echo`, `hz` and vizd were attached would hit slot exhaustion on a
/// combination that otherwise fits. The observer yields its tap to a
/// topic's egress tap (never two gateway ports for one topic) and
/// `CERULION_TOPIC_LIVENESS=off` removes it entirely — but the
/// provisioning must not ASSUME either, so the slot is budgeted.
///
/// # What a slot costs (the second axis, deliberately paid)
///
/// This constant is not only a port cap: it is a term in the publisher's SHM
/// pool size, which iceoryx2 computes as
/// `max_subscribers*(subscriber_max_buffer_size + subscriber_max_borrowed_samples)
/// + history_size + publisher_max_loaned` (see the `history_size` note on
/// `open_topic_services`). So 4 → 5 grew every graph-owned topic's pool by ONE
/// ceiling-deep slot-group — sized from the SERVICE ceiling, NOT from the
/// shallow [`LIVENESS_TAP_BUFFER_SIZE`](liveness::LIVENESS_TAP_BUFFER_SIZE) the
/// observer actually requests, so the shallow tap does not offset it. On a
/// `--record` topic, where the ceiling is raised to
/// [`RECORDING_TAP_BUFFER_DEPTH`], that is up to
/// [`RECORDING_TAP_APPARENT_BUDGET_BYTES`] (1 GiB) more APPARENT per topic.
///
/// That is accepted for the same measured reason the recording ceiling is:
/// iceoryx2 `Static` pools are LAZY / demand-paged on Linux AND macOS (a
/// 54.8 GiB apparent multi-pool reservation faulted in at 0.84 MiB resident on
/// a 15 GiB Jetson), so an unused slot-group costs ~0 real RAM. It IS real
/// virtual address space, i.e. an `RLIMIT_AS` term — so the two escape hatches
/// are the ones already documented above: `CERULION_TOPIC_LIVENESS=off` (which
/// removes the standing consumer this slot exists for) and not raising the
/// ceiling (`--record` is what raises it).
pub const INTROSPECTION_SUBSCRIBER_HEADROOM: usize = 5;

/// Upper sanity bound on a per-topic port count (`max_subscribers` OR
/// `max_publishers`; the constant was renamed when the `max_publishers` guard
/// adopted it). iceoryx2 sizes
/// port registries at service create and per-publisher data segments at
/// publisher-port create from these values, so a garbage value would
/// become a giant allocation failing as a bare error. Far above any real
/// graph (fan-out is node-count bounded).
pub const MAX_REASONABLE_PORTS: usize = 4096;

/// The iceoryx2 port name of every data publisher that asks for history of
/// its own (`history_size > 0`): an `rmw_cerulion` TRANSIENT_LOCAL or
/// BEST_AVAILABLE publisher, or a native publisher that declares history. A
/// publisher that asks for none carries the default empty name.
///
/// The name lives in the service's dynamic config, which every process that
/// opens the service reads, and leaves it with the publisher (its drop
/// deregisters the port; iceoryx2's dead-node cleanup removes a crashed
/// process's ports). [`TransportManager::topic_publisher_retain_marks`] reads
/// it back, and an `rmw_cerulion` subscription that asks for BEST_AVAILABLE
/// durability takes the retained messages only when every live publisher on
/// the topic carries it. A publisher created by a build without this mark
/// reads as one that retains nothing.
pub const RETAINING_PUBLISHER_NAME: &str = "cerulion.retains";

/// Whether an iceoryx2 publisher port name is [`RETAINING_PUBLISHER_NAME`].
pub(crate) fn publisher_name_retains(name: &str) -> bool {
    name == RETAINING_PUBLISHER_NAME
}

/// One publisher on a topic, as [`TransportManager::topic_publisher_nodes`]
/// lists it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TopicPublisherNode {
    /// The publisher's id: the
    /// [`ReceivedMessage::origin`](subscriber::ReceivedMessage::origin) of
    /// every frame it commits. Run random, so compared only within one run.
    pub publisher: u128,
    /// The name of the iceoryx2 node the publisher was created under, `None`
    /// when that node's details cannot be read.
    pub node_name: Option<String>,
}

/// How a topic's publisher side is provisioned, derived
/// from the graph topology. The `Multi` variant is the opt-in —
/// call sites extend a `match`, not a second signature churn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PublisherProvisioning {
    /// No in-graph producer: leave the `max_publishers` setter uncalled so
    /// iceoryx2's create-default applies and an EXTERNAL publisher can
    /// attach (expressible through absolute topic
    /// names).
    External,
    /// The graph owns the topic's single producer: provision
    /// `max_publishers = 1` — service-level single-writer enforcement
    /// against out-of-graph writers.
    SingleWriter,
    /// The topic is listed in the graph's
    /// `multi_publisher_topics:` opt-in AND has at least one in-graph
    /// producer — provision the shared loose cap
    /// [`MULTI_PUBLISHER_LOOSE_MAX`] instead of an exact count (the user
    /// can't always know how many publishers a topic like
    /// `/tf` will carry — a node you don't own may add more). The loose
    /// cap is cheap: iceoryx2 allocates data segments per ACTUAL
    /// publisher at port creation (vendored 0.9.1 publisher.rs:446-467),
    /// not reserved from the max at service creation, so unused slots
    /// cost only registry entries. A shared CONSTANT (not a user knob)
    /// keeps cross-graph opens consistent: `Some(N)` provisions AND
    /// requires on open, and every Cerulion graph requiring the same N
    /// passes iceoryx2's at-least verification by equality.
    Multi,
}

impl PublisherProvisioning {
    /// The `max_publishers` a service provisioned this way is created with:
    /// `None` for [`Self::External`] (the setter stays uncalled, so
    /// iceoryx2's create default applies), `Some(1)` for
    /// [`Self::SingleWriter`] and `Some(`[`MULTI_PUBLISHER_LOOSE_MAX`]`)` for
    /// [`Self::Multi`].
    pub(crate) const fn max_publishers(self) -> Option<usize> {
        match self {
            Self::External => None,
            Self::SingleWriter => Some(1),
            Self::Multi => Some(MULTI_PUBLISHER_LOOSE_MAX),
        }
    }
}

/// The `max_publishers` cap provisioned for every
/// [`PublisherProvisioning::Multi`] topic. One shared constant across all
/// Cerulion graphs — see the variant doc for why it is loose and why it
/// must not be per-graph configurable.
pub const MULTI_PUBLISHER_LOOSE_MAX: usize = 16;

/// The `max_subscribers` cap provisioned for every
/// [`PublisherProvisioning::Multi`] topic. The per-graph formula
/// (in-graph subscribers + introspection headroom) is GRAPH-DEPENDENT,
/// and iceoryx2 `Some(n)` requirements are at-least verified on open — a
/// second graph with more consumers than the creator could never attach
/// to a shared topic. Cross-graph topics therefore need a shared
/// graph-INDEPENDENT constant on BOTH port axes (the same equality
/// argument as [`MULTI_PUBLISHER_LOOSE_MAX`]). The slots are shared by
/// every graph's subscribers AND introspection tools on the topic;
/// exhaustion fails loudly at port creation with the slot hint, and the
/// graph runtime fail-fasts at build when a SINGLE graph alone would
/// exceed the cap.
pub const MULTI_SUBSCRIBER_LOOSE_MAX: usize = 16;

/// The `subscriber_max_buffer_size` ceiling provisioned
/// for every [`PublisherProvisioning::Multi`] topic — the THIRD
/// graph-dependent service knob that must become a shared constant on
/// cross-graph topics (the `max(default, largest consumer
/// depth)` formula varies per graph, so a consumer-heavy second graph
/// could never open the creator's service). Sixteen bounds the
/// per-publisher SHM pool (each publisher's data segment scales with
/// ceiling × subscriber slots × `max_slice_len`) while covering the
/// default consumer depth (10) and the stock transport default (16);
/// a consumer declaring a deeper queue on a listed topic is rejected
/// loudly at graph build — raise the constant deliberately rather than
/// letting one graph silently commit every publisher to a deeper pool.
pub const MULTI_TOPIC_BUFFER_CEILING: usize = 16;

// The ceiling's documented rationale ("covers the
// default consumer depth") is a real numeric dependency on a constant in
// another module — pin it at compile time so a `DEFAULT_CONSUMER_DEPTH`
// bump can't silently rot the Multi provisioning story.
const _: () = assert!(
    MULTI_TOPIC_BUFFER_CEILING >= crate::graph::topology::DEFAULT_CONSUMER_DEPTH,
    "MULTI_TOPIC_BUFFER_CEILING must cover DEFAULT_CONSUMER_DEPTH (see its doc)"
);

impl TopicServiceConfig {
    /// The topology-derived config
    /// for one topic. The per-field contract (each lives HERE, in the type,
    /// so a field addition extends this signature and body together — the
    /// incompatible-service-config-at-a-distance class this type exists to
    /// kill):
    ///
    /// - `subscriber_max_buffer_size`: `max(default, largest consumer
    ///   depth)` — true dominance over `default`, never below it, so
    ///   default openers always attach.
    /// - `max_subscribers` / `max_publishers`: computed from the topology
    ///   args alone; `default`'s values for these fields are NOT consulted
    ///   (the runtime's `default_topic_config` always carries `None` for
    ///   both — a hand-mutated `Some` in `default` is deliberately
    ///   discarded here).
    /// - `history_size`: the `history_size` ARGUMENT
    ///   verbatim (the runtime's max declared history across the topic's
    ///   producing outputs); `default`'s value is NOT consulted.
    /// - `subscriber_max_borrowed_samples`: `None` — the
    ///   OPEN requirement stays consumer-driven (the runtime's snapshot
    ///   post-pass raises it). The owned-topic borrow FLOOR is
    ///   create-side generosity only, applied on the CREATE leg at the open
    ///   site via `Self::create_borrowed_samples` (pub(crate) — not linked to
    ///   keep the rustdoc gate green) — never armed as an open requirement
    ///   (see the field comment below).
    ///
    /// `#[non_exhaustive]` blocks external literals, so external values
    /// must START from this constructor or
    /// [`TransportManager::default_topic_config`] — though pub-field
    /// mutation can still depart from these rules afterwards (the
    /// open-site guard catches the ZERO case, the only silent one; a
    /// nonzero below-default departure surfaces loudly at open time via
    /// iceoryx2's min-requirement check when it conflicts); in-crate
    /// construction is convention.
    pub fn for_topology(
        default: Self,
        max_consumer_depth: usize,
        in_graph_subscribers: usize,
        publisher_provisioning: PublisherProvisioning,
        history_size: usize,
        extra_event_listeners: usize,
    ) -> Self {
        // Buffer-ceiling only for externals:
        // the graph does not OWN an External topic, so it imposes only
        // its genuine consumer requirement — the buffer ceiling. Port
        // counts stay None on BOTH sides: a Some(n) subscriber
        // requirement could fail the graph at open against a foreign
        // creator's smaller provisioning, and creating first would size a
        // topic the graph doesn't own. Owned (SingleWriter) topics keep
        // the per-graph provisioning: subscribers + introspection
        // headroom, single-writer publishers. (No max() against `default`
        // for the Some arm: `None` imposes no open requirement, so a
        // graph value below iceoryx2's create-default can never fail a
        // default opener's OPEN-time check.)
        let max_subscribers = match publisher_provisioning {
            PublisherProvisioning::External => None,
            PublisherProvisioning::SingleWriter => {
                Some(in_graph_subscribers.saturating_add(INTROSPECTION_SUBSCRIBER_HEADROOM))
            }
            // A multi-publisher topic is CROSS-GRAPH by
            // definition, so BOTH port caps must be graph-independent
            // shared constants — `Some(n)` provisions AND requires
            // (at-least on open), and a graph-dependent subscriber term
            // (the in-graph + headroom formula) would lock out any second
            // graph needing more than the creator provisioned. Every
            // Cerulion graph requires the same two constants, so opens
            // pass by equality; the runtime fail-fasts at build when one
            // graph ALONE exceeds the subscriber cap.
            PublisherProvisioning::Multi => Some(MULTI_SUBSCRIBER_LOOSE_MAX),
        };
        let max_publishers = publisher_provisioning.max_publishers();
        // The buffer ceiling is the third graph-dependent knob
        // that must be a shared constant on cross-graph (Multi) topics —
        // see MULTI_TOPIC_BUFFER_CEILING. The runtime fail-fasts at build
        // when a consumer's declared depth exceeds it.
        let subscriber_max_buffer_size = match publisher_provisioning {
            PublisherProvisioning::Multi => MULTI_TOPIC_BUFFER_CEILING,
            _ => max_consumer_depth.max(default.subscriber_max_buffer_size),
        };
        Self {
            subscriber_max_buffer_size,
            // The borrowed-sample OPEN REQUIREMENT is a per-CONSUMER
            // concern (only snapshot consumers hold a sample across steps), not
            // derivable from the producer-side topology args this constructor
            // receives. The runtime raises it to `Some(3)` in a post-pass over
            // the snapshot-source topic set; default (no requirement) here.
            //
            // Create-vs-open asymmetry: this field is deliberately
            // NOT floored here. iceoryx2's builder value acts as BOTH the
            // create value AND an at-least open requirement, so flooring it
            // would make every owned open REFUSE a pre-existing sub-floor
            // service (e.g. one created by a default opener like `cerulion
            // topic echo`) — breaking the repo's degraded-attach contract
            // (owners tolerate + warn, they don't refuse). The floor is
            // instead applied ONLY on the CREATE leg at the open site — see
            // [`Self::create_borrowed_samples`] and the two-phase acquisition in
            // `open_topic_services`.
            subscriber_max_borrowed_samples: None,
            // No create-leg borrow floor from topology — the rmw
            // create paths set it per-topic for loanable types.
            create_borrow_floor: None,
            create_publisher_floor: None,
            create_subscriber_floor: None,
            create_history_floor: None,
            create_buffer_floor: None,
            max_subscribers,
            max_publishers,
            publisher_provisioning,
            // The topology's max declared `history_size`
            // across this topic's producing outputs (0 = disabled). Consumed
            // ONLY at the creator/precreate `open_topic_services` call; the
            // `default`'s value is irrelevant here (a topology config always
            // carries its OWN computed history, never the seed's — same
            // discard contract as the port-count fields above).
            history_size,
            // Standalone listener-only slots (unified
            // data-trigger inputs) on this topic. The ARGUMENT verbatim — the
            // runtime's per-topic `trigger_listeners_by_topic` count; the
            // `default`'s value is discarded like the port-count fields. The
            // External arm above zeroes `max_subscribers`/`max_publishers`,
            // so `open_topic_services` never arms the event caps for an
            // External topic regardless of this term (the runtime also passes
            // 0 for External topics — the foreign creator owns the caps).
            extra_event_listeners,
            // Not derivable from topology — an rmw borrow-window caller that
            // needs extra outstanding loans sets it explicitly on the config
            // it hands the publisher-create site. `None` keeps the iceoryx2
            // port default (2).
            publisher_max_loaned_samples: None,
        }
    }

    /// The `subscriber_max_borrowed_samples` value for the CREATE leg
    /// of a service acquisition — create-side generosity, distinct from the
    /// OPEN requirement (`self.subscriber_max_borrowed_samples`).
    ///
    /// # The create-vs-open asymmetry
    ///
    /// iceoryx2 bakes `subscriber_max_borrowed_samples` in at service CREATION
    /// and cannot raise it later, so a producer-graph-first creation at the
    /// iceoryx2 default (2) would hard-abort a later HOLD-consumer
    /// graph (borrow-3 open refused with
    /// `DoesNotSupportRequestedMinSubscriberBorrowedSamples`). So every
    /// OWNED (`SingleWriter`/`Multi`) topic is CREATED at (at least) the HOLD
    /// floor [`SUBSCRIBER_MAX_BORROWED_HELD`] — reusing the SAME constant the
    /// consumer requirement uses (the runtime's snapshot post-pass), so the
    /// create floor and the open requirement cannot drift — while the floor is
    /// NEVER armed as an open requirement: an owner TOLERATES a pre-existing
    /// sub-floor service (attach + the degraded-provisioning warn machinery,
    /// the degraded-attach contract) instead of refusing it. Only
    /// consumers that genuinely hold (the snapshot post-pass `Some(3)`, the
    /// recording raise `Some(8)`, a stamped cross-group union) keep the
    /// borrow as an open requirement, via the field itself.
    ///
    /// `max` with any genuine requirement keeps the two composable (a
    /// recording-raised `Some(8)` creates at 8, not the floor); `External`
    /// passes the field through untouched — the graph only OPENS foreign
    /// services, so it must not inflate what it would create in the
    /// no-foreign-creator race (the create value IS the open requirement's
    /// value there, preserving the loud refusal arm for external snapshot
    /// sources).
    pub(crate) fn create_borrowed_samples(&self) -> Option<usize> {
        let base = match self.publisher_provisioning {
            PublisherProvisioning::External => self.subscriber_max_borrowed_samples,
            PublisherProvisioning::SingleWriter | PublisherProvisioning::Multi => Some(
                self.subscriber_max_borrowed_samples
                    .unwrap_or(ICEORYX2_DEFAULT_BORROWED_SAMPLES)
                    .max(SUBSCRIBER_MAX_BORROWED_HELD),
            ),
        };
        // Fold in the create-leg-only borrow floor (rmw loaned-take
        // held samples — see the field doc). `max`-composed so it can only
        // RAISE what would have been created, never lower a genuine
        // requirement. The floor is NORMALIZED first (`effective_create_borrow_floor`
        // — the ONE definition of "a floor at/below the iceoryx2 default is no
        // request"), so a no-op floor keeps `base` verbatim and the
        // two-phase split (triggered by `open != create`) is not entered
        // pointlessly.
        match self.effective_create_borrow_floor() {
            None => base,
            Some(floor) => Some(base.unwrap_or(ICEORYX2_DEFAULT_BORROWED_SAMPLES).max(floor)),
        }
    }

    /// The EFFECTIVE create-leg borrow floor — [`Self::create_borrow_floor`]
    /// normalized so that a requested floor at or below
    /// `ICEORYX2_DEFAULT_BORROWED_SAMPLES` (2) is NO request at all. A default
    /// create already lands at the iceoryx2 default, so such a floor can
    /// change nothing; treating it as `None` here is what makes the create
    /// leg (`create_borrowed_samples`) and the attach-time degrade warn agree:
    /// a `Some(2)` floor neither raises a create nor warns when a pre-existing
    /// service sits at 1 (a valid configuration). THE ONE definition of the
    /// `Some(2) ≡ None` rule — both consumers read this, never the raw field.
    pub(crate) fn effective_create_borrow_floor(&self) -> Option<usize> {
        self.create_borrow_floor
            .filter(|&floor| floor > ICEORYX2_DEFAULT_BORROWED_SAMPLES)
    }

    /// The `history_size` for the CREATE leg of a data-service acquisition:
    /// the open requirement [`Self::history_size`] raised to
    /// [`Self::create_history_floor`].
    pub(crate) fn create_history_size(&self) -> usize {
        self.history_size
            .max(self.create_history_floor.unwrap_or(0))
    }

    /// The `subscriber_max_buffer_size` for the CREATE leg: the open
    /// requirement raised to `(floor * 4).div_ceil(3)` when a
    /// [`Self::create_history_floor`] is set, and at least
    /// [`Self::create_buffer_floor`] when set.
    pub(crate) fn create_subscriber_max_buffer_size(&self) -> usize {
        let from_history = match self.create_history_floor {
            Some(floor) if floor > 0 => {
                self.subscriber_max_buffer_size.max((floor * 4).div_ceil(3))
            }
            _ => self.subscriber_max_buffer_size,
        };
        match self.create_buffer_floor {
            Some(floor) => from_history.max(floor),
            None => from_history,
        }
    }

    /// The `(max_publishers, max_subscribers)` for the CREATE leg of a
    /// service acquisition. Each axis is the open requirement
    /// (`self.max_publishers` / `self.max_subscribers`) unless that axis's
    /// create floor (`create_publisher_floor` / `create_subscriber_floor`)
    /// exceeds what the create would otherwise use (the requirement, or the
    /// node's create default `default_caps` when the requirement is `None`);
    /// then it is the floor. Equal to the open pair exactly when no floor
    /// raises anything, so the two-phase acquisition is entered only when it
    /// changes the created service.
    pub(crate) fn create_port_caps(
        &self,
        default_caps: (usize, usize),
    ) -> (Option<usize>, Option<usize>) {
        let raise = |requirement: Option<usize>, floor: Option<usize>, default: usize| match floor {
            Some(floor) if floor > requirement.unwrap_or(default) => Some(floor),
            _ => requirement,
        };
        (
            raise(
                self.max_publishers,
                self.create_publisher_floor,
                default_caps.0,
            ),
            raise(
                self.max_subscribers,
                self.create_subscriber_floor,
                default_caps.1,
            ),
        )
    }

    /// Whether this opener carries a create-leg port floor
    /// ([`Self::create_publisher_floor`] or [`Self::create_subscriber_floor`]).
    /// A floored opener sizes the services it creates from the data caps:
    /// the event ports, and the node cap from [`Self::create_node_cap`].
    pub(crate) fn has_create_port_floor(&self) -> bool {
        self.create_publisher_floor.is_some() || self.create_subscriber_floor.is_some()
    }

    /// The `max_nodes` for the CREATE leg of a data-service acquisition:
    /// `None` (the node config's default applies) unless this opener carries
    /// a port floor; then one node per data port the created service has,
    /// `publishers + subscribers` from [`Self::create_port_caps`] (the
    /// node's `default_caps` where that is `None`), clamped to
    /// [`MAX_REASONABLE_PORTS`] and never below `default_nodes`. iceoryx2
    /// counts each process that opens the service once against this cap, so
    /// the value admits one process per port slot. It is set on the create
    /// leg only; it never arms an open requirement.
    pub(crate) fn create_node_cap(
        &self,
        default_caps: (usize, usize),
        default_nodes: usize,
    ) -> Option<usize> {
        if !self.has_create_port_floor() {
            return None;
        }
        let (publishers, subscribers) = self.create_port_caps(default_caps);
        let ports = publishers
            .unwrap_or(default_caps.0)
            .saturating_add(subscribers.unwrap_or(default_caps.1))
            .min(MAX_REASONABLE_PORTS);
        Some(ports.max(default_nodes))
    }

    /// Service REQUEST topic provisioning (explicit and
    /// role-derived, never sniffed from the topic
    /// name). A request topic fans N client
    /// publishers in to one server subscriber, so it provisions
    /// `MAX_SERVICE_REQUEST_CLIENTS` publisher AND subscriber slots and
    /// marks the publisher intent [`PublisherProvisioning::Multi`] (so the
    /// single-writer active-publisher pre-check never fires). The event-port
    /// budget the publisher pool derives from these data caps covers every
    /// client's notifier + listener — subsuming `for_topic`'s explicit
    /// `2 × N` notifier/listener sizing. Native history is off (a service is
    /// request/reply, not latched).
    pub fn for_service_request(subscriber_buffer_size: usize) -> Self {
        Self {
            subscriber_max_buffer_size: subscriber_buffer_size,
            // A request topic has no macro snapshot consumer — keep
            // the iceoryx2 default borrow count.
            subscriber_max_borrowed_samples: None,
            // No held-loan consumers on a service request topic.
            create_borrow_floor: None,
            create_publisher_floor: None,
            create_subscriber_floor: None,
            create_history_floor: None,
            create_buffer_floor: None,
            max_subscribers: Some(MAX_SERVICE_REQUEST_CLIENTS),
            max_publishers: Some(MAX_SERVICE_REQUEST_CLIENTS),
            publisher_provisioning: PublisherProvisioning::Multi,
            history_size: 0,
            // Services have no standalone listener-only
            // sources — the event-port budget the data caps derive already
            // covers every client's notifier + listener.
            extra_event_listeners: 0,
            // Request topics keep the iceoryx2 loan default.
            publisher_max_loaned_samples: None,
        }
    }

    /// Service REPLY topic provisioning (`svc/{service}/reply/{guid}`
    /// — one per client). Exactly one server-writer per client, so it pins
    /// [`PublisherProvisioning::SingleWriter`] (`max_publishers = 1`) — the
    /// single-writer active-publisher pre-check + iceoryx2's own port cap
    /// then reject any rogue second writer. The lone client subscriber + its
    /// event ports fit iceoryx2's defaults (`max_subscribers` left `None`).
    pub fn for_service_reply(subscriber_buffer_size: usize) -> Self {
        Self {
            subscriber_max_buffer_size: subscriber_buffer_size,
            // A reply topic has no macro snapshot consumer — keep
            // the iceoryx2 default borrow count.
            subscriber_max_borrowed_samples: None,
            // No held-loan consumers on a service reply topic.
            create_borrow_floor: None,
            create_publisher_floor: None,
            create_subscriber_floor: None,
            create_history_floor: None,
            create_buffer_floor: None,
            max_subscribers: None,
            max_publishers: Some(1),
            publisher_provisioning: PublisherProvisioning::SingleWriter,
            history_size: 0,
            // No standalone listener-only sources on a reply
            // topic.
            extra_event_listeners: 0,
            // Reply topics keep the iceoryx2 loan default.
            publisher_max_loaned_samples: None,
        }
    }
}

/// The per-topic iceoryx2 service provisioning REQUIREMENTS harvested
/// from a FULL-graph (monolith) build, so a multi-process worker that
/// OWNS a topic's producer can provision the UNION of ALL process groups'
/// consumer requirements — not just the consumers visible in its own subgraph.
///
/// # Why this exists — the multi-process split loses the monolith's union
///
/// A monolith [`crate::graph::GraphRuntime::build`] computes each topic's
/// [`TopicServiceConfig`] by reducing over EVERY consumer of that topic in the
/// whole graph ([`TopicServiceConfig::for_topology`] + the borrow-3
/// post-pass). A `process_groups:` split runs each group in its own
/// process against ONLY its own subgraph, so the producer-owning worker sees
/// ONLY its group's consumers when it creates the topic's iceoryx2 service. A
/// consumer in a DIFFERENT group — e.g. a non-trigger latest-value
/// (snapshot) input that needs `subscriber_max_borrowed_samples >= 3` — is then
/// invisible at create time, so the service is created under-provisioned and the
/// cross-group consumer is refused at open with
/// `DoesNotSupportRequestedMinSubscriberBorrowedSamples` (also
/// `...MinBufferSize` / `...AmountOfSubscribers` for the depth / count axes).
///
/// The supervisor's planning build already builds the FULL graph once (fail-fast
/// plus `Levels` derivation). It HARVESTS these requirements from that build (via
/// [`crate::graph::GraphRuntime::topic_requirements`], which distills the same
/// `topic_configs` the monolith would create — SINGLE SOURCE, no parallel
/// formula that could drift), stamps them into every `WorkerPlan`, and the
/// producer-owning worker provisions `max(local view, stamped union)` per owned
/// topic (`Self::union_into`).
///
/// Fields are normalized concrete `usize`s (not `Option`s) so the serde plan
/// shape carried across the process boundary is unambiguous; the iceoryx2
/// borrowed-samples default (`ICEORYX2_DEFAULT_BORROWED_SAMPLES`) is folded in at
/// harvest.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct TopicRequirements {
    /// The topic's `subscriber_max_borrowed_samples` requirement — normalized
    /// from `Option` to the concrete count (the iceoryx2 default
    /// `ICEORYX2_DEFAULT_BORROWED_SAMPLES` when unset). `>=` the held-snapshot
    /// budget `SUBSCRIBER_MAX_BORROWED_HELD` iff SOME consumer of this topic holds
    /// a snapshot across steps or reads it as a `consume = latest` trigger. This is the headline term: a
    /// cross-group snapshot consumer is the reported bug. (This carries
    /// GENUINE requirements only — the owned-topic create-side borrow FLOOR
    /// deliberately does NOT enter the harvest, because a stamped union arms this
    /// term as an OPEN requirement on the worker, and the floor must never become
    /// one; every worker applies the same create-side floor locally anyway.)
    pub min_borrowed_samples: usize,
    /// The topic's `subscriber_max_buffer_size` requirement — the monolith's
    /// `max(global default, largest declared consumer depth)`.
    pub min_buffer: usize,
    /// The topic's `max_subscribers` requirement — the monolith's `in-graph
    /// subscribers (body + trigger/sync drains, across ALL groups) +
    /// introspection headroom`. `0` when the monolith left it unset (never for a
    /// harvested owned topic — every owned topic is `SingleWriter`/`Multi`).
    pub min_subscribers: usize,
    /// The topic's `extra_event_listeners` requirement — standalone
    /// listener-only wake slots for UNIFIED data-trigger consumers,
    /// counted across ALL groups so a cross-group unified consumer's listener
    /// has a slot on the producer-owned event service.
    pub min_event_listeners: usize,
}

impl TopicRequirements {
    /// Distill the requirements from a finalized [`TopicServiceConfig`]
    /// (the map the monolith build produced). The `Option` fields are folded to
    /// concrete counts — `subscriber_max_borrowed_samples` to
    /// [`ICEORYX2_DEFAULT_BORROWED_SAMPLES`] when unset, `max_subscribers` to `0`
    /// — so the serde-carried plan value is unambiguous.
    pub(crate) fn from_service_config(cfg: &TopicServiceConfig) -> Self {
        Self {
            min_borrowed_samples: cfg
                .subscriber_max_borrowed_samples
                .unwrap_or(ICEORYX2_DEFAULT_BORROWED_SAMPLES),
            min_buffer: cfg.subscriber_max_buffer_size,
            min_subscribers: cfg.max_subscribers.unwrap_or(0),
            min_event_listeners: cfg.extra_event_listeners,
        }
    }

    /// Merge this harvested (full-graph) requirement INTO a worker's
    /// LOCAL [`TopicServiceConfig`] as a field-wise `max` (the UNION). Only ever
    /// applied to OWNED (non-`External`) topics the worker CREATES — a worker
    /// opens External topics it does not own, and inflating an open requirement
    /// against a foreign creator's service would fail.
    ///
    /// The `max` is monotone, so it can only RAISE provisioning, never lower it:
    /// the worker's own local requirement is always honored, and the stamped
    /// cross-group requirement (which is `>=` local by construction, being a
    /// superset reduction) lifts it to the monolith's value. A `Multi`
    /// (cross-graph opt-in) topic is unaffected — its config is already the
    /// shared graph-independent constant the monolith harvested, so
    /// `max(const, const)` is a no-op.
    pub(crate) fn union_into(&self, cfg: &mut TopicServiceConfig) {
        cfg.subscriber_max_buffer_size = cfg.subscriber_max_buffer_size.max(self.min_buffer);
        // Fold the local Option to a concrete count, max with the stamp, then
        // re-encode: keep `None` (iceoryx2 default, no open-requirement) only
        // when the merged value is still the default — arming `Some(2)` would
        // impose a needless open-time requirement equal to the default.
        let merged_borrow = cfg
            .subscriber_max_borrowed_samples
            .unwrap_or(ICEORYX2_DEFAULT_BORROWED_SAMPLES)
            .max(self.min_borrowed_samples);
        cfg.subscriber_max_borrowed_samples = if merged_borrow > ICEORYX2_DEFAULT_BORROWED_SAMPLES {
            Some(merged_borrow)
        } else {
            cfg.subscriber_max_borrowed_samples
        };
        // An owned topic always carries `Some(local + headroom)`; the stamp's
        // `min_subscribers` already includes the same introspection headroom
        // (both are `for_topology` outputs), so `max` composes them without
        // double-counting. Guard the `0` sentinel (monolith left it unset) so a
        // harvest miss can never DROP an owned topic's port cap to `Some(0)`.
        if self.min_subscribers > 0 {
            let local = cfg.max_subscribers.unwrap_or(0);
            cfg.max_subscribers = Some(local.max(self.min_subscribers));
        }
        cfg.extra_event_listeners = cfg.extra_event_listeners.max(self.min_event_listeners);
    }
}

/// Shared event-port exhaustion context.
/// The listener/notifier caps are provisioned in `open_topic_services`
/// from the topic's subscriber + publisher counts; without this, the bare
/// iceoryx2 variant (its descriptive text logged at a level Cerulion
/// suppresses) plus `TransportError`'s generic check-your-YAML trailer
/// would point operators away from the slot-cap cause.
fn event_port_exhaustion_hint(kind: &str, cap: usize) -> String {
    // The provenance is hedged (a default-created topic's caps are
    // iceoryx2's stock 16/16, not Cerulion-provisioned), and no fake
    // lever: no setting raises the caps of an existing service, so the only
    // real remedy is freeing a slot.
    format!(
        " — all {cap} of the topic's event {kind} slots are attached (each \
         data subscriber and each publisher attaches one of each; armed \
         openers provision the caps from the live data service's \
         subscriber + publisher counts, an opener with create floors creates \
         them at publishers + 2 x subscribers, default-created topics carry \
         iceoryx2's event defaults); stop another attacher — e.g. a raw \
         event-service user"
    )
}

/// Environment-failure remedies
/// for OPEN-side publish-subscribe errors — corruption, crashed-peer
/// hangs, and payload-type skew. Shared by `open_topic_services`'
/// `open_or_create` mapping and `open_existing_topic_services`' bare
/// `.open()` (which serves the open-only introspection AND owned-topic
/// node-loop paths), so the remedy text has one source of truth and
/// cannot drift between the acquisition paths.
fn publish_subscribe_open_env_hint(
    e: &iceoryx2::service::builder::publish_subscribe::PublishSubscribeOpenError,
) -> &'static str {
    use iceoryx2::service::builder::publish_subscribe::PublishSubscribeOpenError;
    match e {
        PublishSubscribeOpenError::IncompatibleTypes => {
            "; the existing service carries a different payload type \
             — a version-skewed peer (rebuild it against this \
             Cerulion version) or a foreign iceoryx2 service \
             squatting on this topic name"
        }
        PublishSubscribeOpenError::HangsInCreation => {
            "; a peer crashed while creating this service — remove \
             the stale iceoryx2 shared-memory artifacts (or reboot) \
             before reopening"
        }
        PublishSubscribeOpenError::ExceedsMaxNumberOfNodes => {
            "; the service already has as many attached processes as its \
             creator allowed (iceoryx2 `max_nodes`, counted once per process). \
             A service an rmw endpoint creates allows one process per publisher \
             and subscriber slot; a service created elsewhere keeps the node \
             config's `max-nodes` (default 20), which `[defaults.publish-subscribe]` \
             in iceoryx2.toml raises"
        }
        PublishSubscribeOpenError::VersionMismatch => {
            "; the existing service was created by a process linking a \
             DIFFERENT iceoryx2 version. Every Cerulion process and every \
             node cdylib on one machine must be built against the same \
             `cerulion_core`, because each links its own iceoryx2 and the \
             two cannot share a service. Rebuild the node libraries against \
             the installed `cerulion` (`cerulion node build`), or stop the \
             process left over from the previous version"
        }
        PublishSubscribeOpenError::ServiceInCorruptedState => {
            "; the service's shared state is corrupted (a peer \
             likely crashed mid-operation) — remove the stale \
             iceoryx2 shared-memory artifacts (or reboot) before \
             reopening. NOTE: a LARGE graph more often hits this when \
             the process exhausts its open-file (fd) limit — every \
             node's services/ports consume fds, so a many-node graph \
             can blow past the default 1024; raise it with \
             `ulimit -n 65536` and retry before assuming corruption. \
             A machine UPGRADED from an older Cerulion reads the same \
             way: a service whose on-disk static config was written by \
             an older iceoryx2 cannot be parsed by this one, so it is \
             reported as corrupted rather than as a version skew. \
             Sweep the iceoryx2 root once after the upgrade"
        }
        // 0.10 additions. A service TAG is the per-node marker iceoryx2 writes
        // so a dead node's sweep can find the services it held; failing to
        // create one is a filesystem or descriptor problem in the iceoryx2
        // root, not a Cerulion configuration problem, and without the remedy
        // the operator reads only the variant name.
        PublishSubscribeOpenError::UnableToCreateServiceTag => {
            "; this process could not write its node's service tag under the \
             iceoryx2 root, so the service was opened and then abandoned. \
             Check that the root is writable and not full (`df`), and that \
             the open-file limit is not exhausted (`ulimit -n 65536`); a root \
             owned by another user is the other common cause"
        }
        _ => "",
    }
}

/// The event-service twin:
/// environment remedies for `EventOpenOrCreateError`, shared by
/// `open_topic_services` and `create_subscriber_open_only`. Verified
/// against iceoryx2 (event.rs:359-372): the event
/// `open_or_create` retry set is only {AlreadyExists,
/// IsBeingCreatedByAnotherInstance}, so BOTH the open- and create-side
/// corruption/hangs variants need arms (create-side corruption is the
/// realistic crashed-peer case: orphaned dynamic config, event.rs:529).
fn event_env_hint(e: &iceoryx2::service::builder::event::EventOpenOrCreateError) -> &'static str {
    use iceoryx2::service::builder::event::{
        EventCreateError, EventOpenError, EventOpenOrCreateError,
    };
    match e {
        EventOpenOrCreateError::SystemInFlux => {
            "; another process is creating/removing this event \
             service at high frequency, or a crashed peer left stale \
             service state (the open-or-create retry gave up after its \
             creation timeout) \
             — retry after a moment; if it persists, remove the \
             stale iceoryx2 shared-memory artifacts (or reboot)"
        }
        EventOpenOrCreateError::EventOpenError(EventOpenError::ServiceInCorruptedState)
        | EventOpenOrCreateError::EventCreateError(EventCreateError::ServiceInCorruptedState) => {
            "; the event service's shared state is corrupted (a peer \
             likely crashed mid-operation) — remove the stale \
             iceoryx2 shared-memory artifacts (or reboot) before \
             reopening. NOTE: a LARGE graph more often hits this when \
             the process exhausts its open-file (fd) limit — every \
             node's services/ports consume fds, so a many-node graph \
             can blow past the default 1024; raise it with \
             `ulimit -n 65536` and retry before assuming corruption"
        }
        // iceoryx2 0.10 carries `HangsInCreation` on the Open half only (the
        // create-side variant was removed upstream).
        EventOpenOrCreateError::EventOpenError(EventOpenError::HangsInCreation) => {
            "; a peer crashed while creating this event service — \
             remove the stale iceoryx2 shared-memory artifacts (or \
             reboot) before reopening"
        }
        EventOpenOrCreateError::EventOpenError(EventOpenError::VersionMismatch) => {
            "; the existing event service was created by a process linking a \
             DIFFERENT iceoryx2 version. Every Cerulion process and every \
             node cdylib on one machine must be built against the same \
             `cerulion_core`, because each links its own iceoryx2 and the \
             two cannot share a service. Rebuild the node libraries against \
             the installed `cerulion` (`cerulion node build`), or stop the \
             process left over from the previous version"
        }
        EventOpenOrCreateError::EventOpenError(
            EventOpenError::DoesNotSupportRequestedMaxEventId,
        ) => {
            "; the existing event service carries a SMALLER event-id ceiling \
             than this process needs. It was created by an older Cerulion \
             whose event enum was shorter. Stop the older process and let \
             this one create the service"
        }
        // The three 0.10 variants that reached the operator as a bare name.
        EventOpenOrCreateError::EventOpenError(EventOpenError::UnableToCreateServiceTag)
        | EventOpenOrCreateError::EventCreateError(EventCreateError::UnableToCreateServiceTag) => {
            "; this process could not write its node's service tag for the \
             event service under the iceoryx2 root. Check that the root is \
             writable and not full (`df`), and that the open-file limit is not \
             exhausted (`ulimit -n 65536`); a root owned by another user is \
             the other common cause"
        }
        EventOpenOrCreateError::EventCreateError(
            EventCreateError::ServiceConfigCouldNotBeCreated,
        ) => {
            "; the event service's static config could not be written under \
             the iceoryx2 root, so the service does not exist. Same causes as \
             a failed service tag: a root that is not writable, is full, or \
             belongs to another user, or an exhausted open-file limit \
             (`ulimit -n 65536`)"
        }
        // Not an environment failure at all: a Cerulion-side ceiling mistake,
        // so the remedy names the constant rather than the filesystem.
        EventOpenOrCreateError::EventCreateError(
            EventCreateError::EventIdExceedsMaxSupportedValue,
        ) => {
            "; the event-id ceiling this process asked for exceeds what \
             iceoryx2 supports on this platform. Cerulion sizes it from \
             `PubSubEvent::MAX_ID`, so this means the event enum grew past \
             the platform's limit and the transport, not the operator, has to \
             change: report it with the platform and the ceiling in the error"
        }
        _ => "",
    }
}

/// A failure of [`TransportManager::open_topic_services`], carrying
/// the mapped [`TransportError`] PLUS the one classification a caller cannot
/// recover from it.
///
/// `map_err` flattens the iceoryx2 error into a reason STRING, so by the time a
/// caller sees the `TransportError` the variant is gone. Every caller but one is
/// happy with that (they propagate). The exception is
/// [`TransportManager::create_ingress_publisher`]'s fallback, which
/// retries at the stock buffer ceiling and then WARNS — and the warn names a
/// cause, so it must know whether the cause was actually observed. Recovering it
/// by matching the reason text would be the message-text-classification
/// anti-pattern this repo bans; recovering it structurally is this type.
struct OpenServicesFailure {
    error: TransportError,
    /// The open was refused because the service ALREADY EXISTS with a smaller
    /// `subscriber_max_buffer_size` than this opener required — iceoryx2's
    /// `DoesNotSupportRequestedMinBufferSize`, the ONLY variant that proves a
    /// shallower incumbent service exists. Every other failure (flux,
    /// corruption, type skew, a port-cap mismatch on a different axis) says
    /// nothing about the buffer ceiling.
    buffer_ceiling_refused: bool,
}

impl OpenServicesFailure {
    /// The degrade an ingress route reports when the raised buffer
    /// ceiling was refused and the STOCK retry succeeded.
    ///
    /// Two arms, because the fallback catches every error class and only ONE of
    /// them licenses naming a culprit. The blame arm tells an operator to go
    /// stop an earlier opener; on a transient failure (`SystemInFlux`, an
    /// environment error) followed by a successful stock retry there may be no
    /// earlier opener at all, and sending someone to hunt for one is worse than
    /// saying less.
    ///
    /// Both arms report the raised failure verbatim in the `reason` field, so
    /// nothing is hidden either way — the difference is only what the prose
    /// CLAIMS.
    ///
    /// A METHOD on the failure, taking no argument, rather than a free function
    /// over a `bool`: the call site then has no discriminant to pass, so the
    /// unconditional report this replaced cannot be written back by hand at the
    /// call site — only by editing the arms below, which the oracle test
    /// `the_ingress_fallback_blames_an_earlier_opener_only_when_one_is_proven`
    /// catches. (The transient arm is not reachable from any black-box test:
    /// the raised and stock legs differ only in `subscriber_max_buffer_size`,
    /// so every non-ceiling failure the raised open can hit is hit identically
    /// by the stock retry.)
    fn ingress_fallback_degrade_message(&self) -> &'static str {
        if self.buffer_ceiling_refused {
            "ingress route attached to a SHALLOWER pre-existing service than \
             this route would provision — the service was created by an earlier \
             opener (e.g. `cerulion topic echo`, or a previous run), and its \
             buffer ceiling is fixed at create. The route works, but at a kHz \
             commit rate its tap queue may overflow under a recorder stall. To \
             get the deeper queue, stop the earlier opener and let the route \
             create the service first."
        } else {
            "ingress route attached at the STOCK buffer ceiling — the deeper \
             ingress ceiling was refused and the stock retry then succeeded. \
             The refusal is reported verbatim in `reason`; it does NOT establish \
             that anything else created the service, so there is nothing here to \
             go and stop. The route works, but at a kHz commit rate its tap \
             queue may overflow under a recorder stall."
        }
    }
}

impl From<TransportError> for OpenServicesFailure {
    /// Failures raised OUTSIDE the data-service open — the choke-point config
    /// guards, the service-name conversions, the event-service open — carry no
    /// buffer-ceiling verdict, so they classify `false`. That is the safe
    /// direction: the blame wording is gated ON the flag, so an unclassified
    /// failure gets the cause-neutral message.
    fn from(error: TransportError) -> Self {
        OpenServicesFailure {
            error,
            buffer_ceiling_refused: false,
        }
    }
}

impl From<OpenServicesFailure> for TransportError {
    fn from(f: OpenServicesFailure) -> Self {
        f.error
    }
}

/// The publisher-port builder for a service whose history is a create-leg
/// floor (`history_is_floor`): the port retains its own `history_size` of sent
/// frames for late subscribers, so a publisher that asks for none keeps no
/// sent frame out of its pool and its next loan takes the slot its subscribers
/// just released. On any other service the port retains the service history.
#[cfg(iceoryx2_publisher_history)]
fn retain_own_history<'a>(
    builder: iceoryx2::service::port_factory::publisher::PortFactoryPublisher<
        'a,
        CerService,
        [u8],
        (),
    >,
    history_is_floor: bool,
    history_size: usize,
) -> iceoryx2::service::port_factory::publisher::PortFactoryPublisher<'a, CerService, [u8], ()> {
    if history_is_floor {
        builder.history_size(history_size)
    } else {
        builder
    }
}

/// An iceoryx2 without a per-publisher history size (the released 0.10.0, or a
/// fork revision before it) sizes every publisher's retained ring from the
/// service, so the builder is returned unchanged and a publisher on a floored
/// service retains the whole floor.
#[cfg(not(iceoryx2_publisher_history))]
fn retain_own_history<'a>(
    builder: iceoryx2::service::port_factory::publisher::PortFactoryPublisher<
        'a,
        CerService,
        [u8],
        (),
    >,
    _history_is_floor: bool,
    _history_size: usize,
) -> iceoryx2::service::port_factory::publisher::PortFactoryPublisher<'a, CerService, [u8], ()> {
    builder
}

/// How many sent frames `publisher` retains for late subscribers, as its port
/// reports it.
#[cfg(iceoryx2_publisher_history)]
fn retained_history(
    publisher: &iceoryx2::port::publisher::Publisher<CerService, [u8], ()>,
    _data_service: &iceoryx2::service::port_factory::publish_subscribe::PortFactory<
        CerService,
        [u8],
        (),
    >,
) -> usize {
    publisher.history_size()
}

/// How many sent frames `publisher` retains for late subscribers: under an
/// iceoryx2 without a per-publisher history size (the released 0.10.0, or a
/// fork revision before it) every port retains the service history.
/// iceoryx2's `.history_size(N)` open check is at-least, so that can exceed
/// the publisher's own request when someone created the service deeper.
#[cfg(not(iceoryx2_publisher_history))]
fn retained_history(
    _publisher: &iceoryx2::port::publisher::Publisher<CerService, [u8], ()>,
    data_service: &iceoryx2::service::port_factory::publish_subscribe::PortFactory<
        CerService,
        [u8],
        (),
    >,
) -> usize {
    data_service.static_config().history_size()
}

/// Is this open failure the BUFFER-CEILING refusal — i.e. does it
/// prove a shallower service already exists?
///
/// Split out as a pure function so the classification is oracle-testable
/// against the whole error surface rather than only against whatever an
/// integration test can provoke over real transport (the transient variants
/// cannot be provoked on demand at all).
fn is_buffer_ceiling_refusal(
    e: &iceoryx2::service::builder::publish_subscribe::PublishSubscribeOpenOrCreateError,
) -> bool {
    use iceoryx2::service::builder::publish_subscribe::{
        PublishSubscribeOpenError, PublishSubscribeOpenOrCreateError,
    };
    matches!(
        e,
        PublishSubscribeOpenOrCreateError::PublishSubscribeOpenError(
            PublishSubscribeOpenError::DoesNotSupportRequestedMinBufferSize
        )
    )
}

/// Test-only ledger of control-channel CREATIONS per manager (see
/// [`TransportManager::dynamic_egress_channel_creations_for_test`]). Keyed by
/// the manager's iceoryx2 node id — unique per node for the life of the
/// process — rather than a process-global counter, because the pinning test
/// binary runs its tests in PARALLEL and every sibling test's first
/// registration creates a channel of its own. A `Vec` behind a `const`-
/// constructible `Mutex` (no `HashMap::new` in a static); the ledger is tiny.
#[cfg(any(test, feature = "test-helpers"))]
mod control_channel_creations {
    use std::sync::Mutex;

    static LEDGER: Mutex<Vec<(String, u64)>> = Mutex::new(Vec::new());

    fn key(node: &iceoryx2::node::Node<super::CerService>) -> String {
        format!("{:?}", node.id())
    }

    pub(super) fn note(node: &iceoryx2::node::Node<super::CerService>) {
        let key = key(node);
        let mut ledger = LEDGER.lock().unwrap_or_else(|e| e.into_inner());
        match ledger.iter_mut().find(|(k, _)| *k == key) {
            Some((_, n)) => *n += 1,
            None => ledger.push((key, 1)),
        }
    }

    pub(super) fn count(node: &iceoryx2::node::Node<super::CerService>) -> u64 {
        let key = key(node);
        LEDGER
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .iter()
            .find(|(k, _)| *k == key)
            .map_or(0, |(_, n)| *n)
    }
}

/// See [`TransportManager::external_publisher_probe`].
pub struct ExternalPublisherProbe {
    data_service:
        iceoryx2::service::port_factory::publish_subscribe::PortFactory<CerService, [u8], ()>,
}

impl ExternalPublisherProbe {
    /// Publishers currently attached to the topic (iceoryx2 dynamic
    /// config — live ports; a crashed producer's stale port is reclaimed by the
    /// runtime's explicit liveliness sweep, NOT on open — iceoryx2's on-open
    /// auto-cleanup is disabled).
    pub fn live_publishers(&self) -> usize {
        self.data_service.dynamic_config().number_of_publishers()
    }
}

/// An opaque dead-node reclaimer the graph
/// runtime's liveliness sweep calls once per sweep so a CRASHED publisher's
/// stale iceoryx2 port is reclaimed (and `number_of_publishers()` drops),
/// making the crash observable by the very next probe read.
///
/// A graceful disconnect (`Publisher::drop`) decrements the dynamic count
/// immediately and needs no cleanup. A crash leaves no `Drop`, so the dead
/// process's registered port lingers in `number_of_publishers()` until
/// iceoryx2's dead-node cleanup reclaims it. The transport DISABLES iceoryx2's
/// automatic on-open/create/destroy cleanup (a co-resident cdylib's separate
/// iceoryx2 copy would otherwise reap the live host node — the same-PID liveness
/// defeat), so this handle is how the runtime reclaims a crashed port at all: the
/// sweep drives `try_cleanup_dead_nodes` explicitly, once per sweep.
///
/// Holds only a CLONE of the iceoryx2 `Config` (not the `Node`): the cleanup
/// API is an associated fn keyed by config, so the runtime can reclaim dead
/// nodes WITHOUT holding the transport, and the iceoryx2 `Config`/`Node` types
/// stay confined to this module (runtime.rs sees only this opaque struct).
pub struct LivelinessCleaner {
    /// A clone of the iceoryx2 node's config (iceoryx2 `Config` is `Clone`).
    config: iceoryx2::config::Config,
    /// Test-only invocation counter so a test can prove the runtime calls
    /// `cleanup_dead_nodes` once per sweep. Cfg-gated so production builds
    /// carry zero overhead (the field doesn't exist).
    #[cfg(any(test, feature = "test-helpers"))]
    call_count: Arc<AtomicU64>,
}

/// Set the first time a liveliness sweep cannot mint its node, so the cause is
/// reported loudly once per process and at `debug` afterwards. Process global
/// rather than per cleaner: one line about a broken sweep is the useful number,
/// and a cleaner is rebuilt per transport.
static SWEEP_NODE_FAILURE: std::sync::Mutex<failure_regime_latch::FailureRegimeLatch> =
    std::sync::Mutex::new(failure_regime_latch::FailureRegimeLatch::new());

impl LivelinessCleaner {
    /// Reclaim the stale system resources of all dead iceoryx2 nodes (a
    /// non-blocking `Duration::ZERO` registry scan — `try_cleanup_dead_nodes`).
    ///
    /// Cleanup failure is NON-FATAL: a crashed port simply isn't reclaimed
    /// THIS sweep (the next sweep retries). Permission/contention skips are
    /// expected, so the outcome is traced at `trace!`, never surfaced as an
    /// error.
    pub(crate) fn cleanup_dead_nodes(&self) {
        #[cfg(any(test, feature = "test-helpers"))]
        self.call_count.fetch_add(1, Ordering::Relaxed);

        // iceoryx2 carries `try_cleanup_dead_nodes` on `&Node`, so the sweep
        // needs a node in the namespace it is cleaning, and this cleaner
        // deliberately does not hold the transport. Mint a transient one, from
        // a config whose implicit sweeps are OFF: a node built with iceoryx2's
        // defaults reaps on creation and again on destruction, which would make
        // the explicit call below report zero for work it had already done, and
        // which is the runtime auto-reap `disable_auto_dead_node_cleanup`
        // exists to forbid. A node that cannot be created is the same non-fatal
        // skip a failed cleanup already was.
        let sweep_config = dead_node_sweep::sweep_node_config(&self.config);
        let node = match NodeBuilder::new()
            .config(&sweep_config)
            .create::<CerService>()
        {
            Ok(node) => node,
            Err(e) => {
                // Non-fatal, but not silent. A failed cleanup skips ONE dead
                // node and the next sweep retries it; a node that cannot be
                // created skips the whole sweep, and if the cause is permanent
                // it skips every sweep for the life of the process with nothing
                // to read. So the cause is always carried, and the first
                // occurrence is loud enough to find.
                // The shared flood-suppression latch, never a hand-rolled flag: a
                // `swap(true)` never resets, so a sweep that recovers and fails
                // again months later says nothing. The latch reopens its regime
                // after a success, re-announces at each decade, and carries the
                // suppressed count.
                match failure_regime_latch::lock_regime_latch(&SWEEP_NODE_FAILURE).on_failure() {
                    failure_regime_latch::RegimeDecision::Loud => tracing::warn!(
                        error = ?e,
                        "liveliness sweep: could not create the node the dead-node cleanup runs \
                         from, so no dead node will be reclaimed by this process until it can"
                    ),
                    failure_regime_latch::RegimeDecision::StillFailing { total, suppressed } => {
                        tracing::warn!(
                            error = ?e,
                            total,
                            suppressed,
                            "liveliness sweep: still cannot create the node the dead-node cleanup \
                             runs from, so no dead node has been reclaimed by this process"
                        )
                    }
                    failure_regime_latch::RegimeDecision::Suppressed { suppressed } => {
                        tracing::debug!(
                            error = ?e,
                            suppressed,
                            "liveliness sweep: dead-node cleanup skipped (no node)"
                        )
                    }
                }
                return;
            }
        };
        // A created node CLOSES the regime, which is what makes the next failure
        // loud again instead of permanently silent.
        if let Some(suppressed) =
            failure_regime_latch::lock_regime_latch(&SWEEP_NODE_FAILURE).on_success()
        {
            tracing::info!(
                suppressed,
                "liveliness sweep: the dead-node cleanup node can be created again"
            );
        }
        let state = node.try_cleanup_dead_nodes();
        tracing::trace!(
            cleanups = state.cleanups,
            failed_cleanups = state.failed_cleanups,
            "liveliness sweep: dead-node cleanup pass"
        );
    }

    /// Test-only: how many times `Self::cleanup_dead_nodes` has been called
    /// (so a test can assert the runtime invokes it once per sweep).
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn call_count(&self) -> u64 {
        self.call_count.load(Ordering::Relaxed)
    }

    /// Test-only: the shared invocation counter itself, so the owner can keep
    /// reading it after this cleaner has moved onto the reclaim thread.
    #[cfg(any(test, feature = "test-helpers"))]
    pub(crate) fn call_count_handle(&self) -> Arc<AtomicU64> {
        Arc::clone(&self.call_count)
    }
}

/// Who owns a network→local ingress bridge, which decides whether the bridge
/// carries the shared-memory network mirror identity marker a topic observer
/// routes on ([`TransportManager::is_network_mirror`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum IngressIdentity {
    /// A shared desk mirror (`cerulion-netd`, the remote plane): marked, so an
    /// automatic observer demands it through netd and a local-scope observer
    /// refuses it.
    NetworkMirror,
    /// A graph's own per-run gateway re-injecting a declared `ingress:` topic:
    /// unmarked, part of that run's local topic set.
    RunGateway,
}

/// Singleton transport manager owning the iceoryx2 node.
///
/// Provides factory methods for creating publishers and subscribers.
/// Uses `OnceLock` for zero-overhead singleton access after initialization.
pub struct TransportManager {
    /// Field ORDER is load-bearing: `network` is declared BEFORE
    /// `node` so it drops FIRST. The `NetworkManager`'s ingress registry holds
    /// LOCAL iceoryx2 publishers (the re-injection ports); dropping the network
    /// manager first tears those ports down while the iceoryx2 `node` handle
    /// below is still alive — the normal ports-before-node teardown order.
    /// (Construction sites use named struct literals, so they are unaffected.)
    network: Option<Arc<NetworkManager>>,
    node: Node<CerService>,
    clock: Arc<dyn Clock>,
    subscriber_buffer_size: usize,
    bridge_mgr: Arc<TopicBridgeManager>,
    /// Latched-idempotent guard for [`Self::start_network_bridge_watch`]
    /// — the liveliness watch task registers exactly ONE network-subscriber ref
    /// no matter how many times graph build calls the start hook (once per
    /// egress topic is expected), so the task runs for the manager's lifetime
    /// and `NetworkManager::Drop` stops it. Fully-qualified atomics in the
    /// accessors (the module's `Ordering` import is test-gated).
    network_watch_started: std::sync::atomic::AtomicBool,
    /// Degraded-provisioning warns are
    /// once per (topic, port kind) per MANAGER (= per process under the
    /// production `init()` singleton; per-test managers warn
    /// independently) — `open_topic_services` runs for the producer's
    /// publisher and every body/trigger-drain subscriber of a graph
    /// topic, and the degradation is a property of the TOPIC's
    /// pre-existing service, not of each open. Cold path (service open
    /// only).
    degraded_warned: std::sync::Mutex<std::collections::HashSet<(String, &'static str)>>,
    /// The lazily-created runtime-egress REGISTRATION CHANNEL (writer
    /// side) — `None` until the first [`Self::register_dynamic_egress_topic`]
    /// call opens the `/__cerulion/gateway_topics` control service + starts the
    /// republish thread. A network-free worker (a `ros2 attach` robot's dds_bridge)
    /// pushes its runtime raw-route registrations over this to the separate
    /// gateway process. Held behind a `Mutex<Option<..>>` so creation is lazy +
    /// fallible (service open); the channel + its republish thread live for the
    /// manager's lifetime and are joined on manager Drop. See
    /// [`reg_channel`].
    /// `Arc` so a registration can run OUTSIDE this lock: the guard is held
    /// only to install-if-empty / clone the handle, never across the
    /// panic-capable iceoryx2 work (see `dynamic_egress_channel`).
    dynamic_egress: std::sync::Mutex<Option<Arc<reg_channel::RegistrationChannel>>>,
    /// Serializes channel CREATION only (never registration sends — those run
    /// with no lock held): held across the one open+install in
    /// `dynamic_egress_channel`, so exactly ONE control publisher is ever
    /// opened per process. N first registrations racing on an empty slot used
    /// to EACH open a publisher before one won the install, and the control
    /// service caps writers at `REG_CHANNEL_MAX_WRITERS` — a large-enough
    /// concurrent burst exhausted the cap and the losers stayed unregistered.
    dynamic_egress_create: std::sync::Mutex<()>,
    /// The INGRESS-BUILD progress channel writer — `None` until the
    /// first [`Self::note_ingress_route_created`] call (i.e. the first runtime
    /// ingress route this process creates), so a manager that never bridges
    /// anything opens no service and costs nothing. Held behind a
    /// `Mutex<Option<..>>` so creation is lazy + fallible (service open); the
    /// channel + its republish thread live for the manager's lifetime and are
    /// joined on manager Drop. See [`ingress_build`].
    ingress_build: std::sync::Mutex<Option<ingress_build::IngressBuildChannel>>,
    /// Topic -> the wire `sequence` a RESTORED publisher's
    /// first frame carries. EMPTY on every live path and on every from-start
    /// replay, so those are byte-unchanged; a mid-run restore fills it from
    /// the seed ladder before the graph build. Read once per publisher
    /// creation (cold path), never on publish. See
    /// [`Self::set_replay_sequence_seeds`].
    replay_sequence_seeds: std::sync::Mutex<std::collections::BTreeMap<String, u32>>,
    /// The lazily-created MIRROR-PROVENANCE registry (writer
    /// side) — `None` until the first [`Self::register_mirror_provenance`] call
    /// opens the `/__cerulion/mirrors` control service + starts the republish
    /// thread. A desk process that RE-INJECTS a remote topic into local SHM
    /// (vizd's `attach_remote`, `topic echo`'s auto-ingress, connectd's iroh
    /// re-inject) registers `(canonical topic, origin robot)` here so
    /// `cerulion topic list` folds the mirror into the REMOTE section instead of
    /// LOCAL (the "one data source = one topic" decision). Held behind a
    /// `Mutex<Option<..>>` so creation is lazy + fallible (service open); the
    /// registry + its republish thread live for the manager's lifetime and are
    /// joined on manager Drop (dropping = the mirror's provenance EXPIRES). See
    /// [`mirror_registry`].
    mirror_registry: std::sync::Mutex<Option<mirror_registry::MirrorRegistry>>,
    /// Construction-time self-reference (every constructor mints
    /// the manager via `Arc::new_cyclic`), so [`Self::arc_self`] can produce
    /// the OWNED `Arc` from any `&TransportManager` — the graph build chain's
    /// parameter shape. Exists so the runtime can hand the manager to
    /// `NodeContext` (context-carried transport): a CDYLIB node must NEVER
    /// resolve `TransportManager::get()` — the cdylib links its OWN copy of
    /// cerulion_core, whose `INSTANCE` static the host never initialized
    /// (the cross-linkage-unit global trap; ports already cross via
    /// NodeContext for exactly this reason).
    self_weak: std::sync::Weak<TransportManager>,
}

/// Return a clone of `config` with iceoryx2's automatic dead-node cleanup
/// DISABLED on every axis — the config EVERY [`TransportManager`] node is built
/// from must pass through here first.
///
/// iceoryx2 defaults all three auto-cleanup flags ON, on the linked release as
/// on 0.9.1 (`config.rs`: `global.service.cleanup_dead_nodes_on_open`,
/// `global.node.cleanup_dead_nodes_on_creation` / `_on_destruction`). On every
/// service open/create/destroy, auto-cleanup probes each registered node's
/// liveness and, judging it dead, reaps that node's services. The probe
/// short-circuits to Alive ONLY when the probing linkage unit's cached
/// `UniqueProcessId` equals the id the node's owner wrote into its context file
/// (`iceoryx2-bb-posix-0.9.1/src/process_state.rs` `ProcessMonitor::state`) — and
/// that id embeds a per-LINKAGE-UNIT counter (`unique_system_id.rs` `static
/// COUNTER`, cached in a per-linkage-unit `LazyLock`). A dlopen'd cdylib links
/// its OWN iceoryx2 copy, so its cached id never matches the host node's and the
/// probe falls through to an fcntl `F_GETLK` record-lock check. POSIX record
/// locks never conflict within one PID, so the cdylib reads the LIVE host node's
/// own `F_WRLCK` as unlocked → judges it DEAD → reaps every service the host owns
/// (observed: a cdylib raw-route service-open mid-run unlinked all 8 host topic
/// services). Runtime auto-reap is therefore forbidden; crash-recovery runs ONCE
/// at host init instead (`startup_dead_node_sweep`), where the host linkage unit
/// sees its own just-created node Alive via the same-id fast path and no peer
/// iceoryx2 copy is loaded yet.
// `pub(crate)` since `flashback::channel` mints its own transient
// node exactly as `run_registry` does, and it lives OUTSIDE this module (see
// `flashback.rs`). Every caller is still in
// this crate; widening it further would invite an out-of-crate node mint that
// skips the rest of the manager's contract.
pub(crate) fn disable_auto_dead_node_cleanup(
    mut config: iceoryx2::config::Config,
) -> iceoryx2::config::Config {
    config.global.service.cleanup_dead_nodes_on_open = false;
    config.global.node.cleanup_dead_nodes_on_creation = false;
    config.global.node.cleanup_dead_nodes_on_destruction = false;
    config
}

/// The iceoryx2 `Config` the singleton [`TransportManager::init`] path builds its
/// node from — the shared-config arm clones the supervisor-minted `Some` value,
/// the default arm starts from `iceoryx2::config::Config::global_config()` (what
/// `NodeBuilder`'s own no-config path resolves to), and BOTH pass through
/// [`disable_auto_dead_node_cleanup`] (never trust callers to have disabled the
/// flags themselves). Shared with a test seam so the arm-selection cannot drift
/// from the pins.
fn resolve_singleton_node_config(
    ix_config: Option<iceoryx2::config::Config>,
) -> iceoryx2::config::Config {
    disable_auto_dead_node_cleanup(
        ix_config.unwrap_or_else(|| iceoryx2::config::Config::global_config().clone()),
    )
}

/// Run iceoryx2's explicit dead-node reaper ONCE at host-manager init, on the
/// host linkage unit, before any cdylib is loaded.
///
/// [`disable_auto_dead_node_cleanup`] turns OFF iceoryx2's automatic
/// crash-recovery reaping to defend the live host node from a co-resident
/// cdylib's same-PID liveness defeat. This restores the crash-recovery half at
/// the ONE moment it is provably safe: at host init the only iceoryx2 nodes in
/// the process are the host's own (which the host linkage unit correctly sees
/// Alive via the same-`UniqueProcessId` fast path), so the reaper only removes
/// the stale resources of nodes left by PRIOR crashed processes. Failure is
/// non-fatal (permission/contention skips are expected); the outcome is logged
/// once as a breadcrumb.
fn startup_dead_node_sweep(config: &iceoryx2::config::Config) {
    // BOUNDED (see `dead_node_sweep`'s header for the measurement): the per-node
    // cost includes listing the whole shared-memory namespace, which on macOS is
    // a full `readdir` of `/tmp`. Unbounded, this ran before the first log line
    // of every process that builds a manager — graph, worker, bagd, netd — and
    // could silently delay bring-up by MINUTES on a host with accumulated
    // residue. `cerulion clean` keeps the unbounded sweep.
    let state = dead_node_sweep::cleanup_dead_nodes_bounded(
        config,
        dead_node_sweep::STARTUP_DEAD_NODE_SWEEP_BUDGET,
    );
    report_startup_dead_node_sweep(&state);
}

/// Report what the startup sweep did, at the level each outcome earns.
///
/// Split from [`startup_dead_node_sweep`] so the three arms can be driven by
/// hand-built [`dead_node_sweep::BoundedCleanup`] values (a real failed
/// removal needs a dead node owned by another user, which no test can mint):
/// pinned by `startup_sweep_report_*` in this module's tests.
fn report_startup_dead_node_sweep(state: &dead_node_sweep::BoundedCleanup) {
    // A removal that FAILED is a fault with an operator remedy (permissions,
    // or version skew after an upgrade) and the sweep counts it silently, so
    // this line is its only surface: it stays a warn. A sweep that only
    // succeeded (or found nothing) is startup bookkeeping and rides `debug!`.
    if state.failed_cleanups > 0 {
        tracing::warn!(
            cleaned = state.cleanups,
            failed = state.failed_cleanups,
            "startup dead-node sweep could not reclaim some dead iceoryx2 node state \
             (typically permission errors when the dead node belonged to a different user, \
             or post-upgrade version skew); run `cerulion clean` to retry"
        );
    } else {
        tracing::debug!(
            cleaned = state.cleanups,
            failed = state.failed_cleanups,
            "startup dead-node sweep (runtime auto-cleanup disabled)"
        );
    }
    if state.budget_exhausted() {
        // A SEPARATE arm from the counts above: those are nodes the sweep tried, this
        // is nodes it never reached. The remedy differs (there, permissions;
        // here, the sweep that has no deadline), so collapsing them would send
        // an operator to the wrong fix.
        tracing::warn!(
            cleaned = state.cleanups,
            deferred = state.deferred,
            budget_ms = dead_node_sweep::STARTUP_DEAD_NODE_SWEEP_BUDGET.as_millis() as u64,
            "iceoryx2 dead-node sweep ran out of its startup budget — this process left stale \
             state behind rather than delaying bring-up. It is reclaimed progressively by later \
             runs; run `cerulion clean` to sweep it all at once"
        );
    }
}

/// The SHM-service-discovery IDENTITY of an iceoryx2 `Config` — every field that
/// determines WHICH shared-memory files a pub/sub topic (and node) resolves to.
/// Two managers sharing this identity discover the SAME services; a manager on a
/// different identity cannot see the other's SHM topics at all.
///
/// `cerulion-netd`'s egress plane compares a forwarded producing
/// run's identity ([`ix_config_shm_identity_from_json`]) against netd's
/// shared-session identity ([`TransportManager::iox_shm_identity`]) before its
/// embedded gateway taps the run's topics. The identity must be COMPLETE:
/// iceoryx2 discovers a service's static config under
/// `root_path + global.service.directory` (default `services`), its nodes under
/// `root_path + global.node.directory` (default `nodes`), and resolves each of a
/// service's SHM files by a per-file SUFFIX
/// (`service/config_scheme.rs`). Two configs sharing only
/// `(root_path, prefix)` but differing in ANY of those discover DIFFERENT
/// services — so an identity of `(root_path, prefix)` alone would report a MATCH
/// while netd taps its OWN (empty) service directory, sees none of the run's
/// topics, and the run silently egresses NOTHING while believing it registered.
/// This type therefore carries every discovery-keying field so the compare
/// cannot make that mistake.
///
/// It deliberately EXCLUDES the three dead-node-cleanup flags
/// (`service.cleanup_dead_nodes_on_open`, `node.cleanup_dead_nodes_on_creation`
/// / `_on_destruction`): `resolve_singleton_node_config` disables them on
/// netd's config while a forwarded run's `global_config().clone()` snapshot
/// (`cerulion_cli_engine`'s `mint_deployment_ix_config`) leaves them ON, so
/// folding them in would FALSE-mismatch every common-case run onto a per-run
/// child. Those flags change cleanup BEHAVIOR, never which SHM files a service
/// resolves to, so they play no part in discovery identity. The node-management
/// suffixes (monitor / tag / global-mgmt file names living UNDER `node_dir`) are
/// likewise excluded — they name node-liveness/bookkeeping files, not a service's
/// data-plane SHM; `node_dir` captures the node partitioning at the directory
/// granularity, which is the discovery boundary that matters for egress.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IceoryxShmIdentity {
    /// `global.root_path` — the root every service/node directory hangs off.
    pub root_path: String,
    /// `global.prefix` — the segment-name prefix on every SHM file.
    pub prefix: String,
    /// `global.service.directory` — the directory scanned to discover (and
    /// resolve) a service's static config file.
    pub service_dir: String,
    /// `global.node.directory` — the directory under which nodes are discovered.
    pub node_dir: String,
    /// `global.service.static_config_storage_suffix` — the service static-config
    /// file suffix (THE file `open`/`list` resolves a service by name to).
    pub service_static_config_suffix: String,
    /// `global.service.dynamic_config_storage_suffix` — the service
    /// dynamic-config file suffix.
    pub service_dynamic_config_suffix: String,
    /// `global.service.data_segment_suffix` — the payload SHM segment suffix the
    /// egress tap actually READS.
    pub service_data_segment_suffix: String,
    /// `global.service.connection_suffix` — the pub↔sub connection SHM suffix.
    pub service_connection_suffix: String,
    /// `global.service.event_connection_suffix` — the event/notify connection SHM
    /// suffix.
    pub service_event_connection_suffix: String,
}

impl IceoryxShmIdentity {
    /// Read the SHM-discovery identity out of a resolved iceoryx2 `Config`. Cold
    /// path — one call per egress register / manager query.
    fn from_config(cfg: &iceoryx2::config::Config) -> Self {
        let g = &cfg.global;
        let s = &g.service;
        Self {
            root_path: g.root_path().to_string(),
            prefix: g.prefix.to_string(),
            service_dir: s.directory.to_string(),
            node_dir: g.node.directory.to_string(),
            service_static_config_suffix: s.static_config_storage_suffix.to_string(),
            service_dynamic_config_suffix: s.dynamic_config_storage_suffix.to_string(),
            service_data_segment_suffix: s.data_segment_suffix.to_string(),
            service_connection_suffix: s.connection_suffix.to_string(),
            service_event_connection_suffix: s.event_connection_suffix.to_string(),
        }
    }
}

impl std::fmt::Display for IceoryxShmIdentity {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "root_path='{}', prefix='{}', service_dir='{}', node_dir='{}', \
             suffixes[static='{}', dynamic='{}', data='{}', connection='{}', event='{}']",
            self.root_path,
            self.prefix,
            self.service_dir,
            self.node_dir,
            self.service_static_config_suffix,
            self.service_dynamic_config_suffix,
            self.service_data_segment_suffix,
            self.service_connection_suffix,
            self.service_event_connection_suffix,
        )
    }
}

/// Parse a serialized iceoryx2 `Config` JSON into its SHM-service-discovery
/// [`IceoryxShmIdentity`] — the same identity [`TransportManager::iox_shm_identity`]
/// reports for the SAME config. cerulion-netd hands a producing graph's
/// `ix_config_json` (the run's resolved iceoryx2 namespace) across the
/// `register_egress` verb; the egress plane compares THIS identity against netd's
/// shared-session manager before tapping, so a run on a DIFFERENT namespace is
/// refused (→ per-run gateway child) rather than silently tapped on the wrong one.
///
/// `Err` on an unparseable / non-`Config` JSON (a corrupt or wrong-shape
/// forward), surfaced LOUDLY by the caller — never a silent accept.
pub fn ix_config_shm_identity_from_json(json: &str) -> TransportResult<IceoryxShmIdentity> {
    let cfg: iceoryx2::config::Config =
        serde_json::from_str(json).map_err(|e| TransportError::InvalidTransportConfig {
            reason: format!("forwarded iceoryx2 Config JSON is not a valid Config: {e}"),
        })?;
    Ok(IceoryxShmIdentity::from_config(&cfg))
}

/// The outcome of a producer-count probe BEFORE it is
/// classified into the desk's liveness signal — separating a genuine count (incl. an
/// absent data service = a dead route) from a transient probe FAILURE. Lets
/// [`classify_producer_probe`] be a PURE, oracle-testable decision.
enum ProducerProbe {
    /// The data service opened; this many live publishers (`0` = a live-service dead route).
    Count(u32),
    /// The `{topic}/data` service does not exist — no producer ever created it: a dead
    /// route (the reported `/uslam/cloud_map` case), a known count of `0`.
    NoService,
    /// The probe itself FAILED (a transient iceoryx2 error — fd pressure, capacity, or
    /// an unprobeable name): the count is UNKNOWN, never a dead route.
    Failed,
}

/// PURE: classify a [`ProducerProbe`] into the desk liveness signal. A
/// KNOWN count — including a missing service (= a dead route) — is `Some`; a probe
/// FAILURE is `None` (UNKNOWN — the desk renders it as a plain row, NEVER dimmed as
/// dead, so a transient fd-pressure error can never dim a HEALTHY topic). Oracle-tested.
fn classify_producer_probe(probe: ProducerProbe) -> Option<u32> {
    match probe {
        ProducerProbe::Count(n) => Some(n),
        ProducerProbe::NoService => Some(0),
        ProducerProbe::Failed => None,
    }
}

/// How often
/// [`TransportManager::topic_publisher_count_checked`] may emit its probe-failure
/// `warn!`. Sustained iceoryx2 resource pressure would otherwise warn once per
/// catalogued topic per ~2 s sidebar refresh; a coarse debounce keeps the signal
/// LOUD-ONCE without flooding.
const PRODUCER_PROBE_WARN_DEBOUNCE: std::time::Duration = std::time::Duration::from_secs(30);

/// Emit the producer-probe-failure `warn!` at most once per
/// [`PRODUCER_PROBE_WARN_DEBOUNCE`] (process-global — fd pressure is a machine-wide
/// condition), carrying the offending topic + the iceoryx2 error.
fn debounced_producer_probe_warn(topic: &str, err: &dyn std::fmt::Display) {
    static LAST_WARN: std::sync::Mutex<Option<std::time::Instant>> = std::sync::Mutex::new(None);
    let now = std::time::Instant::now();
    let mut last = LAST_WARN.lock().unwrap_or_else(|e| e.into_inner());
    let due = last.is_none_or(|t| now.duration_since(t) >= PRODUCER_PROBE_WARN_DEBOUNCE);
    if due {
        *last = Some(now);
        drop(last);
        tracing::warn!(
            topic = %topic,
            error = %err,
            "producer-count probe failed for a catalogued topic — reporting UNKNOWN \
             liveness (the row renders plainly, never dimmed as dead); usually transient iceoryx2 \
             resource pressure (e.g. fd limits)"
        );
    }
}

impl TransportManager {
    /// Initialize the transport manager with the given configuration.
    ///
    /// Must be called once before `get()`. Subsequent calls return `Ok(Arc)` to
    /// the existing instance (config is ignored — but still validated: a zero
    /// `subscriber_buffer_size`, or a `node_name` iceoryx2 cannot represent,
    /// errs even when the singleton already exists).
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] if
    ///   [`TransportConfig::subscriber_buffer_size`] is out of range.
    /// - [`TransportError::UnrepresentableNodeName`] if
    ///   [`TransportConfig::node_name`] — derived from the graph's identity — is
    ///   too long for, or outside the charset of, an iceoryx2 node name. An
    ///   `.expect()` here would abort the process with no exit code and no
    ///   diagnostic on a path every `graph run` and every resim shares.
    /// - [`TransportError::NodeCreation`] if iceoryx2 cannot create the node,
    ///   for example within its `creation_timeout` when a stopped process left
    ///   stale shared memory state behind. Nothing is installed, so a later call
    ///   tries again.
    #[must_use = "transport initialization result must be checked"]
    pub fn init(config: TransportConfig) -> TransportResult<Arc<Self>> {
        Self::init_singleton(config, None)
    }

    /// Initialize the singleton on an EXPLICIT, shared iceoryx2 `Config` — the
    /// multi-process worker path.
    ///
    /// Every worker of a multi-process deployment is handed the SAME minted
    /// `Config` (a graph+nonce prefix) by the supervisor and calls this, so all
    /// workers land on ONE shared iceoryx2 namespace and their pub/sub connect.
    /// Unlike `init_for_test` (the test-only constructor, which returns a FRESH,
    /// non-singleton manager per call so parallel tests don't collide), this IS
    /// the process singleton — one worker = one process = one manager — so
    /// [`get`](Self::get) works throughout the worker. Like [`init`](Self::init),
    /// the config is honored only on the first (initializing) call.
    #[must_use = "transport initialization result must be checked"]
    pub fn init_with_config(
        config: TransportConfig,
        ix_config: iceoryx2::config::Config,
    ) -> TransportResult<Arc<Self>> {
        Self::init_singleton(config, Some(ix_config))
    }

    /// Shared singleton constructor behind [`init`](Self::init) (`ix_config =
    /// None` → iceoryx2's global default; single-process monolith) and
    /// [`init_with_config`](Self::init_with_config) (`Some` → a supervisor-minted
    /// shared config; multi-process workers). The node builder pins the explicit
    /// config only when one is handed; otherwise it is byte-for-byte the original
    /// default-config `init` path.
    fn init_singleton(
        config: TransportConfig,
        ix_config: Option<iceoryx2::config::Config>,
    ) -> TransportResult<Arc<Self>> {
        // Install the contained-panic hook suppressor at
        // manager construction — the one point provably BEFORE a state-carrier
        // capture fork is reachable (arming a recorder needs a live manager),
        // so the `Once`-guarded `set_hook` WRITE never races a fork. See the
        // hook-suppression section in `reg_channel.rs` and the invariant in
        // `state_carrier/hook.rs`.
        reg_channel::install_contained_panic_hook_suppressor();
        // Raise the open-file soft limit before the iceoryx2 node exists:
        // every port holds a file open, and a graph's start burst outgrows the
        // usual 1024. Once per process (see `crate::fd_limit`).
        #[cfg(unix)]
        crate::fd_limit::raise_open_file_limit();
        validate_subscriber_buffer_size(config.subscriber_buffer_size)?;
        // The node name is converted HERE, before the singleton is consulted:
        // the node is built only on the FIRST init, so an unrepresentable name
        // handed to a LATER call would be silently ignored rather than refused.
        // Validating up front makes the verdict order-independent: the same
        // config gets the same answer whether or not this process has already
        // initialised. A name that cannot identify a node is a broken config
        // even when this call would have reused an existing manager.
        //
        // Nothing has been created at this point, so a refusal leaves no
        // transport state behind: `INSTANCE` stays unset.
        let node_name = node_name_or_refusal(config.node_name.as_str())?;
        refuse_unsupported_android_shm(config.node_name.as_str())?;
        if ix_config.is_some() {
            if let Err(reason) = crate::transport::kind::refuse_cross_process_peer(
                "joining another process's transport namespace \
                     (TransportManager::init_with_config)",
            ) {
                return Err(TransportError::NodeCreation {
                    node_name: config.node_name.clone(),
                    reason,
                });
            }
        }
        // Defensive: a supervisor-minted shared config is honored ONLY on
        // the singleton's FIRST init. If the process already initialized the
        // transport (e.g. a stray default-config `init()`), the code below
        // silently returns THAT manager and IGNORES `ix_config` — the worker would
        // then be on the WRONG iceoryx2 namespace and its cross-group pub/sub would
        // silently never connect. The worker entry is the first init today (so this
        // is latent), but warn loudly at the boundary so a silent misroute can never
        // be introduced quietly later.
        if ix_config.is_some() && INSTANCE.get().is_some() {
            tracing::warn!(
                "init_with_config: transport singleton already initialized — the supplied shared \
                 iceoryx2 config is IGNORED; this process keeps its existing namespace and may fail \
                 to connect to co-resident workers"
            );
        }
        if let Some(existing) = INSTANCE.get() {
            return Ok(Arc::clone(existing));
        }
        // A poisoned lock guards no data: it only means an earlier first init
        // panicked, and `INSTANCE` is still unset, so this call builds anew.
        let _init = INSTANCE_INIT
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some(existing) = INSTANCE.get() {
            return Ok(Arc::clone(existing));
        }
        // Suppress iceoryx2 "No config file was loaded" warning. Cerulion uses
        // iceoryx2's defaults intentionally; no custom config file is needed.
        crate::iceoryx_logger::init_iceoryx_log_level_from_env();

        // Every node this manager builds runs on a config with
        // iceoryx2's automatic dead-node cleanup DISABLED (the same-PID cdylib
        // reap defeat, see disable_auto_dead_node_cleanup). The shared-config
        // arm pins the supervisor-minted config (multi-process workers); the
        // default arm is byte-identical to NodeBuilder's own no-config path
        // (Config::global_config()); resolve_singleton_node_config disables
        // the flags on either.
        let shared_config = ix_config.is_some();
        let ix_config = resolve_singleton_node_config(ix_config);
        // A failed creation returns before anything is installed, so the
        // singleton stays unset and a later call, for example after
        // `cerulion clean`, tries again.
        let node = NodeBuilder::new()
            .name(&node_name)
            .config(&ix_config)
            .create::<CerService>()
            .map_err(|e| TransportError::NodeCreation {
                node_name: config.node_name.clone(),
                reason: format!("{e:?}"),
            })?;

        // Restore iceoryx2's crash-recovery reaping at the ONE moment
        // it is safe: host init, before any cdylib is loaded, where the host
        // linkage unit sees its own just-created node Alive via the
        // same-UniqueProcessId fast path (runtime auto-reap stays off).
        startup_dead_node_sweep(&ix_config);

        // Detect operator-set Linux configs (shmem THP, bounded
        // RLIMIT_AS, near-exhausted vm.max_map_count) that break our
        // oversize-freely SHM assumption and warn loudly. Linux-only,
        // detect-and-warn only (never mutates a machine setting, never aborts);
        // no-op off Linux. Cold path: runs once per process at init.
        shm_guard::check_and_warn_shm_safety();

        // Lifecycle bookkeeping (every process that builds a manager would
        // otherwise print it): `debug!`.
        tracing::debug!(
            node_name = %config.node_name,
            shared_config,
            "transport manager initialized"
        );

        let network = config.network.map(|c| Arc::new(NetworkManager::new(c)));

        let manager = Arc::new_cyclic(|self_weak| Self {
            node,
            clock: config.clock,
            subscriber_buffer_size: config.subscriber_buffer_size,
            network,
            bridge_mgr: Arc::new(TopicBridgeManager::new()),
            degraded_warned: std::sync::Mutex::new(std::collections::HashSet::new()),
            network_watch_started: std::sync::atomic::AtomicBool::new(false),
            dynamic_egress: std::sync::Mutex::new(None),
            dynamic_egress_create: std::sync::Mutex::new(()),
            replay_sequence_seeds: std::sync::Mutex::new(std::collections::BTreeMap::new()),
            mirror_registry: std::sync::Mutex::new(None),
            ingress_build: std::sync::Mutex::new(None),
            self_weak: self_weak.clone(),
        });
        // `INSTANCE` is still unset: this call holds `INSTANCE_INIT`, and
        // only a holder of it installs a manager.
        Ok(Arc::clone(INSTANCE.get_or_init(|| manager)))
    }

    /// Initialize with default configuration.
    #[must_use = "transport initialization result must be checked"]
    pub fn init_default() -> TransportResult<Arc<Self>> {
        Self::init(TransportConfig::default())
    }

    /// Initialize the transport singleton pinned to an iceoryx2 `Config`
    /// deserialized from its JSON serialization.
    ///
    /// A thin wrapper over [`init_with_config`](Self::init_with_config) that
    /// deserializes the config here, so a downstream crate can join an explicit
    /// iceoryx2 SHM namespace WITHOUT taking a direct `iceoryx2` dependency (it
    /// only handles the opaque JSON string). This is the `bagd` recorder's
    /// hidden `--test-iox2-config` seam: a recorder launched by an integration
    /// test joins that test's ISOLATED per-test SHM namespace (the same
    /// serialized `Config` the multi-process supervisor hands its workers).
    ///
    /// # Errors
    ///
    /// [`TransportError::InvalidTransportConfig`] if `json` is not a valid
    /// serialized iceoryx2 `Config`; otherwise forwards
    /// [`init_with_config`](Self::init_with_config)'s result.
    #[must_use = "transport initialization result must be checked"]
    pub fn init_with_ix_config_json(
        config: TransportConfig,
        json: &str,
    ) -> TransportResult<Arc<Self>> {
        let ix_config: iceoryx2::config::Config =
            serde_json::from_str(json).map_err(|e| TransportError::InvalidTransportConfig {
                reason: format!("could not parse iceoryx2 Config from JSON: {e}"),
            })?;
        Self::init_with_config(config, ix_config)
    }

    /// Test-only: create a fresh `TransportManager` with a custom
    /// iceoryx2 `Config` (typically rooted at a `TempDir`-backed
    /// path via `iceoryx2::config::Config::set_root_path`). Each
    /// call returns an INDEPENDENT manager — does NOT consult the
    /// `OnceLock` singleton, so multiple per-test managers can
    /// coexist in the same process without colliding on iceoryx2's
    /// process-shared SHM region.
    ///
    /// Use the `cerulion_core::testing::iceoryx_test_config` helper
    /// to construct a per-test `Config` (iceoryx2's
    /// `generate_isolated_config` — a unique prefix under the shared
    /// test directory; no TempDir, no Drop cleanup).
    ///
    /// Lets `cargo test --workspace` run iceoryx-touching tests in
    /// parallel by giving each test its own SHM root. Without this,
    /// every iceoryx test must run with `--test-threads=1` to avoid
    /// clashing on `/tmp/iceoryx2/`.
    #[cfg(any(test, feature = "test-helpers"))]
    #[must_use = "transport initialization result must be checked"]
    pub fn init_for_test(
        config: TransportConfig,
        ix_config: iceoryx2::config::Config,
    ) -> TransportResult<Arc<Self>> {
        // Mirror of `init_singleton` — see the comment there.
        reg_channel::install_contained_panic_hook_suppressor();
        // Raise the open-file soft limit before the iceoryx2 node exists:
        // every port holds a file open, and a graph's start burst outgrows the
        // usual 1024. Once per process (see `crate::fd_limit`).
        #[cfg(unix)]
        crate::fd_limit::raise_open_file_limit();
        validate_subscriber_buffer_size(config.subscriber_buffer_size)?;
        crate::iceoryx_logger::init_iceoryx_log_level_from_env();

        // Fallible here too. `init_for_test` already returns a
        // `TransportResult`, so the `.expect()` bought nothing — and a test
        // fixture minting a hostile name is exactly where the refusal has to be
        // observable rather than an abort.
        let node_name = node_name_or_refusal(config.node_name.as_str())?;
        // Disable iceoryx2 auto dead-node cleanup on this per-test node
        // too (the never-trust-callers rule applies to test configs). No startup
        // sweep — a per-test manager is isolated per SHM root and short-lived.
        let ix_config = disable_auto_dead_node_cleanup(ix_config);
        let node = NodeBuilder::new()
            .name(&node_name)
            .config(&ix_config)
            .create::<CerService>()
            .map_err(|e| TransportError::NodeCreation {
                node_name: config.node_name.clone(),
                reason: format!("{e:?}"),
            })?;

        // Mirror `init()`: surface SHM-safety warnings once per
        // per-test manager (Linux-only; no-op off Linux).
        shm_guard::check_and_warn_shm_safety();

        let network = config.network.map(|c| Arc::new(NetworkManager::new(c)));

        // NOT stored in `INSTANCE` — fresh per-call so multiple
        // tests can each have their own SHM region.
        Ok(Arc::new_cyclic(|self_weak| Self {
            node,
            clock: config.clock,
            subscriber_buffer_size: config.subscriber_buffer_size,
            network,
            bridge_mgr: Arc::new(TopicBridgeManager::new()),
            degraded_warned: std::sync::Mutex::new(std::collections::HashSet::new()),
            network_watch_started: std::sync::atomic::AtomicBool::new(false),
            dynamic_egress: std::sync::Mutex::new(None),
            dynamic_egress_create: std::sync::Mutex::new(()),
            replay_sequence_seeds: std::sync::Mutex::new(std::collections::BTreeMap::new()),
            mirror_registry: std::sync::Mutex::new(None),
            ingress_build: std::sync::Mutex::new(None),
            self_weak: self_weak.clone(),
        }))
    }

    /// Create a FRESH, DETACHED `TransportManager` on an explicit
    /// iceoryx2 `Config` — a PRODUCTION second in-process iceoryx2 node that is
    /// deliberately NOT the process singleton.
    ///
    /// This is the always-compiled production twin of the test-only
    /// `init_for_test`: same fresh-per-call, non-singleton
    /// shape (it does NOT consult or populate the `INSTANCE` `OnceLock`), but
    /// available outside `cfg(test)`. It exists for the multi-process
    /// SUPERVISOR's DATA-PLANE pre-creation: the supervisor's own
    /// [`get`](Self::get) singleton is its PLANNING manager (the `cer_p_`
    /// namespace it builds the full graph against), but pre-creating the workers'
    /// graph-owned services requires a node on the WORKERS' shared runtime
    /// namespace (the minted `cer_r_`-style `Config` handed to `run-worker`
    /// children). The supervisor mints THAT node here, pre-creates every owned
    /// topic's services on it (holding the [`PrecreatedService`] handles for the
    /// workers' lifetime), and keeps its planning singleton untouched.
    ///
    /// Two iceoryx2 nodes in one process is INTENTIONAL here and must never be
    /// reached through [`get`](Self::get): callers hold the returned `Arc`
    /// directly. The caller passes the node's identity via
    /// [`TransportConfig::node_name`]; give it a role-distinct name (e.g. a
    /// `_data` suffix) for OBSERVABILITY — node listings and monitoring then
    /// attribute each in-process node to its job. That is hygiene, NOT
    /// collision avoidance: iceoryx2 keys node identity by a counter-derived
    /// `UniqueNodeId`, never by name (verified against the vendored 0.9.1
    /// source — `NodeCreationFailure` has no name-collision variant), and
    /// same-named nodes coexist routinely ([`TransportConfig::default`] names
    /// EVERY default-ns Cerulion process literally "cerulion"). Pass the
    /// shared workers' `Config` as `ix_config` so the pre-created services
    /// land where the workers will open them.
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] if
    ///   [`TransportConfig::subscriber_buffer_size`] is out of range.
    /// - [`TransportError::UnrepresentableNodeName`] if
    ///   [`TransportConfig::node_name`] is not a valid iceoryx2 node name
    ///   (the same refusal every constructor serves).
    /// - [`TransportError::NodeCreation`] if the iceoryx2 node cannot be created
    ///   on the supplied config. Per vendored 0.9.1, `NodeCreationFailure` is
    ///   exactly InsufficientPermissions / InternalError / SystemCorrupted —
    ///   a duplicate node NAME is NOT among them (identity is the
    ///   counter-derived `UniqueNodeId`). Every constructor returns a loud `Err`
    ///   here — a supervisor must be able to fail the deployment cleanly instead
    ///   of aborting the process. It is also returned with `local-transport`
    ///   because process-local services cannot be opened by other processes.
    #[must_use = "transport initialization result must be checked"]
    pub fn detached_with_config(
        config: TransportConfig,
        ix_config: iceoryx2::config::Config,
    ) -> TransportResult<Arc<Self>> {
        // Mirror of `init_singleton` — see the comment there.
        reg_channel::install_contained_panic_hook_suppressor();
        // Raise the open-file soft limit before the iceoryx2 node exists:
        // every port holds a file open, and a graph's start burst outgrows the
        // usual 1024. Once per process (see `crate::fd_limit`).
        #[cfg(unix)]
        crate::fd_limit::raise_open_file_limit();
        validate_subscriber_buffer_size(config.subscriber_buffer_size)?;
        crate::iceoryx_logger::init_iceoryx_log_level_from_env();

        // This constructor was ALREADY fallible here — it is the
        // precedent the two `.expect()` sites should have followed. It now goes
        // through the same helper, so all three constructors diagnose an
        // unrepresentable identity identically (length vs charset, with the two
        // numbers on the length arm) instead of one of them serving a bare
        // `{e:?}` behind a generic config error.
        let node_name = node_name_or_refusal(config.node_name.as_str())?;
        refuse_unsupported_android_shm(config.node_name.as_str())?;
        if let Err(reason) = crate::transport::kind::refuse_cross_process_peer(
            "pre-creating services for other processes \
                 (TransportManager::detached_with_config)",
        ) {
            return Err(TransportError::NodeCreation {
                node_name: config.node_name.clone(),
                reason,
            });
        }
        // Disable iceoryx2 auto dead-node cleanup on this detached
        // production node too — never trust the caller's config. No startup sweep:
        // the process singleton (the supervisor's planning manager) owns
        // crash-recovery for the deployment.
        let ix_config = disable_auto_dead_node_cleanup(ix_config);
        let node = NodeBuilder::new()
            .name(&node_name)
            .config(&ix_config)
            .create::<CerService>()
            .map_err(|e| TransportError::NodeCreation {
                node_name: config.node_name.clone(),
                reason: format!("{e:?}"),
            })?;

        // Mirror `init()` — surface SHM-safety warnings once per detached manager
        // (Linux-only; no-op off Linux).
        shm_guard::check_and_warn_shm_safety();

        let network = config.network.map(|c| Arc::new(NetworkManager::new(c)));

        // NOT stored in `INSTANCE` — the caller owns this handle; the process
        // singleton (the supervisor's planning manager) is untouched.
        Ok(Arc::new_cyclic(|self_weak| Self {
            node,
            clock: config.clock,
            subscriber_buffer_size: config.subscriber_buffer_size,
            network,
            bridge_mgr: Arc::new(TopicBridgeManager::new()),
            degraded_warned: std::sync::Mutex::new(std::collections::HashSet::new()),
            network_watch_started: std::sync::atomic::AtomicBool::new(false),
            dynamic_egress: std::sync::Mutex::new(None),
            dynamic_egress_create: std::sync::Mutex::new(()),
            replay_sequence_seeds: std::sync::Mutex::new(std::collections::BTreeMap::new()),
            mirror_registry: std::sync::Mutex::new(None),
            ingress_build: std::sync::Mutex::new(None),
            self_weak: self_weak.clone(),
        }))
    }

    /// Get the existing transport manager.
    ///
    /// Returns `Err(NotInitialized)` if `init()` has not been called.
    #[must_use = "transport manager result must be checked"]
    pub fn get() -> TransportResult<Arc<Self>> {
        INSTANCE
            .get()
            .cloned()
            .ok_or(TransportError::NotInitialized)
    }

    /// Get existing or initialize with defaults.
    #[must_use = "transport manager result must be checked"]
    pub fn get_or_init() -> TransportResult<Arc<Self>> {
        if let Some(existing) = INSTANCE.get() {
            return Ok(Arc::clone(existing));
        }
        Self::init_default()
    }

    /// Drift-guard (test-only): create a DEFAULT-config
    /// publish-subscribe service for `topic` (no
    /// `subscriber_max_borrowed_samples` override) and read its actual
    /// `subscriber_max_borrowed_samples` from the iceoryx2 static config. Lets
    /// a test pin [`ICEORYX2_DEFAULT_BORROWED_SAMPLES`] against the LIVE
    /// upstream default — an iceoryx2 default change would otherwise silently
    /// break the held(+1)=[`SUBSCRIBER_MAX_BORROWED_HELD`] borrow budget. Pass
    /// a unique topic so re-runs never open a service some other test created
    /// with a non-default override.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn default_subscriber_max_borrowed_samples_for_test(&self, topic: &str) -> usize {
        let name: ServiceName = format!("{topic}/data")
            .as_str()
            .try_into()
            .expect("valid service name");
        let builder = || self.node.service_builder(&name).publish_subscribe::<[u8]>();
        let svc = match builder().open() {
            Ok(svc) => svc,
            Err(_) => builder()
                .create_with_attributes(
                    &wire_header_attribute::data_service_specifier().expect("attribute"),
                )
                .expect("create default service"),
        };
        svc.static_config().subscriber_max_borrowed_samples()
    }

    /// Create a publisher for the given topic with native history support.
    ///
    /// # Arguments
    ///
    /// - `topic` — Topic name (max 249 characters)
    /// - `max_slice_len` — Maximum message size (`MaxSliceLen` newtype
    ///   enforces both `>= WireHeader::SIZE` and `<= u32::MAX` at
    ///   construction — pathological values are unrepresentable).
    /// - `history_size` — Number of most-recent frames iceoryx2 NATIVE
    ///   publisher history retains for late-joiners (0 = disabled).
    ///   For this raw/non-graph entry point the value is threaded
    ///   into the (otherwise default) [`TopicServiceConfig`] so THIS publisher
    ///   — the service CREATOR via `open_or_create` — arms native history.
    ///   (The graph path instead passes a topology-derived config carrying
    ///   the topic's history; see [`Self::create_publisher_with_topic_config`].)
    ///
    /// # Errors
    ///
    /// - `PublisherCreation` if topic name exceeds 249 characters
    /// - `PublisherCreation` if iceoryx2 service or port creation fails
    #[must_use = "publisher creation result must be checked"]
    pub fn create_publisher(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
        history_size: usize,
    ) -> TransportResult<CerulionPublisher> {
        // Arm native history on the service THIS publisher
        // creates by folding the requested history into the default config —
        // a raw/test `create_publisher(topic, msl, N)` is the creator
        // (`open_or_create`), so the service it makes carries the history.
        let mut topic_config = self.default_topic_config();
        topic_config.history_size = history_size;
        self.create_publisher_with_topic_config(topic, max_slice_len, history_size, topic_config)
    }

    /// [`Self::create_publisher`] with an explicit
    /// per-topic service config (see [`TopicServiceConfig`] — the graph
    /// runtime passes the topology-derived value so every opener of the
    /// topic agrees on the service settings).
    #[must_use = "publisher creation result must be checked"]
    pub fn create_publisher_with_topic_config(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
        history_size: usize,
        topic_config: TopicServiceConfig,
    ) -> TransportResult<CerulionPublisher> {
        self.create_publisher_sending(
            topic,
            max_slice_len,
            history_size,
            topic_config,
            FullQueueSend::ConfigDefault,
        )
    }

    /// [`Self::create_publisher_with_topic_config`] with the publisher port's
    /// full-queue send set by `full_queue`.
    fn create_publisher_sending(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
        history_size: usize,
        topic_config: TopicServiceConfig,
        full_queue: FullQueueSend,
    ) -> TransportResult<CerulionPublisher> {
        let topic_owned = topic.to_string();
        let map_err = move |reason: String| TransportError::PublisherCreation {
            topic: topic_owned.clone(),
            reason,
        };
        let repro_reply = std::env::var_os("CERULION_REPRO_TIMING").is_some()
            && topic.starts_with("svc/")
            && topic.contains("/reply/");
        let t_open0 = std::time::Instant::now();
        let (data_service, event_service) =
            self.open_topic_services(topic, &map_err, topic_config)?;
        if repro_reply {
            eprintln!("[REPRO_PUB_OPEN] topic={} open_svc_us={}", topic, t_open0.elapsed().as_micros());
        }
        self.finish_publisher(
            topic,
            &data_service,
            event_service,
            max_slice_len,
            history_size,
            topic_config,
            full_queue,
            &map_err,
        )
    }

    /// The publisher-port tail shared by
    /// [`Self::create_publisher_with_topic_config`] (the CREATOR open via
    /// [`Self::open_topic_services`]) and
    /// [`Self::create_publisher_on_existing_service`] (OPEN-ONLY on an owned
    /// service already made by [`Self::precreate_topic_services`]) — the
    /// single-writer active-publisher pre-check, the publisher port, the
    /// event notifier + listener, and the history-vs-buffer warn. Mirrors
    /// [`Self::finish_subscriber`] on the subscriber side. Publishers
    /// carry NO network state — a graph process is network-free; the separate
    /// [`crate::transport::gateway::GatewayRuntime`] taps produced topics for
    /// egress.
    #[allow(clippy::too_many_arguments)]
    fn finish_publisher(
        &self,
        topic: &str,
        data_service: &iceoryx2::service::port_factory::publish_subscribe::PortFactory<
            CerService,
            [u8],
            (),
        >,
        // Taken BY VALUE — the publisher retains it for the
        // notify-elision gate's live `number_of_listeners()` read. The notifier
        // + listener below are still minted from it (by `&`) before it moves
        // into the config. All three callers pass their owned local factory,
        // for which `finish_publisher` was already the last use.
        event_service: iceoryx2::service::port_factory::event::PortFactory<CerService>,
        max_slice_len: MaxSliceLen,
        history_size: usize,
        topic_config: TopicServiceConfig,
        full_queue: FullQueueSend,
        map_err: &impl Fn(String) -> TransportError,
    ) -> TransportResult<CerulionPublisher> {
        // Cross-graph same-topic guard: iceoryx2's port cap
        // enforces single-writer only when WE created the service — open
        // verification is at-least, so on a PRE-EXISTING service with
        // spare publisher slots (e.g. a default opener created it at the
        // iceoryx2 default of 2; the degraded-provisioning warn in
        // `open_topic_services` flags exactly this) a second graph's
        // publisher would attach SILENTLY. Refuse to take a slot when the
        // live service already has an attached publisher. Best-effort by
        // construction (a concurrent attach can race the check — the port
        // cap remains the hard backstop on services we created), but the
        // realistic collision — two same-prefix graphs starting up with
        // the same derived or overridden topic — is static and caught.
        // Keyed on the declared intent (the enum, not
        // the `Some(1)` magnitude it happens to derive): External topics
        // admit foreign publishers by design, and the multi-publisher
        // opt-in's looser provisioning extends the enum without silently
        // dodging a magic-value comparison.
        if topic_config.publisher_provisioning == PublisherProvisioning::SingleWriter {
            let live_publishers = data_service.dynamic_config().number_of_publishers();
            if live_publishers > 0 {
                return Err(map_err(format!(
                    "the topic already has {live_publishers} attached publisher(s) — \
                     graph topics are single-writer (one in-graph producer). Likely \
                     cause: another graph (or another instance of this one) sharing \
                     the prefix publishes the same topic — the same node-id/output-name \
                     derives the same topic name, and `topic:` overrides collide \
                     verbatim. If multiple publishers are intentional, list the \
                     topic in the graph's `multi_publisher_topics:` (the explicit \
                     multi-publisher opt-in; absolute names only). If you just \
                     restarted a CRASHED graph, this may be its stale publisher \
                     port not yet reclaimed (iceoryx2's on-open auto-cleanup \
                     is disabled, so the port is reclaimed by the runtime's \
                     liveliness sweep or the next host-init dead-node sweep, not \
                     on this open) — retry after a moment; if it persists, \
                     remove the stale iceoryx2 shared-memory artifacts"
                )));
            }
        }

        // The loan-knob guard twins of the
        // `open_topic_services` port-cap guards, at THIS choke point because
        // `max_loaned_samples` is a PORT-level value both publisher entries
        // (creator + open-on-existing) route through here. Zero would make
        // EVERY loan fail at runtime (silent-broken publisher); a garbage
        // value becomes a giant pool reservation failing as a bare create
        // error instead of a clear rejection.
        if topic_config.publisher_max_loaned_samples == Some(0) {
            return Err(map_err(
                "topic_config.publisher_max_loaned_samples must be >= 1 when \
                 set (a zero loan budget would fail every loan)"
                    .to_string(),
            ));
        }
        if topic_config
            .publisher_max_loaned_samples
            .is_some_and(|n| n > MAX_REASONABLE_PORTS)
        {
            return Err(map_err(format!(
                "topic_config.publisher_max_loaned_samples must be <= \
                 {MAX_REASONABLE_PORTS} (each unit adds one slice-ceiling-sized \
                 slot to the publisher's data segment)"
            )));
        }

        // The iceoryx2 `initial_max_slice_len` setter takes `usize`; cast at the
        // boundary. Lossless on all platforms (u32 ⊆ usize ≥ u32).
        // A second publisher on a single-writer graph topic fails
        // HERE (port creation) — name the cause and the contract instead
        // of the bare variant + the generic Display trailer (the same
        // treatment the subscriber-slot twin gets).
        let repro_reply = std::env::var_os("CERULION_REPRO_TIMING").is_some()
            && topic.starts_with("svc/")
            && topic.contains("/reply/");
        let t_pub0 = std::time::Instant::now();
        let mut publisher_builder = data_service
            .publisher_builder()
            .initial_max_slice_len(max_slice_len.get() as usize);
        // A publisher that asks for history of its own states it in its port
        // name, which other processes read from the service's dynamic config
        // (`topic_publisher_retain_marks`). The service history alone cannot
        // say it: it is the most any publisher on the topic may retain.
        if history_size > 0 {
            let name = PortName::new(RETAINING_PUBLISHER_NAME)
                .map_err(|e| map_err(format!("retaining publisher port name: {e:?}")))?;
            publisher_builder = publisher_builder.name(&name);
        }
        // On a service whose history is a create-leg floor (the
        // `cerulion.history_floor` attribute) that history is room for a
        // deeper publisher that may open later, not a request of this one, so
        // the port retains only its own `history_size`.
        let history_is_floor = wire_header_attribute::history_is_floor(data_service.attributes());
        publisher_builder = retain_own_history(publisher_builder, history_is_floor, history_size);
        if let Some(max_loaned) = topic_config.publisher_max_loaned_samples {
            // Raise the simultaneous-loan budget above the iceoryx2
            // default (2) — the rmw borrow window holds ~4 outstanding loans per
            // adoption-enabled publisher. Port-level: no open-time
            // requirement on any other opener; the cost is one APPARENT
            // slice-ceiling slot per unit in this publisher's demand-paged
            // pool (see the field doc).
            publisher_builder = publisher_builder.max_loaned_samples(max_loaned);
        }
        match full_queue {
            FullQueueSend::ConfigDefault => {}
            // No backpressure handler is set, so iceoryx2 delivers through
            // `try_send`, which returns at a full queue.
            FullQueueSend::Discard => {
                publisher_builder =
                    publisher_builder.backpressure_strategy(BackpressureStrategy::DiscardData);
            }
        }
        let publisher = publisher_builder.create().map_err(|e| {
            use iceoryx2::port::publisher::PublisherCreateError;
            let hint = if matches!(e, PublisherCreateError::ExceedsMaxSupportedPublishers) {
                // Branch on the live provisioned
                // count — the single-writer claim is only true for
                // single-writer services, and "a publisher already
                // holds" deliberately avoids asserting WHO holds the
                // slot (a rogue process may have grabbed it before the
                // graph's own producer — naming the graph's producer
                // would point diagnosis away from the rogue).
                let slots = data_service.static_config().max_publishers();
                let base = if slots == 1 {
                    " — a publisher already holds the topic's only slot \
                         (graph topics are provisioned single-writer: one \
                         in-graph producer; multi-publisher topics need the \
                         explicit `multi_publisher_topics:` opt-in)"
                        .to_string()
                } else {
                    format!(" — all {slots} of the topic's publisher slots are attached")
                };
                base + &below_create_floor_hint(
                    "publisher",
                    slots,
                    topic_config.create_publisher_floor,
                )
            } else {
                String::new()
            };
            map_err(format!("{e}{hint}"))
        })?;

        let notifier = event_service.notifier_builder().create().map_err(|e| {
            use iceoryx2::port::notifier::NotifierCreateError;
            let hint = if matches!(e, NotifierCreateError::ExceedsMaxSupportedNotifiers) {
                event_port_exhaustion_hint(
                    "notifier",
                    event_service.static_config().max_notifiers(),
                )
            } else {
                String::new()
            };
            map_err(format!("{e}{hint}"))
        })?;

        // Publisher also listens for subscriber events (SubscriberConnected, etc.)
        let listener = event_service.listener_builder().create().map_err(|e| {
            use iceoryx2::port::listener::ListenerCreateError;
            let hint = if matches!(e, ListenerCreateError::ExceedsMaxSupportedListeners) {
                event_port_exhaustion_hint(
                    "listener",
                    event_service.static_config().max_listeners(),
                )
            } else {
                String::new()
            };
            map_err(format!("{e}{hint}"))
        })?;

        if history_size > 0 && history_size > topic_config.subscriber_max_buffer_size * 3 / 4 {
            tracing::warn!(
                topic = %topic,
                history_size,
                subscriber_max_buffer_size = topic_config.subscriber_max_buffer_size,
                "history_size exceeds 75% of the topic's subscriber buffer ceiling — \
                 late-joiners may miss entries"
            );
        }

        tracing::debug!(
            topic = %topic,
            max_slice_len = max_slice_len.get(),
            history_size,
            "publisher created"
        );

        // The pool SHM is now created & mapped,
        // so its VMAs are visible in /proc/self/maps. Advise MADV_NOHUGEPAGE on
        // our iceoryx2 pool mappings to stop a small write from faulting in a
        // whole 2MiB huge page (up to ~512x resident inflation on oversized
        // pools). Best-effort, surgical (our pools only), active on Linux and Android.
        // Publisher site: the pool was JUST mapped, so a zero-VMA scan here is a
        // genuine anomaly (broken scan) and DOES warn-once. The scan matches on
        // the ACTIVE config's segment prefix (custom multi-process
        // prefixes would lose the mitigation under a hardcoded default).
        let pub_create_us = t_pub0.elapsed().as_micros();
        let t_adv0 = std::time::Instant::now();
        shm_guard::advise_shm_pools_no_hugepage(
            shm_guard::PoolAdviseSite::Publisher,
            &self.shm_segment_prefix(),
        );
        if repro_reply {
            eprintln!(
                "[REPRO_PUB_FIN] topic={} pub_create_us={} madvise_call_us={}",
                topic,
                pub_create_us,
                t_adv0.elapsed().as_micros()
            );
        }

        let provisioned_history_size = retained_history(&publisher, data_service);
        // A floored service where the port still retains more than it asked
        // for: this build's iceoryx2 has no per-publisher history size (see
        // `retain_own_history`), so every send keeps that many frames' slots.
        if history_is_floor
            && provisioned_history_size > history_size
            && self.mark_degraded_once(topic, "history_floor_retention")
        {
            tracing::warn!(
                topic = %topic,
                history_size,
                retained = provisioned_history_size,
                "this publisher retains the topic's whole history floor, more than it \
                 asked for, because the iceoryx2 it was built against has no \
                 per-publisher history size; each send then keeps that many slots \
                 out of its pool. Build against the iceoryx2 revision the workspace \
                 pins to retain only the requested history"
            );
        }
        Ok(CerulionPublisher::new(CerulionPublisherConfig {
            // Topic as `Arc<str>`. Single alloc per
            // publisher; every `loan_proxy` does just an atomic refcount
            // bump instead of the raw-pointer reborrow `unsafe` block.
            topic: Arc::from(topic),
            publisher,
            notifier,
            listener,
            clock: Arc::clone(&self.clock),
            max_slice_len,
            history_size,
            // The history the port really retains, read back rather than
            // assumed equal to the request (see `retained_history`).
            provisioned_history_size,
            // Hand the topic's event-service factory to the
            // publisher (last use of the owned local) so the notify-elision gate
            // can read its live `number_of_listeners()`.
            event_service,
            // 0 on every live path; a RESTORED replay seeds
            // the recorded stream's next sequence so its first frame continues
            // the numbering the bag carries instead of restarting at 0 (which
            // the byte diff would report as a mismatch on every frame).
            initial_sequence: self.replay_sequence_seed(
                topic,
                topic_config.publisher_provisioning,
                &map_err,
            )?,
        }))
    }

    /// Declare the wire sequences restored publishers start at.
    ///
    /// The map is topic -> the sequence that topic's FIRST replayed frame must
    /// carry, derived by
    /// [`cerulion_core::state_restore::seed_publisher_sequence`](crate::state_restore::seed_publisher_sequence).
    /// Set on the manager the replay mints, BEFORE the graph build that creates
    /// the publishers; a topic with no entry starts at 0 exactly as it always
    /// has, so a from-start replay and every live run are byte-unchanged.
    ///
    /// Set-once-before-build by contract. It is a manager-level table rather
    /// than a build argument because the publisher is created deep inside the
    /// build and then MOVED into the node's `NodeContext` — after which a
    /// cdylib node owns it and the host can never reach it again (the cdylib
    /// wall). Threading it through the transport is what makes the seed reach
    /// every entry kind without an FFI export.
    ///
    /// The table is keyed by TOPIC while the counter it seeds is PER PUBLISHER,
    /// so an entry for a `multi_publisher_topics:`-listed topic is refused —
    /// loudly, at publisher creation — rather than applied to every writer (the
    /// private `replay_sequence_seed` reader carries the rule and its
    /// reasoning).
    pub fn set_replay_sequence_seeds(&self, seeds: std::collections::BTreeMap<String, u32>) {
        match self.replay_sequence_seeds.lock() {
            Ok(mut guard) => *guard = seeds,
            Err(poisoned) => *poisoned.into_inner() = seeds,
        }
    }

    /// The seed declared for `topic`, or 0 (the live default).
    ///
    /// # A MULTI-publisher topic refuses its seed here, loudly
    ///
    /// The table is keyed by TOPIC while the wire `sequence` is a PER-PUBLISHER
    /// commit counter, so on a `multi_publisher_topics:`-listed topic (the
    /// [`PublisherProvisioning::Multi`] arm — that opt-in is exactly what
    /// selects it) one seed would be handed to every publisher and be wrong for
    /// at least one of them. The pure layer already refuses to DERIVE such a
    /// seed ([`crate::state_restore::seed_publisher_sequence`]); this is the
    /// structural backstop at the one place a seed can actually reach a
    /// counter, so a future adapter that forgets the rule fails at build rather
    /// than shipping a replay whose every frame on that topic is a byte
    /// mismatch.
    ///
    /// Unreachable on every live path — the table is EMPTY unless a replay
    /// called [`Self::set_replay_sequence_seeds`], so this cannot refuse a run
    /// that never asked for a seed. `External` (the raw/CLI/`default_topic_config`
    /// arm) and `SingleWriter` are both seedable: a replay only ever seeds the
    /// topics it RE-EXECUTES, which are the graph's own produced topics, and an
    /// External topic has no in-graph producer at all — its frames are injected
    /// verbatim from the bag, carrying their own sequences.
    fn replay_sequence_seed(
        &self,
        topic: &str,
        publisher_provisioning: PublisherProvisioning,
        map_err: &impl Fn(String) -> TransportError,
    ) -> TransportResult<u32> {
        let declared = match self.replay_sequence_seeds.lock() {
            Ok(guard) => guard.get(topic).copied(),
            Err(poisoned) => poisoned.into_inner().get(topic).copied(),
        };
        let Some(seed) = declared else {
            return Ok(0);
        };
        if publisher_provisioning == PublisherProvisioning::Multi {
            return Err(map_err(format!(
                "a replay declared the restored wire sequence {seed} for this topic, but the \
                 topic is provisioned MULTI-PUBLISHER (the graph's `multi_publisher_topics:` \
                 opt-in). The wire `sequence` is a PER-PUBLISHER commit counter, so one \
                 topic-level seed would be applied to every publisher and be wrong for at least \
                 one of them — every frame it emitted would read as a byte mismatch that looks \
                 like a node change. Fix: narrow the replay so this \
                 topic is injected rather than re-executed, or replay from step 0, where every \
                 publisher starts at 0 and no seed is needed"
            )));
        }
        Ok(seed)
    }

    /// Attach a publisher to an OWNED topic whose service
    /// was already created by [`Self::precreate_topic_services`] (the graph
    /// node loop's publisher path — every produced topic is graph-owned, so
    /// pre-create always covers it). Opens the existing service (`.open()`,
    /// never creates), so a missing pre-create surfaces LOUDLY instead of
    /// being masked by a lazy `open_or_create`, then attaches the
    /// single-writer publisher port via [`Self::finish_publisher`].
    pub(crate) fn create_publisher_on_existing_service(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
        history_size: usize,
        topic_config: TopicServiceConfig,
    ) -> TransportResult<CerulionPublisher> {
        let topic_owned = topic.to_string();
        let map_err = move |reason: String| TransportError::PublisherCreation {
            topic: topic_owned.clone(),
            reason,
        };
        let (data_service, event_service) =
            self.open_existing_topic_services(topic, OWNED_TOPIC_NOT_PRECREATED_HINT, &map_err)?;
        self.finish_publisher(
            topic,
            &data_service,
            event_service,
            max_slice_len,
            history_size,
            topic_config,
            FullQueueSend::ConfigDefault,
            &map_err,
        )
    }

    /// Create a publisher without history (backward-compatible convenience method).
    #[must_use = "publisher creation result must be checked"]
    pub fn create_publisher_simple(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
    ) -> TransportResult<CerulionPublisher> {
        self.create_publisher(topic, max_slice_len, 0)
    }

    /// Create the LOCAL iceoryx2 publisher a network→local INGRESS
    /// bridge re-injects received wire frames into (hand it to
    /// [`crate::transport::network::NetworkManager::register_ingress`]).
    ///
    /// UNLIKE every other publisher this one:
    ///
    /// - Re-injects REMOTE data into LOCAL SHM. Publishers carry no
    ///   network state at all (a graph process is network-free — the separate
    ///   [`crate::transport::gateway::GatewayRuntime`] taps produced topics for
    ///   egress), so an ingress publisher can only loop if THIS gateway also
    ///   ANNOUNCED the same topic (registered a bridge flag for it) — the
    ///   [`TopicBridgeManager::is_registered`] check below refuses exactly that.
    /// - Provisions the topic like a foreign External writer
    ///   ([`Self::default_topic_config`], `open_or_create`) with no native
    ///   history — the ingress publisher takes 1 of the 2 iceoryx2
    ///   create-default publisher slots. A topic ALREADY owned by an in-graph
    ///   `SingleWriter` producer (service created with `max_publishers = 1`, its
    ///   one slot taken) rejects the ingress publisher at iceoryx2 port
    ///   creation — you cannot inject remote data into a topic this graph
    ///   already produces locally.
    ///
    /// Refuses up front (loudly, naming the topic) if this gateway already
    /// ANNOUNCED the topic for egress
    /// ([`TopicBridgeManager::is_registered`]) — ingress + egress on the same
    /// topic is the same infinite loop (also refused earlier by
    /// [`crate::transport::gateway::GatewayPlan::validate`]).
    ///
    /// # Errors
    ///
    /// - [`TransportError::PublisherCreation`] if the topic is already announced
    ///   for egress (loop refusal), or if iceoryx2 service / port creation fails
    ///   (including the single-writer slot already taken by a live in-graph
    ///   producer).
    #[must_use = "publisher creation result must be checked"]
    pub fn create_ingress_publisher(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
    ) -> TransportResult<CerulionPublisher> {
        self.ingress_publisher_and_service(topic, max_slice_len, FullQueueSend::ConfigDefault)
            .map(|(publisher, _data_service)| publisher)
    }

    /// [`Self::create_ingress_publisher`] with the publisher port's
    /// full-queue send set by `full_queue`. With [`FullQueueSend::Discard`]
    /// its `publish_raw` returns without waiting on a subscriber whose queue
    /// is full, and the count it returns leaves that subscriber out.
    ///
    /// # Errors
    ///
    /// As [`Self::create_ingress_publisher`].
    #[must_use = "publisher creation result must be checked"]
    pub fn create_ingress_publisher_with(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
        full_queue: FullQueueSend,
    ) -> TransportResult<CerulionPublisher> {
        self.ingress_publisher_and_service(topic, max_slice_len, full_queue)
            .map(|(publisher, _data_service)| publisher)
    }

    /// The ingress publisher of [`Self::create_ingress_publisher`] and the
    /// data service it was attached to.
    fn ingress_publisher_and_service(
        &self,
        topic: &str,
        max_slice_len: MaxSliceLen,
        full_queue: FullQueueSend,
    ) -> TransportResult<(CerulionPublisher, DataServiceFactory)> {
        // Loop refusal: this gateway must not both ANNOUNCE (egress-tap) and
        // INGRESS the same topic (re-inject → tap → egress → a remote
        // re-injects → …).
        if self.bridge_mgr.is_registered(topic)? {
            return Err(TransportError::PublisherCreation {
                topic: topic.to_string(),
                reason: "this gateway already announced the topic for egress (registered a \
                         bridge flag), so a network→local ingress injector would loop \
                         (re-inject → egress-tap → re-inject). Use distinct topics for egress \
                         and network ingress."
                    .to_string(),
            });
        }

        let topic_owned = topic.to_string();
        let map_err = move |reason: String| TransportError::PublisherCreation {
            topic: topic_owned.clone(),
            reason,
        };
        // Ingress provisions like a foreign External writer (2 create-default
        // publisher slots) and requests NO native history.
        let stock_config = self.default_topic_config();
        // PREFER a raised, slice-aware receive-queue ceiling. A bridge
        // route carries a foreign stream at a rate nobody declared, and the
        // stock 16-frame default absorbs only 9.6 ms at 1.66 kHz — which on the
        // Go2 cost two Point-LIO outputs 71 % of their frames. `.max()`, so a
        // caller (or a `TransportConfig`) that already asked for more keeps it.
        // See `ingress_route_buffer_depth` for the budget arithmetic and for why
        // this cannot be rate-aware.
        let mut raised_config = stock_config;
        raised_config.subscriber_max_buffer_size = stock_config
            .subscriber_max_buffer_size
            .max(ingress_route_buffer_depth(max_slice_len.get() as usize));

        // TWO-PHASE, and the second phase is load-bearing.
        //
        // Setting a buffer ceiling ALSO arms iceoryx2's open-time at-least
        // verification, so asking for a deeper one turns a service that already
        // exists at the stock ceiling — a `cerulion topic echo` left running, a
        // consumer that opened first, a leftover from a previous run — from a
        // working degraded attach into a HARD REFUSAL
        // (`DoesNotSupportRequestedMinBufferSize`). A route that will not START
        // is strictly worse than one that loses frames, and it breaks this
        // repo's degraded-attach contract, stated on `for_topology`'s borrow
        // field: owners TOLERATE + WARN, they do not refuse. So the raise is
        // create-side generosity only: exactly the borrow-axis two-phase shape
        // (`create_borrowed_samples`), applied here on the buffer axis.
        //
        // The fallback FIRES on any error rather than sniffing the reason text:
        // if the stock attempt also fails, its error is returned and the
        // behaviour is byte-for-byte what a caller saw before the raise existed,
        // so no failure class is swallowed or reworded.
        //
        // What the fallback REPORTS is split, though, because the arm catches
        // every error class and only ONE of them licenses naming a culprit. Only
        // `DoesNotSupportRequestedMinBufferSize` proves a shallower service
        // already exists; on a transient failure (`SystemInFlux`, an environment
        // error) followed by a successful stock retry there may be no earlier
        // opener at all, and "stop the earlier opener" would send an operator
        // hunting one that does not exist. The classification is STRUCTURAL —
        // the iceoryx2 variant, carried out through `OpenServicesFailure` — not
        // a match on the reason text, which `map_err` composes.
        let raise_applied =
            raised_config.subscriber_max_buffer_size > stock_config.subscriber_max_buffer_size;
        let (topic_config, data_service, event_service) =
            match self.open_topic_services_classified(topic, &map_err, raised_config) {
                Ok((data, event)) => (raised_config, data, event),
                Err(raised) if raise_applied => {
                    let (data, event) = self.open_topic_services(topic, &map_err, stock_config)?;
                    tracing::warn!(
                        topic = %topic,
                        preferred_buffer = raised_config.subscriber_max_buffer_size,
                        attached_buffer = stock_config.subscriber_max_buffer_size,
                        reason = %raised.error,
                        "{}",
                        raised.ingress_fallback_degrade_message()
                    );
                    (stock_config, data, event)
                }
                Err(e) => return Err(e.into()),
            };
        let mut publisher = self.finish_publisher(
            topic,
            &data_service,
            event_service,
            max_slice_len,
            0, // history_size — ingress retains no late-joiner history
            topic_config,
            full_queue,
            &map_err,
        )?;
        // A raw-INGRESS publisher wakes its FOREIGN consumers from
        // `publish_raw` itself — the DDS-bridge `RawIngressRoute` and the network
        // re-inject `IngressInjector` publish raw wire frames whose consumers are
        // cross-process (`topic hz`/echo, the gateway, netd mirrors). Arming the
        // wake HERE makes it structural for every ingress caller: a
        // `RawIngressRoute` that published with no wake would leave an
        // event-driven `topic hz` on a raw-routed topic (e.g. `/lowstate`)
        // blocked forever.
        publisher.arm_publish_raw_notify();
        // The route now EXISTS, so tell anyone watching that this
        // process's ingress plane grew. Reported AFTER success — a refused
        // route is not progress — and best-effort: a recording aid must never
        // be able to fail an ingress route (see `note_ingress_route_created`).
        self.note_ingress_route_created();
        Ok((publisher, data_service))
    }

    /// Report that ONE more runtime ingress route was created by this
    /// process, on the `/__cerulion/ingress_build` progress channel (see
    /// [`ingress_build`]).
    ///
    /// This is the PRODUCING half of the first-contact recording defect: a
    /// `ros2 attach` bridge opens its raw routes sequentially, and on a COLD DDS
    /// bus each open waits on SPDP/SEDP matching plus schema resolution — ~55-60 s
    /// on the measured Go2, in bursts separated by multi-second gaps. A recorder
    /// armed at the same instant releases its channel set after two quiet 250 ms
    /// rescans, so it would freeze a 4-topic bag while 98 routes are still on their way.
    /// Broadcasting the running count lets `cerulion_bagd` hold that set open
    /// while the plane is demonstrably still growing.
    ///
    /// It lives HERE, at the one seam that mints a runtime ingress route, rather
    /// than in the bridge: `cerulion ros2 attach` does not generate or copy
    /// `nodes/dds_bridge/` (it only probes that the directory exists), so a
    /// bridge-side signal would leave every already-vendored workspace broken,
    /// while a `cerulion_core` signal reaches every bridge — and every other
    /// progressively-built ingress plane, such as a `cerulion-netd` mirror
    /// plane — the moment it is rebuilt.
    ///
    /// **Best-effort by contract.** A poisoned lazy-init mutex or a channel that
    /// will not open is logged once and swallowed: the worst case is that a
    /// recorder falls back to exactly its pre-channel timing, which is strictly
    /// better than refusing to bridge a topic because a recording aid failed.
    fn note_ingress_route_created(&self) {
        let mut guard = match self.ingress_build.lock() {
            Ok(g) => g,
            Err(_) => {
                tracing::debug!(
                    "ingress-build channel: lazy-init mutex poisoned — this route's \
                     progress is not reported (a recorder falls back to its pre-channel timing)"
                );
                return;
            }
        };
        if guard.is_none() {
            match ingress_build::IngressBuildChannel::open(&self.node) {
                Ok(channel) => *guard = Some(channel),
                Err(e) => {
                    tracing::warn!(
                        error = %e,
                        "ingress-build channel: could not open the progress channel — a \
                         recorder started against this process cannot tell that its ingress plane \
                         is still being built, so routes opened after the recorder's settle window \
                         will be REPORTED rather than recorded"
                    );
                    return;
                }
            }
        }
        let total = guard
            .as_ref()
            .expect("ingress-build channel just ensured")
            .note_route_created();
        tracing::debug!(
            routes_created = total,
            "ingress-build channel: runtime ingress route created"
        );
    }

    /// Observable state (Principle #3): how many runtime ingress routes THIS process has
    /// created and broadcast on the progress channel. `0` before the first one
    /// (the channel is lazily opened) and `0` if the channel could not be opened
    /// — the degraded state the channel-open failure warns about.
    #[must_use]
    pub fn ingress_routes_created(&self) -> u64 {
        self.ingress_build
            .lock()
            .ok()
            .and_then(|g| g.as_ref().map(|c| c.routes_created()))
            .unwrap_or(0)
    }

    /// Observable state (Principle #3): this process's ingress-build `writer_id` (the
    /// key a reader folds progress records by), or `None` before the channel is
    /// opened. Lets a test tie an observed record to the process that wrote it.
    #[must_use]
    pub fn ingress_build_writer_id(&self) -> Option<u64> {
        self.ingress_build
            .lock()
            .ok()
            .and_then(|g| g.as_ref().map(|c| c.writer_id()))
    }

    /// Observable state (Principle #3): whether this process's ingress-build republish
    /// pump is LIVE. `false` before the first route (lazily started) and `false`
    /// if the spawn FAILED — the degraded state where a recorder that starts
    /// LATE cannot learn this process's progress until the next route.
    #[must_use]
    pub fn ingress_build_pump_active(&self) -> bool {
        self.ingress_build
            .lock()
            .ok()
            .and_then(|g| g.as_ref().map(|c| c.pump_active()))
            .unwrap_or(false)
    }

    /// Open a READER on the ingress-build progress channel (see
    /// [`ingress_build`]) — the RECORDER calls this, once, and drains it each
    /// drive pass.
    ///
    /// # Errors
    ///
    /// Returns [`TransportError::Internal`] if the service or the subscriber
    /// cannot be opened (the recorder degrades LOUDLY rather than failing).
    pub fn create_ingress_build_reader(
        &self,
    ) -> TransportResult<ingress_build::IngressBuildReader> {
        ingress_build::IngressBuildReader::open(&self.node)
    }

    /// Send arbitrary bytes on the progress channel WITHOUT recording
    /// them — the seam tests use to craft malformed frames. Opens the channel if
    /// it is not open yet, so a test need not create a route first.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn send_raw_ingress_build_for_test(&self, bytes: &[u8]) -> TransportResult<bool> {
        let mut guard = self
            .ingress_build
            .lock()
            .map_err(|_| TransportError::Internal {
                reason: "ingress-build channel lazy-init mutex poisoned".to_string(),
            })?;
        if guard.is_none() {
            *guard = Some(ingress_build::IngressBuildChannel::open(&self.node)?);
        }
        Ok(guard
            .as_ref()
            .expect("ingress-build channel just ensured")
            .send_raw_for_test(bytes))
    }

    /// The **zenoh-free** local-SHM ingress
    /// INJECTION seam — [`register_ingress_topic`](Self::register_ingress_topic)'s
    /// Step 2 (the injection publisher) + the validate/count logic,
    /// bundled into a reusable [`IngressInjector`] handle, WITHOUT Steps 1/3 (no
    /// zenoh watch, no zenoh subscriber, no session). Works on a `network: None`
    /// [`TransportManager`] — it opens NO zenoh session.
    ///
    /// This unmarked primitive is for local DDS and bag replay. Network-sourced
    /// re-injectors use [`Self::create_remote_ingress_injector`] to establish a
    /// required mirror identity before exposing their publisher. Call
    /// [`IngressInjector::reinject_raw`] per frame to validate `total_size` +
    /// `schema_hash` and publish into local SHM — after which the
    /// topic is a local SHM topic, consumed through the same queue receive path.
    ///
    /// # Safety checks kept at this seam (vs the zenoh-only ones)
    ///
    /// It delegates publisher construction to
    /// [`create_ingress_publisher`](Self::create_ingress_publisher), so its two
    /// LOCAL invariants apply here (they are zenoh-independent):
    ///
    /// - **single-writer conflict** — a topic already owned by a live in-graph
    ///   `SingleWriter` producer rejects the injection publisher at iceoryx2
    ///   port creation (the one publisher slot is taken). ALWAYS meaningful.
    /// - **bridge-map loop exclusion** — refused if THIS manager has already
    ///   ANNOUNCED the topic for egress (registered a bridge flag). On a
    ///   `network: None` manager NOTHING registers an egress flag (only a
    ///   gateway does), so the check runs but is inert — the ingress+egress
    ///   loop it guards needs a gateway in the SAME process, which the desk /
    ///   an ingress-only `remoted` does not have.
    ///
    /// The zenoh-specific structural loop exclusion (the liveliness-token /
    /// re-inject → egress-tap → re-inject cycle) is Steps 1/3 territory and does
    /// NOT apply here — there is no zenoh subscriber or demand token to create.
    ///
    /// # Errors
    ///
    /// - [`TransportError::PublisherCreation`] from
    ///   [`create_ingress_publisher`](Self::create_ingress_publisher) (topic
    ///   already announced for egress, or iceoryx2 service / single-writer-slot
    ///   creation failure).
    #[must_use = "ingress injector creation result must be checked"]
    pub fn create_ingress_injector(
        &self,
        topic: &str,
        expected_schema_hash: u64,
        max_slice_len: MaxSliceLen,
    ) -> TransportResult<IngressInjector> {
        let publisher = self.create_ingress_publisher(topic, max_slice_len)?;
        Ok(IngressInjector::new(
            topic.to_string(),
            expected_schema_hash,
            publisher,
        ))
    }

    /// [`Self::create_ingress_injector`] with the injection publisher built
    /// by [`Self::create_ingress_publisher_with`] for `full_queue`. The
    /// injector also holds the topic's data service, so
    /// [`IngressInjector::subscriber_count`] answers: it reads how many
    /// subscribers the injection publisher is connected to.
    ///
    /// # Errors
    ///
    /// As [`Self::create_ingress_injector`].
    #[must_use = "ingress injector creation result must be checked"]
    pub fn create_ingress_injector_with(
        &self,
        topic: &str,
        expected_schema_hash: u64,
        max_slice_len: MaxSliceLen,
        full_queue: FullQueueSend,
    ) -> TransportResult<IngressInjector> {
        let (publisher, data_service) =
            self.ingress_publisher_and_service(topic, max_slice_len, full_queue)?;
        Ok(
            IngressInjector::new(topic.to_string(), expected_schema_hash, publisher)
                .with_data_service(data_service),
        )
    }

    /// Create a network-sourced injector with required SHM mirror identity.
    /// The marker precedes the data publisher and survives until after its drop.
    /// Raw local DDS and bag replay use [`Self::create_ingress_injector`] instead.
    #[must_use = "remote ingress injector creation result must be checked"]
    pub fn create_remote_ingress_injector(
        &self,
        topic: &str,
        expected_schema_hash: u64,
        max_slice_len: MaxSliceLen,
    ) -> TransportResult<IngressInjector> {
        let remote_lease = self.acquire_remote_topic_lease(topic)?;
        let marker = mirror_origin::MirrorOrigin::open(&self.node, topic)?;
        let publisher = self.create_ingress_publisher(topic, max_slice_len)?;
        Ok(IngressInjector::new_with_origin(
            topic.to_string(),
            expected_schema_hash,
            publisher,
            Some(marker),
        )
        .with_remote_lease(remote_lease))
    }

    /// Exclude a topic from every remote reader and writer before creating data ports.
    /// Hold the guard until after the run's publishers and subscribers drop.
    pub fn exclude_remote_topic(
        &self,
        topic: &str,
    ) -> TransportResult<egress_scope::LocalOnlyTopic> {
        egress_scope::LocalOnlyTopic::acquire(&self.node, topic)
    }

    /// Retain an existing producer exclusion for a dynamically created local port.
    /// Hold it after that port drops, including a detached producer's lifetime.
    /// `wait` says whether a policy marker being torn down is waited out.
    pub fn retain_local_topic_scope(
        &self,
        topic: &str,
        wait: TeardownWait,
    ) -> TransportResult<Option<egress_scope::LocalOnlyTopic>> {
        if egress_scope::allowed(&self.node, topic, wait)? {
            Ok(None)
        } else {
            self.exclude_remote_topic(topic).map(Some)
        }
    }

    /// Hold remote admission for an operation until after its data ports drop.
    pub fn acquire_remote_topic_lease(
        &self,
        topic: &str,
    ) -> TransportResult<egress_scope::RemoteTopicLease> {
        let result = egress_scope::RemoteTopicLease::acquire(&self.node, topic);
        if result.is_err() {
            egress_scope::REMOTE_ACCESS_REFUSALS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        result
    }

    /// Read producer policy without creating a data service or subscriber.
    /// `wait` says whether a policy marker being torn down is waited out.
    pub fn remote_topic_allowed(&self, topic: &str, wait: TeardownWait) -> TransportResult<bool> {
        let result = egress_scope::allowed(&self.node, topic, wait);
        if !matches!(result, Ok(true)) {
            egress_scope::REMOTE_ACCESS_REFUSALS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        }
        result
    }

    /// Process-wide refused remote admissions and producer-policy checks (Principle #3).
    pub fn remote_access_refusals(&self) -> u64 {
        egress_scope::REMOTE_ACCESS_REFUSALS.load(std::sync::atomic::Ordering::Relaxed)
    }

    /// Count an application cache refusal whose producer admission has already expired.
    pub fn record_remote_access_refusal(&self) {
        egress_scope::REMOTE_ACCESS_REFUSALS.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    }

    /// An export tap that holds producer policy and local source identity through teardown.
    pub fn create_remote_data_only_subscriber(
        &self,
        topic: &str,
    ) -> TransportResult<DataOnlySubscriber> {
        let local = self.acquire_local_topic_lease(topic)?;
        let lease = self.acquire_remote_topic_lease(topic)?;
        let mut tap = self.create_data_only_subscriber(topic)?;
        tap.hold_remote_lease(lease);
        tap.hold_local_lease(local);
        Ok(tap)
    }

    /// Whether this topic has an active, authoritative network mirror marker.
    /// This open-only check never starts a network session or creates a service.
    /// `wait` says whether a mirror marker being torn down is waited out.
    pub fn is_network_mirror(&self, topic: &str, wait: TeardownWait) -> TransportResult<bool> {
        mirror_origin::is_network_mirror(&self.node, topic, wait)
    }

    /// Hold an explicitly local observer's source local until its subscriber drops.
    /// Refuses a live network mirror; never starts a session or changes frame delivery.
    /// Marker listener quotas come from the native event configuration (default 16);
    /// exhaustion fails closed. Drop the observing subscriber before this lease.
    #[must_use = "keep the source lease until after the observing subscriber drops"]
    pub fn acquire_local_topic_lease(
        &self,
        topic: &str,
    ) -> TransportResult<mirror_origin::LocalObservationLease> {
        mirror_origin::LocalObservationLease::open(&self.node, topic)
    }

    /// Network mirror topics on this manager's namespace, independent of attribution.
    /// `wait` says whether each candidate marker being torn down is waited out.
    pub fn network_mirror_topics(&self, wait: TeardownWait) -> TransportResult<Vec<String>> {
        mirror_origin::topics(&self.node, wait)
    }

    /// Register a complete network→local INGRESS bridge for `topic`
    /// — the one-call production wiring (the graph build's `network:`
    /// block calls this once per ingress topic).
    ///
    /// Composes the three ingress pieces in failure-atomic order:
    ///
    /// 1. **Ensures the liveliness watch task is running** (latched — see
    ///    [`Self::start_network_bridge_watch`]). Ordered FIRST because the
    ///    watch start is side-effect-benign (pure-egress machines run it with
    ///    zero ingress) while a watch failure after a successful registration
    ///    would leave a half-wired bridge behind an `Err`.
    /// 2. **Establishes required mirror identity, then creates the ingress publisher**
    ///    ([`Self::create_ingress_publisher`]
    ///    — egress-suppressed, External-provisioned; refuses a topic this
    ///    process already bridges OUT and a topic owned by a live in-graph
    ///    single-writer producer).
    /// 3. **Registers the zenoh subscriber + liveliness token**
    ///    ([`crate::transport::network::NetworkManager::register_ingress`] —
    ///    validates every received raw wire frame against
    ///    `expected_schema_hash` and re-injects verbatim; the token flips the
    ///    REMOTE machine's egress bridge flag on).
    ///
    /// The zenoh session opens lazily at step 1's first call (Principle #8:
    /// one session per process — the manager's single `NetworkManager` owns
    /// it). Observability: [`crate::transport::network::NetworkManager::ingress_stats`]
    /// via [`Self::network`].
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] when the manager has NO
    ///   network transport configured — network ingress needs one. Fix: add
    ///   the graph's `network:` block or set
    ///   `TransportConfig.network = Some(NetworkConfig { .. })` before init.
    /// - [`TransportError::SessionCreation`] if the zenoh session cannot open.
    /// - [`TransportError::PublisherCreation`] from step 2's refusals.
    /// - [`TransportError::Internal`] / [`TransportError::Receive`] from step
    ///   3 (double-registration; zenoh subscriber declaration failure).
    #[must_use = "ingress registration result must be checked"]
    pub fn register_ingress_topic(
        &self,
        topic: &str,
        expected_schema_hash: u64,
        max_slice_len: MaxSliceLen,
    ) -> TransportResult<()> {
        self.register_ingress_bridge(
            topic,
            expected_schema_hash,
            max_slice_len,
            IngressIdentity::NetworkMirror,
        )
    }

    /// Register a network→local INGRESS bridge for a topic a graph's OWN
    /// gateway declares under `ingress:`, WITHOUT the network mirror identity
    /// marker [`Self::register_ingress_topic`] establishes.
    ///
    /// The per-run strict gateway re-injects its declared ingress topics as part
    /// of that run's topic set: `cerulion topic echo`/`hz`/`info` read them from
    /// shared memory directly, in automatic and local scope alike, exactly like
    /// a topic the run's nodes produce, and `topic list` shows them under LOCAL.
    /// Only a shared desk mirror (the `cerulion-netd` demand plane, the remote
    /// plane) carries the marker that routes automatic observers through netd
    /// and makes local-scope observers refuse the topic. Same steps and errors
    /// as [`Self::register_ingress_topic`]; the teardown is
    /// [`Self::unregister_ingress_topic`] for both.
    #[must_use = "ingress registration result must be checked"]
    pub fn register_run_ingress_topic(
        &self,
        topic: &str,
        expected_schema_hash: u64,
        max_slice_len: MaxSliceLen,
    ) -> TransportResult<()> {
        self.register_ingress_bridge(
            topic,
            expected_schema_hash,
            max_slice_len,
            IngressIdentity::RunGateway,
        )
    }

    fn register_ingress_bridge(
        &self,
        topic: &str,
        expected_schema_hash: u64,
        max_slice_len: MaxSliceLen,
        identity: IngressIdentity,
    ) -> TransportResult<()> {
        let Some(network) = self.network.as_ref() else {
            return Err(TransportError::InvalidTransportConfig {
                reason: format!(
                    "network ingress for topic '{topic}' requires a configured network \
                     transport, but this TransportManager has none — add the graph's \
                     `network:` block or set `TransportConfig.network = \
                     Some(NetworkConfig {{ .. }})` before initializing the transport"
                ),
            });
        };
        // Every remote input, including a declared run gateway, admits producer
        // scope before the watch or SHM publisher can reach another local run.
        let remote_lease = Some(self.acquire_remote_topic_lease(topic)?);
        // Step 1: latched watch start (see ordering rationale in the doc).
        self.start_network_bridge_watch()?;
        // Step 2: the identity marker (shared mirrors only), then the
        // egress-suppressed local injection publisher.
        let marker = match identity {
            IngressIdentity::NetworkMirror => {
                Some(mirror_origin::MirrorOrigin::open(&self.node, topic)?)
            }
            IngressIdentity::RunGateway => None,
        };
        let publisher = self.create_ingress_publisher(topic, max_slice_len)?;
        // Step 3: zenoh subscriber + liveliness token + validate/re-inject.
        network.register_ingress_with_scope(
            topic,
            expected_schema_hash,
            publisher,
            marker,
            remote_lease,
        )
    }

    /// Tear down a network→local INGRESS bridge for `topic`
    /// — the inverse of [`Self::register_ingress_topic`], the core-level release the
    /// `cerulion-netd` refcount-0 path drives when the last consumer of a mirror
    /// leaves.
    ///
    /// Delegates to
    /// [`crate::transport::network::NetworkManager::unregister_ingress`], which
    /// undeclares the zenoh data subscriber + the liveliness DEMAND token (so a
    /// remote egress publisher's bridge flag flips OFF and the frame stops crossing
    /// the network), releases the egress-suppressed local injection publisher
    /// (freeing the mirror topic's iceoryx2 publisher slot so a later re-register
    /// cleanly re-creates the mirror), and clears the topic from the
    /// self-ingress exclusion set (it is no longer ingressed → once again an egress
    /// candidate).
    ///
    /// # NOT a perfect inverse — the watch is intentionally kept
    ///
    /// [`Self::register_ingress_topic`] starts the shared liveliness WATCH task as
    /// its latched step 1; this does NOT stop it. The watch is ONE per manager,
    /// shared by every ingress topic AND the egress side (it flips remote bridge
    /// flags for produced topics too), so a per-topic unregister must not tear it
    /// down. It is stopped exactly once by `NetworkManager::Drop`.
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] when the manager has NO network
    ///   transport (nothing could have been ingress-registered) — mirrors
    ///   [`Self::register_ingress_topic`]'s no-network error.
    /// - [`TransportError::Internal`] — LOUD, not silent — if `topic` has NO
    ///   registered ingress bridge (never registered, or already unregistered), or
    ///   the ingress registry mutex is poisoned.
    #[must_use = "ingress unregistration result must be checked"]
    pub fn unregister_ingress_topic(&self, topic: &str) -> TransportResult<()> {
        let Some(network) = self.network.as_ref() else {
            return Err(TransportError::InvalidTransportConfig {
                reason: format!(
                    "network ingress teardown for topic '{topic}' requires a configured network \
                     transport, but this TransportManager has none — nothing could have been \
                     ingress-registered"
                ),
            });
        };
        network.unregister_ingress(topic)
    }

    /// Ensure the SELF-HEAL demand-keepalive loop re-affirms `topic` — what
    /// keeps a `cerulion-netd` mirror from going a SILENT BLACK HOLE after the robot's
    /// gateway restarts.
    ///
    /// A pure-ingress demander (netd) registers an ingress bridge via
    /// [`Self::register_ingress_topic`], which declares a ONE-SHOT liveliness demand
    /// token. If the robot's gateway restarts, the desk's peer-mode zenoh session
    /// reconnects the endpoint (default `connect/timeout_ms=-1` retries forever) but
    /// the dialer-side demand-token declaration does NOT reliably re-cross the fresh
    /// link (zenoh 1.8 interest asymmetry), so egress never re-enables — the
    /// silent black hole. This starts the demand-GET keepalive (a
    /// dialer→accepter QUERY — the wire direction that DOES cross a reconnected /
    /// strict link) over the netd's dynamic ingress set, which re-affirms egress
    /// within one pass once the transport is back. Call it once per demanded topic,
    /// right after `register_ingress_topic`. Idempotent + start-once.
    ///
    /// A gateway adds its ingress topics to the same set at boot, so the
    /// manager's one loop demands both.
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] when no network transport is
    ///   configured (mirrors [`Self::register_ingress_topic`]).
    /// - [`TransportError::SessionCreation`] if the keepalive thread cannot spawn.
    #[must_use = "ingress demand keepalive result must be checked"]
    pub fn ensure_ingress_demand_keepalive(&self, topic: &str) -> TransportResult<()> {
        let Some(network) = self.network.as_ref() else {
            return Err(TransportError::InvalidTransportConfig {
                reason: format!(
                    "the ingress demand keepalive for topic '{topic}' requires a configured \
                     network transport, but this TransportManager has none"
                ),
            });
        };
        network.ensure_ingress_demand_keepalive(topic)
    }

    /// Drop `topic` from the self-heal demand-keepalive set (its mirror was
    /// torn down at refcount 0). A no-network manager or a never-registered topic is
    /// a silent no-op — teardown must never fail on cleanup.
    pub fn remove_ingress_demand_keepalive(&self, topic: &str) {
        if let Some(network) = self.network.as_ref() {
            network.remove_ingress_demand_keepalive(topic);
        }
    }

    /// Run ONE inline demand-GET pass over the keepalive set — the PROMPT
    /// belt the netd health watch drives when a mirror goes stale, so a returning
    /// robot gateway is re-demanded immediately rather than after the next
    /// background pass. `should_abort` is polled before the pass and between GETs
    /// (the caller threads its shutdown flag so a teardown mid-pass returns after
    /// the current GET).
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] when no network transport is
    ///   configured.
    /// - [`TransportError::SessionCreation`] if the session cannot open.
    #[must_use = "ingress demand-get pass result must be checked"]
    pub fn run_ingress_demand_get_pass(
        &self,
        should_abort: &dyn Fn() -> bool,
    ) -> TransportResult<()> {
        let Some(network) = self.network.as_ref() else {
            return Err(TransportError::InvalidTransportConfig {
                reason: "the ingress demand-get pass requires a configured network transport, \
                         but this TransportManager has none"
                    .to_string(),
            });
        };
        network.run_ingress_demand_get_pass(should_abort)
    }

    /// Observable state (Principle #3): the number of topics in the self-heal
    /// demand-keepalive set — `0` on a no-network manager. Observable for tests +
    /// operators.
    pub fn ingress_demand_keepalive_topic_count(&self) -> usize {
        self.network
            .as_ref()
            .map(|n| n.ingress_demand_keepalive_topic_count())
            .unwrap_or(0)
    }

    /// Ensure the network liveliness WATCH task is running — the
    /// pure-EGRESS side's hook. A machine that only PUBLISHES to the network
    /// has no ingress registration to start the task, but its liveliness
    /// watcher must run for a REMOTE machine's ingress `TopicToken` to flip
    /// this machine's egress bridge flags on (`Put` → `enable_bridge`,
    /// `Delete` → `disable_bridge` — see `NetworkManager::start_task`). The
    /// graph build calls this once per egress topic.
    ///
    /// **Latched-idempotent**: the first successful call registers exactly ONE
    /// network-subscriber ref (starting the task and lazily opening the zenoh
    /// session); every later call — including via
    /// [`Self::register_ingress_topic`] — is a no-op `Ok(())`. Repeated calls
    /// do NOT stack the `NetworkManager` subscriber count, so the task runs
    /// for the manager's whole lifetime and is stopped exactly once by
    /// `NetworkManager::Drop`. A FAILED start un-latches, so a later retry can
    /// attempt the start again instead of latching a dead watch.
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] when no network transport
    ///   is configured (fix: the graph's `network:` block).
    /// - [`TransportError::SessionCreation`] if the zenoh session cannot open
    ///   or the watch thread cannot spawn.
    #[must_use = "bridge watch start result must be checked"]
    pub fn start_network_bridge_watch(&self) -> TransportResult<()> {
        let Some(network) = self.network.as_ref() else {
            return Err(TransportError::InvalidTransportConfig {
                reason: "the network bridge watch requires a configured network transport, \
                         but this TransportManager has none — add the graph's `network:` \
                         block or set `TransportConfig.network = \
                         Some(NetworkConfig { .. })` before initializing the transport"
                    .to_string(),
            });
        };
        // Latched-idempotent: `swap` wins the race — exactly one caller
        // proceeds to register; everyone else short-circuits Ok. (Fully
        // qualified `Ordering` — the module-level import is test-gated.)
        if self
            .network_watch_started
            .swap(true, std::sync::atomic::Ordering::SeqCst)
        {
            return Ok(());
        }
        if let Err(e) = network.add_network_subscriber(Arc::clone(&self.bridge_mgr)) {
            // Roll the failed registration back before un-latching. Safe for
            // BOTH failure arms: a session-creation failure never incremented
            // the count (saturating no-op here), and a post-increment
            // thread-spawn failure is decremented so a retry re-enters the
            // count==1 start path instead of silently never starting the task.
            network.remove_network_subscriber();
            self.network_watch_started
                .store(false, std::sync::atomic::Ordering::SeqCst);
            return Err(e);
        }
        Ok(())
    }

    /// The process's ONE runtime-egress registration channel, opened lazily on
    /// first use and shared from then on. Returns a CLONE of the shared
    /// handle; the caller holds NO lock afterwards, so the panic-capable
    /// registration work (the iceoryx2 loan + send) never runs under a guard —
    /// a panic there would otherwise POISON the slot's guard and turn every later
    /// registration in the process into the poisoned-lock error (every later
    /// publisher local-only). The slot lock is poison-TOLERANT besides
    /// (`into_inner`, the `lock_regime_latch` precedent: a torn `Option<Arc>`
    /// is still a valid one).
    ///
    /// CREATION is serialized by its own poison-tolerant mutex and
    /// double-checked against the slot, so exactly ONE control publisher is
    /// ever opened per process: N first registrations racing on an empty slot
    /// would otherwise EACH open a publisher before one won the install, and the
    /// control service caps writers at
    /// [`REG_CHANNEL_MAX_WRITERS`](reg_channel::REG_CHANNEL_MAX_WRITERS) — a
    /// concurrent burst larger than the cap would exhaust it and the losers'
    /// topics would stay local-only. Under the creation lock the ONLY
    /// panic-capable work is the channel OPEN (an iceoryx2 service open +
    /// publisher create): a panic there unwinds with the creation guard held —
    /// tolerated, a `Mutex<()>` has no state to tear, so the next creation
    /// simply retries — and the SLOT guard is never held across it. On the rmw
    /// path the caller's `catch_unwind` contains an open panic exactly like a
    /// send panic; elsewhere it propagates as any transport-construction
    /// panic does.
    fn dynamic_egress_channel(&self) -> TransportResult<Arc<reg_channel::RegistrationChannel>> {
        let existing = {
            let guard = self
                .dynamic_egress
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            guard.as_ref().map(Arc::clone)
        };
        if let Some(channel) = existing {
            return Ok(channel);
        }
        let _creating = self
            .dynamic_egress_create
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        // Double-check under the creation lock: a racer may have installed
        // the channel while this thread waited.
        let already = {
            let guard = self
                .dynamic_egress
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            guard.as_ref().map(Arc::clone)
        };
        if let Some(channel) = already {
            return Ok(channel);
        }
        let fresh = Arc::new(reg_channel::RegistrationChannel::open(&self.node)?);
        #[cfg(any(test, feature = "test-helpers"))]
        control_channel_creations::note(&self.node);
        let mut guard = self
            .dynamic_egress
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        Ok(Arc::clone(guard.get_or_insert(fresh)))
    }

    /// Test seam: how many control CHANNELS (each owning one control
    /// publisher) this manager has ever CREATED — the deterministic oracle for
    /// "exactly one open ever happens": an unserialized implementation that
    /// opened several and dropped the losers before any live sample could see
    /// them still COUNTED every open. Keyed to this manager's iceoryx2 node
    /// id, so sibling tests in a parallel binary cannot bleed into it.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn dynamic_egress_channel_creations_for_test(&self) -> u64 {
        control_channel_creations::count(&self.node)
    }

    /// Register `topic` for network egress AT RUNTIME from THIS
    /// (network-free) process — the cross-process entry point a `cerulion ros2
    /// attach` robot's dds_bridge calls for each raw route (`/utlidar/cloud`, …)
    /// as it opens the route's SHM publisher. Pushes a `(canonical topic,
    /// schema_hash)` record over the reserved `/__cerulion/gateway_topics` control
    /// service (see [`reg_channel`]); the separate
    /// GATEWAY process drains that service and feeds every record through its
    /// [`GatewayRuntime::register_runtime_topic`](crate::transport::gateway::GatewayRuntime::register_runtime_topic),
    /// so the raw route becomes BOTH discoverable (announced) AND demand-grantable.
    ///
    /// Cheap + network-free by construction: it requires NO zenoh session and NO
    /// `network:` config (a worker process is deliberately network-free — the
    /// gateway owns the robot's one session). The first call lazily opens the
    /// control publisher and starts a background thread that periodically
    /// RE-PUBLISHES the whole registration set, which closes the bring-up race
    /// (the gateway may open the control service AFTER many registrations were
    /// pushed) regardless of which process started first — see the
    /// [`reg_channel`] module docs.
    ///
    /// # Contract (what the return value means)
    ///
    /// `Ok(true)` / `Ok(false)` mean the topic is now QUEUED in this process's
    /// authoritative registration set (`true` = genuinely new, `false` = an
    /// idempotent repeat). It does NOT mean "announced right now": the record is
    /// carried to the gateway by the immediate live send AND the periodic
    /// republish belt, so a gateway that boots later still converges to the full
    /// set (see the [`reg_channel`] periodic-republication design). IDEMPOTENT at
    /// the callsite: repeat calls are fine.
    ///
    /// On `Err` NOTHING was queued — the record never entered the authoritative
    /// set and never reached the wire (no zombie). The caller should fix
    /// the topic name (for a validation error) or surface the error (for an
    /// environment / SHM failure); a bad topic silently ignored would leave the
    /// route un-announced and un-demandable forever.
    ///
    /// # Errors
    ///
    /// - [`TransportError::InvalidTransportConfig`] if `topic` is empty, if its
    ///   canonical (leading-slash) form exceeds
    ///   [`MAX_REG_TOPIC_LEN`](reg_channel::MAX_REG_TOPIC_LEN) bytes
    ///   (validated at THIS entry so an over-long name never enters the
    ///   authoritative map as a permanent un-encodable zombie), or if it is in the
    ///   reserved control-plane namespace
    ///   ([`RESERVED_TOPIC_PREFIX`](crate::transport::gateway::RESERVED_TOPIC_PREFIX))
    ///   — each refused LOUDLY, naming the topic + reason. This is defense in
    ///   depth: the gateway-side [`register_runtime_topic`](crate::transport::gateway::GatewayRuntime::register_runtime_topic)
    ///   is the backstop, but a bad topic must never reach the wire.
    /// - [`TransportError::Internal`] if the control service / publisher cannot be
    ///   opened (a broken SHM environment). The lazy-init slot's lock is
    ///   poison-TOLERANT and is never held across the iceoryx2 work, so a panic
    ///   elsewhere in the process cannot turn every later registration
    ///   into this error.
    #[must_use = "dynamic egress registration result must be checked"]
    pub fn register_dynamic_egress_topic(
        &self,
        topic: &str,
        schema_hash: u64,
    ) -> TransportResult<bool> {
        if topic.is_empty() {
            return Err(TransportError::InvalidTransportConfig {
                reason: "register_dynamic_egress_topic requires a non-empty topic name".to_string(),
            });
        }
        let canonical = crate::transport::network::canonical_topic(topic).into_owned();
        // Principle #6: enforce the topic-length bound HERE, at the writer
        // entry, on the CANONICAL name (canonicalization prepends '/', so a 512-byte
        // raw name becomes a 513-byte canonical one). Without this an over-long name
        // would pass the empty/reserved guards, land in the unbounded authoritative
        // map (`insert` returns newly=true → this returns Ok(true)), then FAIL to
        // encode on every send (`encode_record`'s `TopicTooLong`) — a permanent
        // zombie the caller was told succeeded, re-failing on every republish. Reject
        // it loudly instead, so nothing un-encodable ever enters the set.
        if canonical.len() > reg_channel::MAX_REG_TOPIC_LEN {
            // Truncate the echoed name so a pathologically huge topic cannot bloat
            // the error string.
            let shown: String = canonical.chars().take(64).collect();
            return Err(TransportError::InvalidTransportConfig {
                reason: format!(
                    "register_dynamic_egress_topic REFUSED: canonical topic '{shown}…' is \
                     {} bytes, exceeding the {}-byte limit (MAX_REG_TOPIC_LEN). Use a shorter \
                     topic name",
                    canonical.len(),
                    reg_channel::MAX_REG_TOPIC_LEN,
                ),
            });
        }
        // Defense in depth (item 2): refuse a control-plane name at THIS entry
        // too, with the SAME predicate the gateway backstop uses.
        if crate::transport::gateway::is_reserved_topic(&canonical) {
            return Err(TransportError::InvalidTransportConfig {
                reason: format!(
                    "register_dynamic_egress_topic REFUSED: '{canonical}' is in the reserved \
                     control-plane namespace '{}' — that namespace carries Cerulion's own control \
                     services (e.g. THIS registration channel), so registering it as robot egress \
                     would let data plumbing collide with the plumbing that carries it. Use a \
                     topic outside '{}'",
                    crate::transport::gateway::RESERVED_TOPIC_PREFIX,
                    crate::transport::gateway::RESERVED_TOPIC_PREFIX,
                ),
            });
        }
        // NO lock across the panic-capable work, and channel CREATION
        // serialized so exactly one control publisher is ever opened — both
        // rules are part of `dynamic_egress_channel`'s contract.
        let channel = self.dynamic_egress_channel()?;
        let newly = channel.register(&canonical, schema_hash);
        // Wake a zero-demand gateway sharing THIS manager so it
        // drains the control channel and announces the new topic now, rather than
        // at its next `GATEWAY_ZERO_DEMAND_IDLE` fallback tick. This is the
        // in-process half only (netd's egress plane registers on the same manager
        // its embedded gateway drives); a registration published from ANOTHER
        // process cannot bump an in-process condvar and is served by that fallback
        // — which is exactly why the fallback exists. Gated on `newly` for the same
        // reason `register_topic` is: the republish pump re-sends the whole set
        // periodically, and a bump per republish would wake an idle gateway for
        // nothing.
        if newly {
            self.bridge_manager().demand_signal().signal();
        }
        Ok(newly)
    }

    /// Observable state (Principle #3): whether THIS process's runtime-egress registration
    /// channel has a LIVE background republish thread — the belt that closes the
    /// bring-up race by periodically re-sending the whole registration set. The
    /// writer-side symmetry to the reader-side
    /// [`GatewayRuntime::runtime_registration_active`](crate::transport::gateway::GatewayRuntime::runtime_registration_active).
    ///
    /// `false` before the first [`Self::register_dynamic_egress_topic`] (the
    /// channel + pump are lazily created on first register), AND `false` if the
    /// channel exists but its pump thread failed to spawn OR has since DIED
    /// (liveness is a flag the thread body clears by RAII on ANY
    /// exit — a panic escaping the pump's per-tick containment included —
    /// never the mere existence of the thread's handle) — in either degraded
    /// state registrations still send immediately on each register call, but a
    /// late-booting gateway will not receive pre-boot registrations until the next
    /// register call re-sends them. A `false` after registrations have begun is
    /// the operator's signal that the automagic belt is down (see the spawn-failure
    /// warn and the pump-death error in [`reg_channel`]).
    pub fn registration_pump_active(&self) -> bool {
        let guard = self
            .dynamic_egress
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        guard.as_ref().is_some_and(|c| c.registration_pump_active())
    }

    /// Open a READER on the runtime-egress control service (see
    /// [`reg_channel`]) — the GATEWAY calls this
    /// once at boot and drains it each drive pass. Opened `open_or_create`, so a
    /// gateway that boots before any worker CREATES the service (the worker opens
    /// it later); both sides share ONE service config, so `open_or_create` is
    /// always compatible.
    ///
    /// # Errors
    ///
    /// [`TransportError::Internal`] if the control service / subscriber cannot be
    /// opened.
    pub(crate) fn create_registration_reader(
        &self,
    ) -> TransportResult<reg_channel::RegistrationReader> {
        reg_channel::RegistrationReader::open(&self.node)
    }

    /// Test seam: re-publish the whole runtime-egress registration set
    /// inline (no thread wait) — the deterministic driver for the ordering-race
    /// pin. No-op `0` if no registration has been made yet.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn republish_dynamic_egress_for_test(&self) -> usize {
        let guard = self
            .dynamic_egress
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        guard.as_ref().map(|c| c.republish()).unwrap_or(0)
    }

    /// Test seam: send arbitrary RAW bytes on the control publisher
    /// WITHOUT recording them — lets a test craft a hostile / malformed / reserved
    /// frame on the wire (a well-behaved worker never does this). Lazily opens the
    /// channel. Returns whether the send succeeded.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn dynamic_egress_send_raw_for_test(&self, bytes: &[u8]) -> TransportResult<bool> {
        Ok(self.dynamic_egress_channel()?.send_raw_for_test(bytes))
    }

    /// Test seam: the number of distinct topics in THIS process's
    /// runtime-egress registration set (`0` before the first registration).
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn dynamic_egress_record_count_for_test(&self) -> usize {
        let guard = self
            .dynamic_egress
            .lock()
            .unwrap_or_else(|e| e.into_inner());
        guard.as_ref().map(|c| c.record_count()).unwrap_or(0)
    }

    /// Test seam: the `schema_hash` THIS process's runtime-egress
    /// registration set holds for `topic` (canonical-keyed — the input is
    /// canonicalized to match how `register_dynamic_egress_topic` stores it), or