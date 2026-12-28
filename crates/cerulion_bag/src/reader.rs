// SPDX-License-Identifier: AGPL-3.0-only
//! [`BagReader`] — reads a Cerulion bag back via the `mcap` crate.
//!
//! The writer is hand-rolled (zero-copy `writev`), but the reader delegates to
//! the `mcap` crate: bags on disk ARE standard MCAP, so the crate's
//! `MessageStream` / `Summary` do the parsing, chunk decompression (a no-op for
//! our always-uncompressed chunks), and chunk-CRC validation.
//!
//! # Crash recovery (verdict: NATIVE)
//!
//! The `mcap` crate reads a truncated (torn-tail / no-summary) file up to the
//! last complete record: [`recover_messages`](BagReader::recover_messages)
//! streams with `Options::IgnoreEndMagic` and yields every complete message.
//! No linear-scan fallback is needed.
//!
//! How the bag ENDED is reported as a [`BagCompleteness`], because the stream
//! alone cannot distinguish two very different endings: a torn tail errors
//! terminally, but a crash landing exactly on a record boundary ends the
//! stream cleanly — and since the writer flushes at chunk granularity, a
//! recorder crash lands there OFTEN. Finalization is therefore detected
//! independently by fingerprinting the epilogue (the Footer record frame +
//! both magics).

use std::collections::BTreeMap;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock};

use cerulion_core::trace::bag::PREVIOUS_HASH_RECIPE;
use cerulion_core::trace_ring::{TraceRingRecord, TRACE_RECORD_SIZE};
use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use cerulion_core::wire::{
    upgrade_v1_frame, upgrade_v1_frame_into, FrameUpgradeError, WireHeader, V1_HEADER_SIZE,
    WIRE_HEADER_VERSION,
};
use indexmap::IndexMap;

use crate::error::{BagError, BagResult, CompressionErrorKind};
use crate::hash_remap::{remap_frame_schema_hash, HashRemap, HashRemapMiss};
use crate::record::ChunkCompression;
use crate::schema::{SchemaDescriptor, RESERVED_PREFIX, SCHEDULER_TRACE_TOPIC, SCHEMA_ENCODING};

/// The byte range of one recorded frame WITHIN a bag's mapped bytes (an offset +
/// length into [`BagReader::bytes`]), resolved on demand by [`BagReader::frame`].
///
/// Memory bound: replay serves recorded payloads as borrowed `&[u8]` slices
/// into the memory-mapped bag instead of owning a `Vec<u8>` per frame. A span is
/// 16 bytes regardless of the frame's payload size, so the per-topic span index
/// scales with FRAME COUNT, never payload bytes — replay peak RSS stays
/// independent of bag size (the map itself is page-cache-backed, kernel-evictable
/// under pressure; only the working set is resident).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameSpan {
    /// Byte offset of the frame's first byte within [`BagReader::bytes`].
    pub offset: usize,
    /// Frame length in bytes (the full wire frame: header + payload, in the
    /// current header layout even when the bag recorded an older one).
    pub len: usize,
}

// ===========================================================================
// Advise-behind — bag-map memory POLICY (zero effect on replayed bytes)
// ===========================================================================
//
// A finalized bag is IMMUTABLE and consumed once, monotonically per stream. Its
// true working set during replay is O(read-ahead window), yet a naive mmap read
// leaves every touched page resident — a 200 GB bag peaks RSS at the machine's RAM
// ceiling. This module lets replay hand the kernel a MONOTONIC min-cursor
// watermark; pages strictly BEHIND it (already consumed by every live stream)
// are `madvise`d away in coarse batches.
//
// PRINCIPLE #7: the mapping is a read-only view of an immutable file, so
// `MADV_DONTNEED`/`MADV_FREE` cannot change one replayed byte — a re-touched
// page simply re-faults the SAME bytes from disk. Eviction is pure memory
// policy; the replay verdict is byte-identical with it active, disabled, or
// compiled out (proven by the Principle-#7 pin in the engine test).

/// Default eviction batch: only `madvise` once the min cursor has advanced this
/// far past the last-evicted offset, so the syscall fires ~once per this many
/// bytes streamed — never on the per-record path. Coarse on purpose (the
/// per-record cost stays a single atomic load + a branch).
pub const ADVISE_BEHIND_BATCH_BYTES: usize = 256 * 1024 * 1024;

/// The de-pin window: the MAX bytes the replay loop's DATA cursor
/// (`FrameFeed::oldest_needed_offset`) is allowed to lag behind the user-frame
/// walk HEAD before eviction stops waiting for it.
///
/// The replay-loop watermark is the min over three cursors — the user-frame
/// feed's oldest still-buffered offset plus every rank's fire/boundary trace
/// frontier. The trace cursors self-heal (an exhausted walk reports the
/// data-section end), but the DATA cursor can FREEZE at a low offset for the
/// whole remainder of a replay: an under-consumed produced topic (a diverging
/// candidate) or a large inter-arrival gap leaves that topic's queue front
/// pinned while the walk races ahead, so the k-way min never advances and the
/// mapped resident set climbs ~monotonically (the 200 GB-class RSS blowup on a
/// lossy bag). Because the feed retains only `FrameSpan` OFFSETS (never a live
/// map borrow) and every borrowed frame slice is dropped before the advise
/// call, a page behind a buffered-but-unconsumed span is safe to evict — it
/// re-faults byte-identical if the lagging consumer ever reaches it (Principle
/// #7, exactly the guarantee eviction already rests on). So the loop evicts
/// behind `max(oldest_needed, walk_head − ADVISE_MAX_LAG_BYTES)`, capping the
/// lagging-cursor contribution at this window and accepting a BOUNDED re-fault.
///
/// Chosen ≥ the batch so a healthy walk-ahead skew (`O(topics × burst)`, KB–MB)
/// never triggers a re-fault. The de-pin bites only once a topic's oldest
/// unconsumed frame lags the walk head by more than this window: a frozen
/// consumer (a diverging / under-producing candidate) always, and — on a bag
/// LARGER than this window — a legitimately low-rate or latched consumed topic
/// (e.g. a once-published `/tf_static` racing high-rate topics) too. The latter
/// is NOT pathological: it pays only a BOUNDED re-fault of its lagging pages
/// once it finally consumes them, and the verdict is unaffected (Principle #7).
/// No BALANCED bag (every topic consumed near its production rate) reaches it. A
/// test seam ([`BagReader::set_advise_behind_lag_for_test`]) lowers the window so
/// a small bag's replay exercises the de-pin.
pub const ADVISE_MAX_LAG_BYTES: usize = 256 * 1024 * 1024;

/// One recorded advise-behind DECISION — the test probe surface (see
/// [`BagReader::enable_advise_behind_probe`]). Records the page-aligned region
/// handed to `madvise` plus the min-cursor watermark that authorized it, so a
/// test can assert `end <= watermark` (never evict past the slowest cursor).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AdviseCall {
    /// Page-aligned start offset (exclusive of nothing — the region is `[start, end)`).
    pub start: usize,
    /// Page-aligned end (exclusive). Invariant: `end <= watermark`.
    pub end: usize,
    /// The min-cursor watermark at call time.
    pub watermark: usize,
}

/// Process-cached page size (`sysconf(_SC_PAGESIZE)`) — 16 KiB on aarch64
/// macOS, 4 KiB on x86-64; `madvise` requires a page-aligned start, so a fixed
/// 4096 would be WRONG on 16 KiB-page hosts.
fn page_size() -> usize {
    static PAGE: AtomicUsize = AtomicUsize::new(0);
    let cached = PAGE.load(Ordering::Relaxed);
    if cached != 0 {
        return cached;
    }
    // SAFETY: `sysconf` is a pure query with no pointer args.
    let ps = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
    let ps = if ps > 0 { ps as usize } else { 4096 };
    PAGE.store(ps, Ordering::Relaxed);
    ps
}

/// PURE watermark math (no syscall, no state): given the last page-aligned end
/// already evicted, the current min-cursor `watermark`, the map length, the
/// batch threshold and the page size, return the `[start, end)` region to evict
/// NOW, or `None` if the min cursor has not advanced a full batch past
/// `last_end`.
///
/// `end` = `min(watermark, map_len)` rounded DOWN to a page — so eviction stays
/// at or behind the `watermark` the caller hands in, never touching that page
/// nor anything ahead of it. (The caller's `watermark` is the k-way min of the
/// live cursors, but the DATA cursor is DE-PINNED per `ADVISE_MAX_LAG_BYTES`, so
/// the watermark may legitimately sit ABOVE a lagging data stream's still-
/// buffered front; those below-watermark pages re-fault byte-identical if that
/// stream reaches them — Principle #7.)
/// `start` = `last_end` (kept page-aligned by construction). `Some` only when
/// `end - last_end >= batch` (coarse batching) — the never-advise-past-min
/// invariant is `end <= watermark`, which holds because align-down never raises
/// a value.
fn advise_behind_region(
    last_end: usize,
    watermark: usize,
    map_len: usize,
    batch: usize,
    page: usize,
) -> Option<(usize, usize)> {
    debug_assert!(page.is_power_of_two());
    let capped = watermark.min(map_len);
    let end = capped & !(page - 1); // align DOWN (page is a power of two).
    if end <= last_end || end - last_end < batch {
        return None;
    }
    Some((last_end, end))
}

/// The eviction advice for touched-then-done pages: `MADV_DONTNEED` frees them
/// immediately on Linux and Android; macOS has no equivalent immediate-drop for a shared
/// file map (its `MADV_DONTNEED` is a soft hint), so `MADV_FREE` — which lets
/// the kernel reclaim the pages under pressure — is the closest macOS analogue.
#[cfg(any(target_os = "linux", target_os = "android"))]
const EVICT_ADVICE: libc::c_int = libc::MADV_DONTNEED;
#[cfg(all(unix, not(any(target_os = "linux", target_os = "android"))))]
const EVICT_ADVICE: libc::c_int = libc::MADV_FREE;

/// Per-reader advise-behind state (interior-mutable — [`BagReader`] is shared
/// `&self` behind an `Arc` during replay, and the driver is called once per
/// step from the single replay thread).
struct AdviseState {
    /// Page-aligned end offset already handed to `madvise` — the low edge of
    /// the still-resident window. Monotonic within one streaming pass.
    last_end: AtomicUsize,
    /// Advice is advisory: on the FIRST `madvise` error we warn once, then stay
    /// quiet (never fail the replay, but never silently ignore forever either).
    warned: AtomicBool,
    /// `true` in production. A test seam ([`BagReader::set_advise_behind_enabled`])
    /// disables eviction to prove the replay verdict is identical with the
    /// policy off (Principle #7).
    enabled: AtomicBool,
    /// Test probe for the REPLAY-LOOP driver ([`BagReader::advise_evict_behind`],
    /// the k-way min-cursor watermark): when `Some`, every eviction DECISION is
    /// recorded. Always `None` in production (a single `Mutex` load per batch,
    /// never per record).
    probe: Mutex<Option<Vec<AdviseCall>>>,
    /// Test probe for the PER-PASS driver ([`BagReader::advise_evict_behind_scoped`]
    /// — the pre/post-loop full-file passes: completeness scan, aggregate fold,
    /// trace/consistency validate walks). Kept SEPARATE from `probe` so a test
    /// observing the replay-loop sweep never sees pre-pass evictions folded in
    /// (and vice versa) — the two drivers advance independent cursors, so their
    /// decision streams must not be conflated. Always `None` in production.
    scoped_probe: Mutex<Option<Vec<AdviseCall>>>,
    /// Eviction batch threshold — [`ADVISE_BEHIND_BATCH_BYTES`] in production; a
    /// test seam lowers it so a SMALL bag's replay exercises real eviction.
    /// Shared by both drivers (production coarseness is identical either way).
    batch: AtomicUsize,
    /// The de-pin window — [`ADVISE_MAX_LAG_BYTES`] in production; the max
    /// bytes the replay loop's DATA cursor may lag the user-frame walk head
    /// before eviction stops waiting for it (see [`ADVISE_MAX_LAG_BYTES`]). A
    /// test seam lowers it so a SMALL bag's replay exercises the de-pin. Read by
    /// the replay-loop driver only (the per-pass scoped driver walks one stream
    /// front-to-back and never lags).
    max_lag: AtomicUsize,
}

impl Default for AdviseState {
    fn default() -> Self {
        Self {
            last_end: AtomicUsize::new(0),
            warned: AtomicBool::new(false),
            enabled: AtomicBool::new(true),
            probe: Mutex::new(None),
            scoped_probe: Mutex::new(None),
            batch: AtomicUsize::new(ADVISE_BEHIND_BATCH_BYTES),
            max_lag: AtomicUsize::new(ADVISE_MAX_LAG_BYTES),
        }
    }
}

/// A PASS-SCOPED advise-behind cursor: an independent monotonic `last_end` for
/// ONE sequential full-file walk, sharing the reader's batch / enabled /
/// warned config. Each standalone pre-loop (and rare post-loop) pass — the
/// completeness scan, the `RecordedMessages`-style aggregate fold, the
/// trace/consistency validate walks — creates its OWN cursor and advises behind
/// ITS frontier via [`BagReader::advise_evict_behind_scoped`].
///
/// A hazard solved by per-walk state (NOT a shared mutable
/// `last_end`): the replay LOOP's `AdviseState` `last_end` is monotonic
/// within ONE pass. A second sequential pass restarting from offset 0 would be
/// STARVED by a high shared `last_end` (its watermark never advances a batch
/// PAST it, so it never evicts), and resetting the shared cursor to 0 for the
/// pre-pass would then REWIND the loop's own cursor. A separate per-pass cursor
/// removes the coupling entirely — the loop's `last_end` is never touched by
/// any pass, and each pass advises behind its own position.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct AdviseCursor {
    /// Page-aligned end offset this pass has already handed to `madvise`.
    last_end: usize,
}

impl AdviseCursor {
    /// A fresh cursor at offset 0 — one per sequential full-file pass.
    pub fn new() -> Self {
        Self { last_end: 0 }
    }
}

/// The bytes of an open bag: either the memory map ([`BagReader::open`], the
/// normal path — the file is mapped read-only, no heap copy) or an owned buffer
/// ([`BagReader::from_bytes`], the in-memory test path). Both `Deref` to `&[u8]`
/// so every reader method is source-agnostic.
enum BagBytes {
    /// The read-only memory map of the bag file (the whole file, demand-paged).
    Mapped(memmap2::Mmap),
    /// An owned byte buffer (tests / already-in-memory bags).
    Owned(Vec<u8>),
}

impl std::ops::Deref for BagBytes {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        match self {
            BagBytes::Mapped(m) => m,
            BagBytes::Owned(v) => v,
        }
    }
}

/// A channel as read back from a bag, with its decoded `cerulion` descriptor.
#[derive(Debug, Clone)]
pub struct BagChannel {
    /// The MCAP channel id.
    pub id: u16,
    /// The topic name.
    pub topic: String,
    /// The qualified schema name.
    pub schema_name: String,
    /// The Schema record `encoding` (`cerulion` for our channels).
    pub schema_encoding: String,
    /// The channel `message_encoding`.
    pub message_encoding: String,
    /// The decoded descriptor, if the schema encoding is `cerulion`.
    pub descriptor: Option<SchemaDescriptor>,
    /// How the topic's transport was PROVISIONED, read from the
    /// Channel record's `metadata` map.
    ///
    /// Every field is `None` on a pre-provisioning bag (the map was empty) and on any
    /// channel whose recorder declared nothing — "not recorded", never a
    /// fabricated default. See [`crate::ChannelProvisioning`].
    pub provisioning: crate::ChannelProvisioning,
}

/// A message read back from a bag.
#[derive(Debug, Clone)]
pub struct BagMessage {
    /// The channel id it was published on.
    pub channel_id: u16,
    /// The topic name.
    pub topic: String,
    /// The per-channel sequence number.
    pub sequence: u32,
    /// The record log time (ns).
    pub log_time: u64,
    /// The record publish time (ns).
    pub publish_time: u64,
    /// The (owned) payload bytes.
    pub data: Vec<u8>,
}

/// An attachment read back from a bag.
#[derive(Debug, Clone)]
pub struct BagAttachment {
    /// The attachment name.
    pub name: String,
    /// The attachment media type.
    pub media_type: String,
    /// The attachment log time (ns).
    pub log_time: u64,
    /// The attachment create time (ns).
    pub create_time: u64,
    /// The (owned) attachment bytes.
    pub data: Vec<u8>,
}

/// A metadata record read back from a bag.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BagMetadata {
    /// The metadata record name.
    pub name: String,
    /// Key-value entries in sorted key order.
    pub metadata: BTreeMap<String, String>,
}

/// How a bag's byte stream ended — the crash-recovery completeness signal.
///
/// Replay tooling branches on this: anything other than
/// [`Finalized`](Self::Finalized) means the recording did not close cleanly and
/// strict replay should be refused unless explicitly allowed.
#[derive(Debug)]
#[non_exhaustive]
pub enum BagCompleteness {
    /// The bag was [`finalize`](crate::BagWriter::finalize)d: the epilogue
    /// (Footer record + closing magic) is present. The summary/Statistics are
    /// trustworthy.
    Finalized,
    /// The stream ended CLEANLY at a RECORD boundary but the finalization
    /// epilogue is missing — the recorder died after a chunk flush (the common
    /// crash point, since the writer flushes at chunk granularity) or after any
    /// other top-level record, such as a mid-file channel registration
    /// or an attachment. All recovered messages are complete; there is no
    /// summary.
    ///
    /// The NAME is kept deliberately: it is public API, a chunk boundary remains
    /// by far the likeliest place to land, and the variant's meaning — "clean
    /// ending, no epilogue" — is unchanged by widening which records can precede
    /// it.
    TruncatedAtChunkBoundary,
    /// The stream ended INSIDE a record or on a failed chunk CRC; carries the
    /// error that stopped the scan. Messages recovered before the tear are
    /// complete; everything after is lost.
    TornTail(BagError),
}

impl BagCompleteness {
    /// `true` only for [`Finalized`](Self::Finalized).
    pub fn is_finalized(&self) -> bool {
        matches!(self, BagCompleteness::Finalized)
    }
}

/// Reads a Cerulion bag. Backs onto a read-only memory map of the file
/// ([`open`](Self::open)) so recorded payloads are served as borrowed page-cache
/// slices, or an owned buffer ([`from_bytes`](Self::from_bytes)) for tests.
///
/// # Torn-file hazard (mmap contract)
///
/// The mapped file is treated STRICTLY read-only. If another process truncates
/// or rewrites the bag while a [`BagReader`] holds it open, touching an evicted
/// page of the shrunken/rewritten region is undefined behavior (a `SIGBUS` on
/// most platforms) — the same hazard any `mmap` reader carries. Replay tooling
/// opens finalized bags that are not being written; concurrent modification is
/// out of contract.
pub struct BagReader {
    data: BagBytes,
    /// The handle the mapping was made from, held for the reader's lifetime.
    ///
    /// `None` for [`BagReader::from_bytes`], which has no file.
    ///
    /// Retained so a caller that needs a FACT ABOUT THE FILE — its mode, its
    /// size, its identity — can ask THIS inode rather than re-resolving the
    /// path. `cerulion bag migrate` stamps the source bag's size and SHA-256
    /// into its provenance record and copies the recording's permissions onto
    /// the migrated copy; reading any of those back by name lets a concurrent
    /// replacement of the path describe a file the migration never read. Holding
    /// the handle also keeps the mapped inode from being recycled while the map
    /// is live.
    file: Option<std::fs::File>,
    /// Advise-behind state (memory policy only — see
    /// [`advise_evict_behind`](Self::advise_evict_behind)).
    advise: AdviseState,
    /// This reader's process-unique id, carried by every [`WalkPosition`] it
    /// produces so a position can resume only on the reader that produced it.
    reader_id: u64,
    /// The upgraded copies of a version 1 bag's user frames, built on the
    /// first frame walk (see [`LegacyFrames`]). Empty for a current bag.
    legacy: OnceLock<LegacyFrames>,
    /// Serializes the first [`Self::legacy_frames`] build so racing threads
    /// do not build duplicate copies or observe `legacy` before counters are
    /// published.
    legacy_init: Mutex<()>,
    /// Version 1 frames served unchanged because they are not one whole
    /// version 1 frame (see [`BagReader::legacy_passthrough_count`]).
    legacy_passthrough: AtomicU64,
    /// The topics already warned about a passed-through frame.
    legacy_passthrough_warned: Mutex<std::collections::BTreeSet<String>>,
    /// The upgraded-copy limit, [`LEGACY_UPGRADE_CAP_BYTES`] unless a test
    /// lowered it.
    legacy_cap: AtomicUsize,
    /// True while this reader is building its legacy copy and has not yet
    /// published that build's hash-remap checks. A message stream that sees a
    /// recorded-hash frame while this is set waits until those checks are
    /// published, so a leading hit is not dropped before the build's misses
    /// open a regime.
    /// Whether a legacy build has not yet published its hash-remap checks,
    /// together with the topics whose recorded-hash frame a message stream
    /// read while that build was pending and while no miss had been counted.
    /// One mutex owns both, so a hit is queued only while the build is still
    /// pending, and finishing the build (published or failed) clears both.
    legacy_deferred_hits: Mutex<LegacyDeferredHits>,
    /// TEST SEAM: when set, the legacy build waits here after its walks and
    /// before it decides how to publish its checks, so a test can run a
    /// concurrent message stream inside that window.
    #[cfg(any(test, feature = "test-helpers"))]
    legacy_publish_gate: Mutex<Option<std::sync::Arc<LegacyPublishGate>>>,
    /// TEST SEAM: when set, the legacy build waits here after it marks its
    /// checks pending and before it scans frames, so a test can finish a
    /// concurrent message stream before the publish decision re-reads misses.
    #[cfg(any(test, feature = "test-helpers"))]
    legacy_scan_gate: Mutex<Option<std::sync::Arc<LegacyPublishGate>>>,
    /// TEST SEAM: when set, a stream hit that saw no miss yet waits here
    /// before it locks the deferred-hit set, so a test can finish publication
    /// between the pending check and the insert.
    #[cfg(any(test, feature = "test-helpers"))]
    legacy_hit_gate: Mutex<Option<std::sync::Arc<LegacyPublishGate>>>,
    /// The recorded-to-current schema hash table of
    /// [`BagReader::install_hash_remap`], set at most once.
    hash_remap: OnceLock<HashRemap>,
    /// Frames of a remapped channel served unchanged because they did not
    /// carry the channel's recorded hash (see
    /// [`BagReader::hash_remap_miss_count`]).
    hash_remap_misses: AtomicU64,
    /// One flood latch per topic that had a frame the remap could not
    /// rewrite: a loud first miss, counted repeats, one recovery line.
    hash_remap_latches: Mutex<BTreeMap<String, FailureRegimeLatch>>,
    /// Lazily populated decompressed bodies for `"zstd"` chunks. Remains
    /// uninitialized (zero heap allocation) for uncompressed bags so they stay
    /// 100% zero-copy on mmap.
    decompressed_chunks: OnceLock<DecompressedChunks>,
    /// Per-chunk decompressed byte limit, [`MAX_DECOMPRESSED_CHUNK_BYTES`]
    /// unless a test lowered it.
    max_decompressed_chunk_bytes: AtomicUsize,
    /// Per-reader total decompressed arena limit, [`MAX_DECOMPRESSED_BAG_BYTES`]
    /// unless a test lowered it.
    max_decompressed_bag_bytes: AtomicUsize,
}

/// Hard per-chunk ceiling for decompressed Zstd chunk bodies (256 MiB).
///
/// Checked against `ChunkHeader::uncompressed_size` before any allocation so a
/// corrupt or malicious chunk cannot cause an out-of-memory abort.
pub const MAX_DECOMPRESSED_CHUNK_BYTES: usize = 256 * 1024 * 1024;

/// Hard per-reader total ceiling for cached decompressed chunk bodies held for
/// frame walks (2 GiB, matching [`LEGACY_UPGRADE_CAP_BYTES`]).
pub const MAX_DECOMPRESSED_BAG_BYTES: usize = 2 << 30;

/// Decompressed bodies of `"zstd"` chunks held for the lifetime of a
/// [`BagReader`] so [`BagReader::frame`] can return borrowed `&[u8]` slices.
#[derive(Default)]
struct DecompressedChunks {
    /// Maps a compressed Chunk record's absolute body start offset in the bag
    /// file to `(arena_offset, arena_len)` inside [`Self::arena`].
    by_chunk_offset: BTreeMap<usize, (usize, usize)>,
    /// Decompressed chunk bodies laid out back to back.
    arena: Vec<u8>,
}

/// The most user-frame bytes [`BagReader`] will hold upgraded in memory for a
/// version 1 bag's frame walks: 2 GiB. The frame walks hand out slices that
/// live as long as the reader, so a version 1 bag's frames are upgraded into
/// ONE copy per reader, reserved at its exact size on the first walk and held
/// until the reader drops: a version 1 bag costs its user frames' size in
/// memory, a current bag nothing. A larger version 1 bag is refused by the
/// frame walk with [`BagError::LegacyUpgrade`] naming `cerulion bag migrate`;
/// the message streams upgrade one message at a time and have no such limit,
/// which is what `cerulion bag migrate` uses to write a current copy, and
/// [`BagReader::user_frames_as_recorded`] reads such a bag without upgrading.
pub const LEGACY_UPGRADE_CAP_BYTES: usize = 2 << 30;

/// A bag recorded with the version 1 wire header (a version 1 schema
/// descriptor) carries 32-byte headers. Its user frames are upgraded ONCE, on
/// the first frame walk, into an arena reserved at its exact size (and refused
/// above [`LEGACY_UPGRADE_CAP_BYTES`]); the walk then yields spans into the
/// arena and [`BagReader::frame`] serves the upgraded bytes, so every span
/// consumer reads current frames without knowing the bag was older. The walk
/// API hands out slices that live as long as the reader, which is why the
/// upgraded copy is held for the reader's lifetime rather than per frame. An
/// arena span's offset is past the end of the mapped bytes
/// (`map_len + position`), which is how [`BagReader::frame`] tells the two
/// apart. A frame that cannot be upgraded is in the index as
/// [`LegacySlot::Unchanged`]: the walk serves it from the map as recorded.
///
/// The same copy serves a channel recorded with the earlier schema hash once a
/// [`HashRemap`] is installed ([`BagReader::install_hash_remap`]) and holds a
/// DIFFERENT current hash for it: its frames are copied into the arena with
/// the hash rewritten, a version 1 channel's in the same step as the header
/// upgrade. A channel the remap keeps at the same hash needs no rewrite: with
/// the current header its frames stay in the map, each checked once in place
/// (`kept`) and counted against nothing; a version 1 one is checked as its
/// header is upgraded.
#[derive(Default)]
struct LegacyFrames {
    /// The user channels served from the arena: the version 1 channels and
    /// the channels of `remaps`.
    channels: std::collections::BTreeSet<u16>,
    /// The channels among `channels` whose frames carry the 32-byte header.
    v1: std::collections::BTreeSet<u16>,
    /// Per remapped channel, the `(recorded, current)` hash its frames are
    /// rewritten between.
    remaps: BTreeMap<u16, (u64, u64)>,
    /// Per version 2 header channel whose hash the remap keeps, the hash its
    /// frames are checked against in place: no copy, no arena bytes, not in
    /// `channels`.
    kept: BTreeMap<u16, u64>,
    /// `(raw span offset, slot)` for every user frame of those channels, sorted
    /// by raw span offset so binary search works across mixed compressed and
    /// uncompressed chunks.
    index: Vec<(usize, LegacySlot)>,
    /// The upgraded frames, back to back.
    arena: Vec<u8>,
}

/// Where one version 1 frame is served from.
#[derive(Debug, Clone, Copy)]
enum LegacySlot {
    /// Upgraded into the arena at `(offset, length)`.
    Upgraded(usize, usize),
    /// Served from the map as recorded (it cannot be upgraded; counted).
    Unchanged,
}

/// Check that `src` carries the schema hash `recorded`, without rewriting it:
/// the same decision [`remap_frame_schema_hash`] reaches on those bytes.
fn check_recorded_hash(src: &[u8], recorded: u64) -> Result<(), HashRemapMiss> {
    let n = src.len().min(8);
    let mut head = [0u8; 8];
    head[..n].copy_from_slice(&src[..n]);
    remap_frame_schema_hash(&mut head[..n], recorded, recorded)
}

/// Cap on check notes kept in memory during one [`BagReader::legacy_frames`]
/// build. A normal bag (no stray or passthrough frames) stores nothing; a bag
/// with at most this many state-changing check notes publishes them directly
/// without a replay walk; past this cap the buffer drops its entries and falls
/// back to [`BagReader::publish_legacy_build_checks`], keeping build memory
/// bounded on adversarial inputs.
const LEGACY_BUILD_NOTE_CAP: usize = 64;

enum LegacyBuildNote<'a> {
    Passthrough {
        topic: &'a str,
        error: FrameUpgradeError,
    },
    RemapMiss {
        topic: &'a str,
        miss: HashRemapMiss,
    },
    RemapHit {
        topic: &'a str,
    },
}

struct LegacyBuildNotes<'a> {
    entries: Vec<LegacyBuildNote<'a>>,
    /// Topics that may currently have an open failure regime in
    /// [`BagReader::hash_remap_latches`] (opened by a miss in this build, or
    /// already open from an earlier stream). Only a hit on a topic in this set
    /// can close a regime; consecutive hits are no-ops and are not recorded.
    open_regimes: std::collections::HashSet<&'a str>,
    overflowed: bool,
}

impl<'a> LegacyBuildNotes<'a> {
    // hot-path-alloc-ok-fn: once per reader, a version 1 or earlier-hash recording only.
    fn new(prior_misses: bool, built: &LegacyFrames, topic_by_id: &BTreeMap<u16, &'a str>) -> Self {
        let mut notes = Self {
            entries: Vec::new(),
            open_regimes: std::collections::HashSet::new(),
            overflowed: false,
        };
        if prior_misses {
            for id in built.remaps.keys().chain(built.kept.keys()) {
                let topic = topic_by_id.get(id).copied().unwrap_or("<unknown>");
                notes.open_regimes.insert(topic);
                if notes.open_regimes.len() > LEGACY_BUILD_NOTE_CAP {
                    notes.overflow();
                    break;
                }
            }
        }
        notes
    }

    #[inline]
    fn is_overflowed(&self) -> bool {
        self.overflowed
    }

    #[inline]
    fn needs_hit_note(&self) -> bool {
        !self.overflowed && !self.open_regimes.is_empty()
    }

    fn overflow(&mut self) {
        self.overflowed = true;
        self.entries.clear();
        self.entries.shrink_to_fit();
        self.open_regimes.clear();
        self.open_regimes.shrink_to_fit();
    }

    // hot-path-alloc-ok-fn: bounded to LEGACY_BUILD_NOTE_CAP entries on cold recording read path.
    fn push(&mut self, note: LegacyBuildNote<'a>) {
        if self.overflowed {
            return;
        }
        if self.entries.len() >= LEGACY_BUILD_NOTE_CAP {
            self.overflow();
            return;
        }
        self.entries.push(note);
    }

    // hot-path-alloc-ok-fn: bounded to LEGACY_BUILD_NOTE_CAP entries on cold recording read path.
    fn record_passthrough(&mut self, topic: &'a str, error: FrameUpgradeError) {
        self.push(LegacyBuildNote::Passthrough { topic, error });
    }

    // hot-path-alloc-ok-fn: bounded to LEGACY_BUILD_NOTE_CAP entries on cold recording read path.
    fn record_remap_miss(&mut self, topic: &'a str, miss: HashRemapMiss) {
        if self.overflowed {
            return;
        }
        if self.entries.len() >= LEGACY_BUILD_NOTE_CAP {
            self.overflow();
            return;
        }
        self.entries
            .push(LegacyBuildNote::RemapMiss { topic, miss });
        self.open_regimes.insert(topic);
    }

    // hot-path-alloc-ok-fn: bounded to LEGACY_BUILD_NOTE_CAP entries on cold recording read path.
    fn record_remap_hit(&mut self, topic: &'a str) {
        if self.overflowed || self.open_regimes.is_empty() {
            return;
        }
        if self.open_regimes.remove(topic) {
            self.push(LegacyBuildNote::RemapHit { topic });
        }
    }
}

impl LegacyFrames {
    /// How a mapped frame of a version 1 channel is served; `None` only for a
    /// frame the copy was not built from (unreachable for one walk of one bag).
    fn lookup(&self, mapped_offset: usize) -> Option<LegacySlot> {
        let i = self
            .index
            .binary_search_by_key(&mapped_offset, |&(raw, _)| raw)
            .ok()?;
        Some(self.index[i].1)
    }
}

/// How a channel's frames relate to this build's wire header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ChannelHeader {
    /// Served as recorded: this build's version, a reserved `__cerulion/*`
    /// channel (its payloads are not wire frames) or a channel with no
    /// descriptor (it states nothing).
    Current,
    /// Version 1 (the 32-byte header): upgraded on read.
    V1,
    /// Any other version: refused with [`BagError::UnsupportedWireHeader`].
    Unsupported(u16),
}

fn channel_header(topic: &str, descriptor: Option<&SchemaDescriptor>) -> ChannelHeader {
    let Some(d) = descriptor else {
        return ChannelHeader::Current;
    };
    if topic.starts_with(RESERVED_PREFIX) || d.wire_header_version == WIRE_HEADER_VERSION {
        ChannelHeader::Current
    } else if d.wire_header_version == 1 {
        ChannelHeader::V1
    } else {
        ChannelHeader::Unsupported(d.wire_header_version)
    }
}

fn unsupported(topic: &str, version: u16) -> BagError {
    BagError::UnsupportedWireHeader {
        topic: topic.to_string(),
        version,
    }
}

/// The `(recorded, current)` hash a channel's frames are checked and rewritten
/// between, if `remap` holds a current hash for a user channel recorded with
/// the earlier schema hash recipe. A type that kept its hash has
/// `recorded == current`: its frames are still checked, so a frame carrying
/// another hash is counted rather than served as if it were the channel's. The
/// caller copies only a changed hash (or a version 1 channel) into the arena;
/// it checks a kept one in place on the mapped bytes.
fn remap_of(
    remap: Option<&HashRemap>,
    topic: &str,
    descriptor: Option<&SchemaDescriptor>,
) -> Option<(u64, u64)> {
    let d = descriptor?;
    if topic.starts_with(RESERVED_PREFIX) || d.hash_recipe != PREVIOUS_HASH_RECIPE {
        return None;
    }
    remap?.get(d.schema_hash).map(|cur| (d.schema_hash, cur))
}

/// The source of [`BagReader::reader_id`]: a plain counter, so two live readers
/// never share an id. Policy-only (an equality check), never a replayed value.
static READER_IDS: AtomicU64 = AtomicU64::new(1);

/// TEST SEAM: a two-way handoff between a legacy build paused before it
/// publishes its checks and the test that runs a message stream meanwhile.
#[cfg(any(test, feature = "test-helpers"))]
#[derive(Default)]
pub struct LegacyPublishGate {
    reached: (Mutex<bool>, std::sync::Condvar),
    released: (Mutex<bool>, std::sync::Condvar),
    stream_miss: (Mutex<bool>, std::sync::Condvar),
}

#[cfg(any(test, feature = "test-helpers"))]
impl LegacyPublishGate {
    fn wait(pair: &(Mutex<bool>, std::sync::Condvar)) {
        let mut flag = pair
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        while !*flag {
            flag = pair
                .1
                .wait(flag)
                .unwrap_or_else(std::sync::PoisonError::into_inner);
        }
    }

    fn set(pair: &(Mutex<bool>, std::sync::Condvar)) {
        *pair
            .0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = true;
        pair.1.notify_all();
    }

    /// Block until the paused build reaches the gate.
    pub fn wait_until_reached(&self) {
        Self::wait(&self.reached);
    }

    /// Let the paused build continue to its publish decision.
    pub fn release(&self) {
        Self::set(&self.released);
    }

    fn pause(&self) {
        Self::set(&self.reached);
        Self::wait(&self.released);
    }

    fn note_stream_miss(&self) {
        Self::set(&self.stream_miss);
    }

    /// Block until a stream miss has been counted and is about to take the
    /// latch lock.
    pub fn wait_until_stream_miss(&self) {
        Self::wait(&self.stream_miss);
    }
}

/// Pending flag and the stream hits saved while it is set.
#[derive(Default)]
struct LegacyDeferredHits {
    pending: bool,
    topics: std::collections::BTreeSet<String>,
}

/// Clears the pending flag and any saved hits, including when the build returns an error.
struct LegacyChecksPending<'a> {
    reader: &'a BagReader,
}

impl LegacyChecksPending<'_> {
    fn finish(&self) {
        let mut hits = self
            .reader
            .legacy_deferred_hits
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        hits.pending = false;
        hits.topics.clear();
    }
}

impl Drop for LegacyChecksPending<'_> {
    fn drop(&mut self) {
        self.finish();
    }
}

impl BagReader {
    /// Open a bag file from disk, mapping it read-only (no full-file heap copy).
    ///
    /// A zero-length file cannot be mapped (`mmap` rejects a zero length), so it
    /// falls back to an empty owned buffer — the downstream not-an-MCAP-bag gate
    /// then rejects it exactly as a truncated file would.
    ///
    /// The map is `madvise(MADV_SEQUENTIAL)`'d immediately (Unix) — the
    /// whole replay consumes it front-to-back, so this doubles the kernel
    /// read-ahead window. `MADV_SEQUENTIAL`'s drop-behind is only a WEAK
    /// heuristic without memory pressure, though (a 200 GB pre-loop scan still
    /// peaked RSS to the machine's RAM ceiling), so it is NOT the memory bound: EVERY
    /// full-file sequential pass drives EXPLICIT batched advise-behind — the
    /// pre-loop passes (completeness scan, aggregate fold, trace/consistency
    /// validate walks) each via a per-pass [`AdviseCursor`]
    /// ([`advise_evict_behind_scoped`](Self::advise_evict_behind_scoped)), and
    /// the replay loop via the k-way min-cursor
    /// [`advise_evict_behind`](Self::advise_evict_behind).
    pub fn open(path: impl AsRef<Path>) -> BagResult<Self> {
        let file = std::fs::File::open(path)?;
        let len = file.metadata()?.len();
        if len == 0 {
            return Ok(Self {
                data: BagBytes::Owned(Vec::new()),
                advise: AdviseState::default(),
                file: Some(file),
                reader_id: READER_IDS.fetch_add(1, Ordering::Relaxed),
                legacy: OnceLock::new(),
                legacy_init: Mutex::new(()),
                legacy_passthrough: AtomicU64::new(0),
                legacy_passthrough_warned: Mutex::new(Default::default()),
                legacy_cap: AtomicUsize::new(LEGACY_UPGRADE_CAP_BYTES),
                legacy_deferred_hits: Mutex::new(LegacyDeferredHits::default()),
                #[cfg(any(test, feature = "test-helpers"))]
                legacy_publish_gate: Mutex::new(None),
                #[cfg(any(test, feature = "test-helpers"))]
                legacy_scan_gate: Mutex::new(None),
                #[cfg(any(test, feature = "test-helpers"))]
                legacy_hit_gate: Mutex::new(None),
                hash_remap: OnceLock::new(),
                hash_remap_misses: AtomicU64::new(0),
                hash_remap_latches: Mutex::new(Default::default()),
                decompressed_chunks: OnceLock::new(),
                max_decompressed_chunk_bytes: AtomicUsize::new(MAX_DECOMPRESSED_CHUNK_BYTES),
                max_decompressed_bag_bytes: AtomicUsize::new(MAX_DECOMPRESSED_BAG_BYTES),
            });
        }
        // SAFETY: the only sound-usage requirement `memmap2` places on a
        // read-only `Mmap` is that the underlying file is not concurrently
        // mutated (the torn-file hazard documented on the type). Replay reads
        // finalized, quiescent bags; concurrent writers are out of contract.
        let mmap = unsafe { memmap2::Mmap::map(&file)? };
        Self::advise_sequential(&mmap);
        Ok(Self {
            data: BagBytes::Mapped(mmap),
            advise: AdviseState::default(),
            file: Some(file),
            reader_id: READER_IDS.fetch_add(1, Ordering::Relaxed),
            legacy: OnceLock::new(),
            legacy_init: Mutex::new(()),
            legacy_passthrough: AtomicU64::new(0),
            legacy_passthrough_warned: Mutex::new(Default::default()),
            legacy_cap: AtomicUsize::new(LEGACY_UPGRADE_CAP_BYTES),
            legacy_deferred_hits: Mutex::new(LegacyDeferredHits::default()),
            #[cfg(any(test, feature = "test-helpers"))]
            legacy_publish_gate: Mutex::new(None),
            #[cfg(any(test, feature = "test-helpers"))]
            legacy_scan_gate: Mutex::new(None),
            #[cfg(any(test, feature = "test-helpers"))]
            legacy_hit_gate: Mutex::new(None),
            hash_remap: OnceLock::new(),
            hash_remap_misses: AtomicU64::new(0),
            hash_remap_latches: Mutex::new(Default::default()),
            decompressed_chunks: OnceLock::new(),
            max_decompressed_chunk_bytes: AtomicUsize::new(MAX_DECOMPRESSED_CHUNK_BYTES),
            max_decompressed_bag_bytes: AtomicUsize::new(MAX_DECOMPRESSED_BAG_BYTES),
        })
    }

    /// The handle this reader's bytes were mapped from, if it has one.
    ///
    /// The point is COHERENCE, not access: a fact read through this handle
    /// describes the same inode the bag's bytes came from, which re-opening the
    /// path does not guarantee.
    pub fn file(&self) -> Option<&std::fs::File> {
        self.file.as_ref()
    }

    /// Construct over already-loaded bytes.
    pub fn from_bytes(data: Vec<u8>) -> Self {
        Self {
            data: BagBytes::Owned(data),
            advise: AdviseState::default(),
            file: None,
            reader_id: READER_IDS.fetch_add(1, Ordering::Relaxed),
            legacy: OnceLock::new(),
            legacy_init: Mutex::new(()),
            legacy_passthrough: AtomicU64::new(0),
            legacy_passthrough_warned: Mutex::new(Default::default()),
            legacy_cap: AtomicUsize::new(LEGACY_UPGRADE_CAP_BYTES),
            legacy_deferred_hits: Mutex::new(LegacyDeferredHits::default()),
            #[cfg(any(test, feature = "test-helpers"))]
            legacy_publish_gate: Mutex::new(None),
            #[cfg(any(test, feature = "test-helpers"))]
            legacy_scan_gate: Mutex::new(None),
            #[cfg(any(test, feature = "test-helpers"))]
            legacy_hit_gate: Mutex::new(None),
            hash_remap: OnceLock::new(),
            hash_remap_misses: AtomicU64::new(0),
            hash_remap_latches: Mutex::new(Default::default()),
            decompressed_chunks: OnceLock::new(),
            max_decompressed_chunk_bytes: AtomicUsize::new(MAX_DECOMPRESSED_CHUNK_BYTES),
            max_decompressed_bag_bytes: AtomicUsize::new(MAX_DECOMPRESSED_BAG_BYTES),
        }
    }

    /// Hint the whole map for front-to-back streaming (Unix). Advisory — a
    /// failure is debug-logged, never fatal. No-op for a zero-length map or a
    /// non-Unix host.
    #[cfg(unix)]
    fn advise_sequential(mmap: &memmap2::Mmap) {
        let len = mmap.len();
        if len == 0 {
            return;
        }
        // SAFETY: `madvise` reads no memory it is passed; the ptr+len describe
        // this live read-only mapping. `MADV_SEQUENTIAL` cannot mutate a byte.
        let ret = unsafe {
            libc::madvise(
                mmap.as_ptr() as *mut libc::c_void,
                len,
                libc::MADV_SEQUENTIAL,
            )
        };
        if ret != 0 {
            tracing::debug!(
                errno = std::io::Error::last_os_error().raw_os_error(),
                "madvise(MADV_SEQUENTIAL) on bag map failed (advisory — ignored)"
            );
        }
    }
    #[cfg(not(unix))]
    fn advise_sequential(_mmap: &memmap2::Mmap) {}

    /// Advise-behind: given a MONOTONIC `watermark` (the k-way min of
    /// the live replay cursors; note the DATA cursor is DE-PINNED per
    /// [`ADVISE_MAX_LAG_BYTES`], so a lagging data stream MAY still read pages
    /// below the watermark — they re-fault byte-identical, Principle #7), evict
    /// the page-aligned region behind it once the watermark has advanced a full
    /// [`ADVISE_BEHIND_BATCH_BYTES`] batch past the last eviction. Cheap per
    /// call (one atomic load + `advise_behind_region` arithmetic); the
    /// `madvise` syscall fires only per batch.
    ///
    /// Advisory + policy-only: an owned (in-memory test) bag, a disabled seam,
    /// or a non-Unix host all no-op; a `madvise` error warns ONCE then continues.
    /// PRINCIPLE #7: the map is an immutable read-only file view, so an evicted
    /// page re-faults byte-identical — the replay verdict is unaffected.
    pub fn advise_evict_behind(&self, watermark: usize) {
        let last = self.advise.last_end.load(Ordering::Relaxed);
        if let Some(call) = self.evict_region_syscall(last, watermark) {
            // Record the DECISION for the replay-loop test probe (per batch,
            // never per record; `None` in production — one uncontended lock).
            if let Ok(mut g) = self.advise.probe.lock() {
                if let Some(log) = g.as_mut() {
                    log.push(call);
                }
            }
            self.advise.last_end.store(call.end, Ordering::Relaxed);
        }
    }

    /// Per-pass advise-behind: the [`advise_evict_behind`](Self::advise_evict_behind)
    /// twin for a STANDALONE sequential full-file pass (the completeness scan,
    /// the aggregate fold, the trace/consistency validate walks — every full
    /// walk that runs BEFORE, or rarely AFTER, the replay loop). Advises behind
    /// the pass's own monotonic `watermark` using a caller-owned
    /// [`AdviseCursor`], never the replay loop's shared `AdviseState` cursor
    /// (the shared-cursor hazard — see [`AdviseCursor`]). Same primitive, same coarse
    /// batch; the ONLY difference is which cursor state advances.
    ///
    /// Advisory + policy-only + Principle #7, exactly as the loop driver.
    pub fn advise_evict_behind_scoped(&self, cursor: &mut AdviseCursor, watermark: usize) {
        if let Some(call) = self.evict_region_syscall(cursor.last_end, watermark) {
            if let Ok(mut g) = self.advise.scoped_probe.lock() {
                if let Some(log) = g.as_mut() {
                    log.push(call);
                }
            }
            cursor.last_end = call.end;
        }
    }

    /// The shared eviction CORE for both drivers: compute the page-aligned
    /// region behind `last_end` given the min-cursor `watermark`, fire the
    /// `madvise` (Unix), warn ONCE on the first error, and return the
    /// [`AdviseCall`] (so the caller records it to ITS probe + advances ITS
    /// cursor) — or `None` when no full batch has accumulated / there is no map
    /// / eviction is disabled. Defines the region math + syscall + warn-once in
    /// ONE place so the loop and per-pass drivers cannot drift.
    fn evict_region_syscall(&self, last_end: usize, watermark: usize) -> Option<AdviseCall> {
        let BagBytes::Mapped(mmap) = &self.data else {
            return None; // owned buffer — no map to evict.
        };
        if !self.advise.enabled.load(Ordering::Relaxed) {
            return None;
        }
        let (start, end) = advise_behind_region(
            last_end,
            watermark,
            mmap.len(),
            self.advise.batch.load(Ordering::Relaxed),
            page_size(),
        )?;
        #[cfg(unix)]
        {
            // SAFETY: `[start, end)` is page-aligned and strictly within the
            // live mapping (`end <= map_len`); `madvise` reads no memory it is
            // passed and cannot mutate a byte of a read-only map.
            let addr = (mmap.as_ptr() as usize + start) as *mut libc::c_void;
            let ret = unsafe { libc::madvise(addr, end - start, EVICT_ADVICE) };
            if ret != 0 && !self.advise.warned.swap(true, Ordering::Relaxed) {
                tracing::warn!(
                    errno = std::io::Error::last_os_error().raw_os_error(),
                    start,
                    len = end - start,
                    "madvise(evict-behind) on bag map failed (advisory — replay continues \
                     unaffected; this warning fires once)"
                );
            }
        }
        Some(AdviseCall {
            start,
            end,
            watermark,
        })
    }

    /// TEST SEAM: enable/disable the advise-behind eviction (default enabled).
    /// Disabling it (with `MADV_SEQUENTIAL` still set at open) lets a test prove
    /// the replay verdict is byte-identical with the eviction policy off —
    /// Principle #7. Per-reader (no process global), so parallel tests never race.
    pub fn set_advise_behind_enabled(&self, enabled: bool) {
        self.advise.enabled.store(enabled, Ordering::Relaxed);
    }

    /// TEST SEAM: start recording every advise-behind DECISION (see
    /// [`AdviseCall`]). Clears any prior log. Production never calls this, so the
    /// probe stays `None` and costs nothing.
    pub fn enable_advise_behind_probe(&self) {
        if let Ok(mut g) = self.advise.probe.lock() {
            *g = Some(Vec::new());
        }
    }

    /// TEST SEAM: take (and clear) the recorded advise-behind decisions.
    pub fn take_advise_behind_probe(&self) -> Vec<AdviseCall> {
        self.advise
            .probe
            .lock()
            .ok()
            .and_then(|mut g| g.as_mut().map(std::mem::take))
            .unwrap_or_default()
    }

    /// TEST SEAM: start recording every PER-PASS advise-behind DECISION (the
    /// [`advise_evict_behind_scoped`](Self::advise_evict_behind_scoped) driver —
    /// the pre/post-loop full-file passes). Separate from
    /// [`enable_advise_behind_probe`](Self::enable_advise_behind_probe) so a test
    /// can observe the pre-pass sweep in isolation from the replay-loop sweep.
    pub fn enable_scoped_advise_probe(&self) {
        if let Ok(mut g) = self.advise.scoped_probe.lock() {
            *g = Some(Vec::new());
        }
    }

    /// TEST SEAM: take (and clear) the recorded PER-PASS advise-behind decisions.
    pub fn take_scoped_advise_probe(&self) -> Vec<AdviseCall> {
        self.advise
            .scoped_probe
            .lock()
            .ok()
            .and_then(|mut g| g.as_mut().map(std::mem::take))
            .unwrap_or_default()
    }

    /// TEST SEAM: lower the eviction batch threshold so a SMALL bag's replay
    /// exercises real per-step eviction (production uses the coarse
    /// [`ADVISE_BEHIND_BATCH_BYTES`]). The value is aligned-down to a page by
    /// `advise_behind_region` at use, so any positive byte count is valid.
    pub fn set_advise_behind_batch_for_test(&self, batch: usize) {
        self.advise.batch.store(batch, Ordering::Relaxed);
    }

    /// The de-pin window (see [`ADVISE_MAX_LAG_BYTES`]): the max bytes
    /// the replay loop's DATA cursor may lag the user-frame walk head before
    /// eviction evicts behind `walk_head − this` instead of waiting for the
    /// lagging cursor. The replay loop reads it once per step to bound the
    /// still-buffered-but-unconsumed contribution to the k-way min watermark.
    pub fn advise_max_lag_bytes(&self) -> usize {
        self.advise.max_lag.load(Ordering::Relaxed)
    }

    /// TEST SEAM: lower the de-pin window so a SMALL bag's replay
    /// exercises the data-cursor de-pin (production uses the coarse
    /// [`ADVISE_MAX_LAG_BYTES`], which exceeds any test bag, so the de-pin is a
    /// no-op there — `walk_head − window` clamps to 0 and the consume-min wins).
    /// A tiny window makes `walk_head − window` overtake a frozen consume-min so
    /// eviction advances past a lagging topic's pinned front.
    pub fn set_advise_behind_lag_for_test(&self, max_lag: usize) {
        self.advise.max_lag.store(max_lag, Ordering::Relaxed);
    }

    /// TEST SEAM: lower the upgraded-copy limit (default
    /// [`LEGACY_UPGRADE_CAP_BYTES`]) so a test can drive the over-limit
    /// refusal of a version 1 bag without a 2 GiB fixture. Takes effect for a
    /// copy not yet built.
    pub fn set_legacy_upgrade_cap_for_test(&self, cap: usize) {
        self.legacy_cap.store(cap, Ordering::Relaxed);
    }

    /// TEST SEAM (test-helpers feature): pause the next legacy builds of
    /// this reader just before they decide how to publish their checks.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn set_legacy_publish_gate_for_test(&self, gate: std::sync::Arc<LegacyPublishGate>) {
        *self
            .legacy_publish_gate
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(gate);
    }

    /// TEST SEAM: a stream miss has been counted and is about to take the
    /// latch lock. Lets a test know the miss is recorded even if the lock is
    /// held by a paused legacy build.
    #[cfg(any(test, feature = "test-helpers"))]
    fn note_stream_miss_about_to_lock(&self) {
        let gate = self
            .legacy_publish_gate
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        if let Some(gate) = gate {
            gate.note_stream_miss();
        }
    }

    /// TEST SEAM (test-helpers feature): pause the next legacy builds of
    /// this reader after its checks are pending and before it scans frames.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn set_legacy_scan_gate_for_test(&self, gate: std::sync::Arc<LegacyPublishGate>) {
        *self
            .legacy_scan_gate
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(gate);
    }

    #[cfg(any(test, feature = "test-helpers"))]
    fn pause_before_legacy_scan(&self) {
        let gate = self
            .legacy_scan_gate
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        if let Some(gate) = gate {
            gate.pause();
        }
    }

    /// TEST SEAM (test-helpers feature): pause a stream hit after it has
    /// decided to look at the deferred set and before it locks that set.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn set_legacy_hit_gate_for_test(&self, gate: std::sync::Arc<LegacyPublishGate>) {
        *self
            .legacy_hit_gate
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner) = Some(gate);
    }

    #[cfg(any(test, feature = "test-helpers"))]
    fn pause_before_deferred_hit_insert(&self) {
        let gate = self
            .legacy_hit_gate
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        if let Some(gate) = gate {
            gate.pause();
        }
    }

    #[cfg(any(test, feature = "test-helpers"))]
    fn pause_before_legacy_publish(&self) {
        let gate = self
            .legacy_publish_gate
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .clone();
        if let Some(gate) = gate {
            gate.pause();
        }
    }

    /// TEST SEAM: lower the per-chunk Zstd decompressed byte ceiling (default
    /// [`MAX_DECOMPRESSED_CHUNK_BYTES`]) so tests can drive over-limit refusals
    /// without allocating 256 MiB.
    pub fn set_max_decompressed_chunk_bytes_for_test(&self, cap: usize) {
        self.max_decompressed_chunk_bytes
            .store(cap, Ordering::Relaxed);
    }

    /// TEST SEAM: lower the per-reader total Zstd decompressed arena ceiling
    /// (default [`MAX_DECOMPRESSED_BAG_BYTES`]).
    pub fn set_max_decompressed_bag_bytes_for_test(&self, cap: usize) {
        self.max_decompressed_bag_bytes
            .store(cap, Ordering::Relaxed);
    }

    /// TEST SEAM: the data-section end (the footer's `summary_start`) so an
    /// eviction-EFFECTIVENESS pin can bound the final advise watermark against
    /// the region the replay actually sweeps (the summary/index tail is never
    /// re-walked and legitimately stays un-advised). `None` for un-finalized
    /// or footer-less bags.
    pub fn data_section_end_for_test(&self) -> Option<usize> {
        self.finalized_data_end().ok()
    }

    /// The raw file bytes (the memory map, or the owned buffer).
    pub fn bytes(&self) -> &[u8] {
        &self.data
    }

    /// The writer library named in the MCAP header, if readable.
    pub fn header_library(&self) -> Option<String> {
        match mcap::read::LinearReader::new(self.bytes())
            .ok()?
            .next()?
            .ok()?
        {
            mcap::records::Record::Header(header) => Some(header.library),
            _ => None,
        }
    }

    /// Resolve one [`FrameSpan`] (from [`user_message_index`](Self::user_message_index))
    /// to its borrowed frame bytes: a slice into the memory map with no copy for
    /// uncompressed bags, a slice of the lazily decompressed Zstd chunk arena
    /// for Zstd-compressed chunks, or a slice of the upgraded copy for bags
    /// recorded with the version 1 wire header or an installed hash remap.
    pub fn frame(&self, span: &FrameSpan) -> &[u8] {
        let map_len = self.bytes().len();
        if span.offset < map_len || (span.len == 0 && span.offset == map_len) {
            return &self.bytes()[span.offset..span.offset + span.len];
        }
        let decomp_len = self.decompressed_chunks.get().map_or(0, |d| d.arena.len());
        let decomp_end = map_len + decomp_len;
        if span.offset < decomp_end || (span.len == 0 && span.offset == decomp_end) {
            let d = self
                .decompressed_chunks
                .get()
                .expect("decomp_len > 0 guarantees decompressed_chunks is initialized");
            let at = span.offset - map_len;
            return &d.arena[at..at + span.len];
        }
        let arena = &self
            .legacy
            .get()
            .expect("a span past the map comes from the upgraded copy, which is built first")
            .arena;
        let at = span.offset - decomp_end;
        &arena[at..at + span.len]
    }

    /// The user topics whose frames this bag recorded with the version 1 wire
    /// header, sorted. Their frames are upgraded on read by every accessor
    /// (frame walks and message streams alike); this names them so a tool can
    /// say so. Refuses a bag whose user channels state a version this build
    /// cannot read.
    pub fn legacy_wire_header_topics(&self) -> BagResult<Vec<String>> {
        let mut topics = Vec::new();
        for c in self.channels()? {
            match channel_header(&c.topic, c.descriptor.as_ref()) {
                ChannelHeader::Current => {}
                ChannelHeader::V1 => topics.push(c.topic),
                ChannelHeader::Unsupported(v) => return Err(unsupported(&c.topic, v)),
            }
        }
        topics.sort();
        topics.dedup();
        Ok(topics)
    }

    /// How many version 1 frames were served UNCHANGED because they cannot be
    /// upgraded: shorter than the 32-byte header, or declaring a `total_size`
    /// past their end or below the header size. (A frame with bytes after its
    /// declared `total_size` IS upgraded, the bytes kept after it.) Such a
    /// frame is handed on as recorded, the way a headerless frame is, rather
    /// than refused; the first on each topic logs a warning. Counted once per
    /// accessor that serves it: each message stream, and the reader's one
    /// upgraded copy.
    pub fn legacy_passthrough_count(&self) -> u64 {
        self.legacy_passthrough.load(Ordering::Relaxed)
    }

    // hot-path-alloc-ok-fn: recording read path, cold, once per passed-through frame.
    fn note_legacy_passthrough(&self, topic: &str, error: &FrameUpgradeError) {
        self.legacy_passthrough.fetch_add(1, Ordering::Relaxed);
        let first = self
            .legacy_passthrough_warned
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .insert(topic.to_string());
        if first {
            tracing::warn!(
                topic = %topic,
                error = %error,
                "a frame recorded with the version 1 wire header cannot be upgraded (it is \
                 shorter than the header or declares a size past its end), so it is served \
                 unchanged; later ones on this topic are counted only"
            );
        }
    }

    /// Own one decoded MCAP message. A user frame recorded with the version 1
    /// wire header is upgraded to the current layout; one that is not a whole
    /// version 1 frame is passed on unchanged (counted, see
    /// [`Self::legacy_passthrough_count`]); a channel at an unreadable version
    /// is refused.
    // hot-path-alloc-ok-fn: recording read path, one owned copy per message by contract.
    fn own_message(&self, m: mcap::Message<'_>) -> BagResult<BagMessage> {
        let descriptor = m
            .channel
            .schema
            .as_ref()
            .filter(|s| s.encoding == SCHEMA_ENCODING)
            .and_then(|s| SchemaDescriptor::decode(&s.data).ok());
        let data = match channel_header(&m.channel.topic, descriptor.as_ref()) {
            ChannelHeader::Current => m.data.into_owned(),
            ChannelHeader::Unsupported(v) => return Err(unsupported(&m.channel.topic, v)),
            ChannelHeader::V1 => match upgrade_v1_frame(&m.data) {
                Ok(up) => up,
                Err(
                    e @ (FrameUpgradeError::TooShort { .. }
                    | FrameUpgradeError::SizeMismatch { .. }),
                ) => {
                    self.note_legacy_passthrough(&m.channel.topic, &e);
                    m.data.into_owned()
                }
                Err(e) => {
                    return Err(BagError::LegacyUpgrade {
                        reason: format!("a frame on '{}': {e}", m.channel.topic),
                    })
                }
            },
        };
        let mut data = data;
        if let Some((recorded, current)) =
            remap_of(self.hash_remap.get(), &m.channel.topic, descriptor.as_ref())
        {
            match remap_frame_schema_hash(&mut data, recorded, current) {
                Ok(()) => self.note_hash_remap_hit(&m.channel.topic),
                Err(miss) => self.note_hash_remap_miss(&m.channel.topic, &miss),
            }
        }
        Ok(BagMessage {
            channel_id: m.channel.id,
            topic: m.channel.topic.clone(),
            sequence: m.sequence,
            log_time: m.log_time,
            publish_time: m.publish_time,
            data,
        })
    }

    /// True when the bag carries a readable footer naming its data section,
    /// the precondition every frame walk has. A cheap finalized probe: it
    /// reads the footer only and builds nothing.
    pub fn has_readable_footer(&self) -> bool {
        self.finalized_data_end().is_ok()
    }

    /// The copies of the user frames the walks serve from memory instead of
    /// the map, built on first use and held for the reader's lifetime: the
    /// upgraded frames of a version 1 bag, and the frames of a channel the
    /// installed [`HashRemap`] rewrites. One raw walk sizes the copy exactly
    /// (refused above [`LEGACY_UPGRADE_CAP_BYTES`]), a second fills it; a
    /// third, after the copy is built, checks the frames of the channels whose
    /// hash the remap keeps in place on the map. A bag with no rewritten and
    /// no kept channel (or whose channel table cannot be read; the walk that
    /// needs the copy fails on its own then) gets an empty table and pays
    /// nothing more. A bag with only kept channels copies nothing but still
    /// pays the one checking walk.
    // hot-path-alloc-ok-fn: once per reader, a version 1 or earlier-hash recording only.
    fn legacy_frames(&self) -> BagResult<&LegacyFrames> {
        if let Some(built) = self.legacy.get() {
            return Ok(built);
        }
        let _guard = self
            .legacy_init
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some(built) = self.legacy.get() {
            return Ok(built);
        }
        let mut built = LegacyFrames::default();
        // Whether `cerulion bag migrate` takes every version 1 channel: one of
        // the current recipe, or of the previous one with a hash the installed
        // remap holds.
        let mut migrate_takes_all = true;
        let chans = self.channels().unwrap_or_default();
        {
            for c in &chans {
                match channel_header(&c.topic, c.descriptor.as_ref()) {
                    ChannelHeader::Current => {}
                    ChannelHeader::V1 => {
                        built.v1.insert(c.id);
                        built.channels.insert(c.id);
                        migrate_takes_all &= c.descriptor.is_none_or(|d| {
                            d.hash_recipe == cerulion_core::trace::bag::HASH_RECIPE
                                || (d.hash_recipe == PREVIOUS_HASH_RECIPE
                                    && self
                                        .hash_remap
                                        .get()
                                        .is_some_and(|r| r.get(d.schema_hash).is_some()))
                        });
                    }
                    ChannelHeader::Unsupported(v) => return Err(unsupported(&c.topic, v)),
                }
                if let Some((recorded, current)) =
                    remap_of(self.hash_remap.get(), &c.topic, c.descriptor.as_ref())
                {
                    if recorded != current || built.v1.contains(&c.id) {
                        built.remaps.insert(c.id, (recorded, current));
                        built.channels.insert(c.id);
                    } else {
                        // Nothing to rewrite and no header to upgrade: served
                        // from the map, checked in place below.
                        built.kept.insert(c.id, recorded);
                    }
                }
            }
        }
        if built.channels.is_empty() && built.kept.is_empty() {
            let _ = self.legacy.set(built);
            return Ok(self.legacy.get().expect("legacy frames just initialized"));
        }
        let topic_by_id: BTreeMap<u16, &str> =
            chans.iter().map(|c| (c.id, c.topic.as_str())).collect();
        let topic_of = |id: u16| topic_by_id.get(&id).copied().unwrap_or("<unknown>");
        self.legacy_deferred_hits
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
            .pending = true;
        let _pending = LegacyChecksPending { reader: self };
        let prior_misses = self.hash_remap_misses.load(Ordering::Acquire) > 0;
        #[cfg(any(test, feature = "test-helpers"))]
        self.pause_before_legacy_scan();
        let mut notes = LegacyBuildNotes::new(prior_misses, &built, &topic_by_id);
        if !built.channels.is_empty() {
            let grow = WireHeader::SIZE - V1_HEADER_SIZE;
            let mut total = 0usize;
            let mut walk = self.raw_user_frames()?;
            while let Some((channel_id, span)) = walk.next_user_frame()? {
                if built.v1.contains(&channel_id) {
                    total = total.saturating_add(span.len + grow);
                } else if built.channels.contains(&channel_id) {
                    total = total.saturating_add(span.len);
                }
            }
            let cap = self.legacy_cap.load(Ordering::Relaxed);
            if total > cap {
                let reason = if built.v1.is_empty() {
                    format!(
                        "this bag was recorded with the earlier schema hash and its frames \
                         would take {total} bytes in memory with the current hash, past the \
                         {cap}-byte limit; `cerulion bag play <BAG>` without `--resim` holds \
                         none of them"
                    )
                } else if migrate_takes_all {
                    format!(
                        "this bag was recorded with the 32-byte wire header and its frames \
                         would take {total} bytes upgraded in memory, past the {cap}-byte \
                         limit; write a current copy with `cerulion bag migrate <BAG>` and use \
                         that"
                    )
                } else {
                    format!(
                        "this bag was recorded with the 32-byte wire header and its frames \
                         would take {total} bytes upgraded in memory, past the {cap}-byte \
                         limit; play it with the release that recorded it"
                    )
                };
                return Err(BagError::LegacyUpgrade { reason });
            }
            built.arena.reserve_exact(total);
            let mut walk = self.raw_user_frames()?;
            while let Some((channel_id, span)) = walk.next_user_frame()? {
                if !built.channels.contains(&channel_id) {
                    continue;
                }
                let src = self.frame(&span);
                let at = built.arena.len();
                let served = if built.v1.contains(&channel_id) {
                    built.arena.resize(at + span.len + grow, 0);
                    match upgrade_v1_frame_into(src, &mut built.arena[at..]) {
                        Ok(n) => {
                            built.arena.truncate(at + n);
                            Some(n)
                        }
                        Err(
                            e @ (FrameUpgradeError::TooShort { .. }
                            | FrameUpgradeError::SizeMismatch { .. }),
                        ) => {
                            built.arena.truncate(at);
                            notes.record_passthrough(topic_of(channel_id), e);
                            None
                        }
                        Err(e) => {
                            return Err(BagError::LegacyUpgrade {
                                reason: format!("a frame on '{}': {e}", walk.topic(channel_id)),
                            })
                        }
                    }
                } else {
                    built.arena.extend_from_slice(src);
                    Some(span.len)
                };
                let Some(n) = served else {
                    built.index.push((span.offset, LegacySlot::Unchanged));
                    continue;
                };
                if let Some(&(recorded, current)) = built.remaps.get(&channel_id) {
                    match remap_frame_schema_hash(&mut built.arena[at..at + n], recorded, current) {
                        Ok(()) => {
                            if notes.needs_hit_note() {
                                notes.record_remap_hit(topic_of(channel_id));
                            }
                        }
                        Err(miss) => notes.record_remap_miss(topic_of(channel_id), miss),
                    }
                }
                built.index.push((span.offset, LegacySlot::Upgraded(at, n)));
            }
            built.index.sort_unstable_by_key(|&(offset, _)| offset);
        }
        // The channels whose hash the remap keeps: their frames stay in the
        // map, so each is checked in place. Counts and warnings stay local
        // until every walk succeeds and `built` is stored below.
        if !built.kept.is_empty() {
            let mut walk = self.raw_user_frames()?;
            while let Some((channel_id, span)) = walk.next_user_frame()? {
                let Some(&hash) = built.kept.get(&channel_id) else {
                    continue;
                };
                if notes.is_overflowed() {
                    continue;
                }
                match check_recorded_hash(self.frame(&span), hash) {
                    Ok(()) => {
                        if notes.needs_hit_note() {
                            notes.record_remap_hit(topic_of(channel_id));
                        }
                    }
                    Err(miss) => notes.record_remap_miss(topic_of(channel_id), miss),
                }
            }
        }
        // Every walk succeeded. Publish the check counts and warnings before
        // `self.legacy.set(built)` makes the frames visible, so any thread
        // observing `self.legacy.get()` sees the committed counts. Normal bags
        // and small miss bursts publish directly from the bounded note buffer;
        // only an overflowed buffer falls back to the replay walk.
        // Decide and publish while holding the latch lock, and re-read the
        // miss count here: a message stream on another thread cannot record a
        // miss between the staleness check and the publication, so a stream
        // that recorded misses after this build started always makes the
        // build replay its checks, leading hits included.
        let mut latches = self
            .hash_remap_latches
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let stale_prior_misses =
            !prior_misses && self.hash_remap_misses.load(Ordering::Acquire) > 0;
        // TEST SEAM: pause after the locked miss-count re-read and before
        // publishing the buffered notes, so a test can record a stream miss
        // in that window.
        #[cfg(any(test, feature = "test-helpers"))]
        self.pause_before_legacy_publish();
        // A saved stream hit was read while no miss had been counted. If a
        // stream has counted a miss since then, that miss is still waiting
        // for this lock, and the saved hit must close its regime before the
        // miss is logged. If no miss has been counted, the build's own misses
        // are the next events, and applying the saved hit after them would
        // log recovery with no valid frame in between.
        let stream_miss_waiting = self.hash_remap_misses.load(Ordering::Acquire) > 0;
        if notes.is_overflowed() || stale_prior_misses {
            drop(latches);
            self.publish_legacy_build_checks(&built)?;
            // Hold the latch lock across clearing pending and dropping saved
            // hits, so a stream miss cannot apply a saved hit in between.
            // The replay already applied every frame in file order, leading
            // hits included. A stream hit saved while this build was pending
            // is that same earlier hit, so applying it now would log recovery
            // after the misses that followed it.
            let _latches = self
                .hash_remap_latches
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            let mut hits = self
                .legacy_deferred_hits
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            hits.pending = false;
            hits.topics.clear();
        } else {
            for note in notes.entries {
                match note {
                    LegacyBuildNote::Passthrough { topic, error } => {
                        self.note_legacy_passthrough(topic, &error);
                    }
                    LegacyBuildNote::RemapMiss { topic, miss } => {
                        // The locked helper does not count: the stream path
                        // counts before it takes the latch lock.
                        self.hash_remap_misses.fetch_add(1, Ordering::Release);
                        self.note_hash_remap_miss_locked(&mut latches, topic, &miss);
                    }
                    LegacyBuildNote::RemapHit { topic } => {
                        self.note_hash_remap_hit_locked(&mut latches, topic);
                    }
                }
            }
            {
                let mut hits = self
                    .legacy_deferred_hits
                    .lock()
                    .unwrap_or_else(std::sync::PoisonError::into_inner);
                hits.pending = false;
                if !stream_miss_waiting {
                    hits.topics.clear();
                }
            }
            if stream_miss_waiting {
                self.apply_deferred_hits_locked(&mut latches);
            }
            drop(latches);
        }
        let _ = self.legacy.set(built);
        Ok(self.legacy.get().expect("legacy frames just initialized"))
    }

    /// Replay the version 1 passthrough and hash-remap checks of a finished
    /// [`LegacyFrames`] build onto this reader's counters and repeat limiters:
    /// first the copied channels (version 1 and rewritten) in file order, then
    /// the kept-hash channels in file order, the order the build checked them.
    /// Reads the same mapped bytes the build read. Stores nothing per frame.
    // hot-path-alloc-ok-fn: once per reader, a version 1 or earlier-hash recording only.
    fn publish_legacy_build_checks(&self, built: &LegacyFrames) -> BagResult<()> {
        if !built.channels.is_empty() {
            let mut walk = self.raw_user_frames()?;
            while let Some((channel_id, span)) = walk.next_user_frame()? {
                if !built.channels.contains(&channel_id) {
                    continue;
                }
                let src = self.frame(&span);
                if built.v1.contains(&channel_id)
                    && matches!(built.lookup(span.offset), Some(LegacySlot::Unchanged))
                {
                    // Served unchanged by the build, so not checked against
                    // the remap. Recover why the upgrade refused it.
                    let error = if src.len() < V1_HEADER_SIZE {
                        FrameUpgradeError::TooShort { len: src.len() }
                    } else {
                        FrameUpgradeError::SizeMismatch {
                            declared: u32::from_le_bytes([src[8], src[9], src[10], src[11]]),
                            len: src.len(),
                        }
                    };
                    self.note_legacy_passthrough(walk.topic(channel_id), &error);
                    continue;
                }
                if let Some(&(recorded, _)) = built.remaps.get(&channel_id) {
                    match check_recorded_hash(src, recorded) {
                        Ok(()) => self.note_replayed_hash_remap_hit(walk.topic(channel_id)),
                        Err(miss) => self.note_hash_remap_miss(walk.topic(channel_id), &miss),
                    }
                }
            }
        }
        if !built.kept.is_empty() {
            let mut walk = self.raw_user_frames()?;
            while let Some((channel_id, span)) = walk.next_user_frame()? {
                let Some(&hash) = built.kept.get(&channel_id) else {
                    continue;
                };
                match check_recorded_hash(self.frame(&span), hash) {
                    Ok(()) => self.note_replayed_hash_remap_hit(walk.topic(channel_id)),
                    Err(miss) => self.note_hash_remap_miss(walk.topic(channel_id), &miss),
                }
            }
        }
        Ok(())
    }

    /// Serve the frames of every channel recorded with the earlier schema hash
    /// ([`PREVIOUS_HASH_RECIPE`]) with the current hash `remap` holds for it:
    /// the first 8 bytes of each frame are rewritten, on both the frame walks
    /// ([`user_frames`](Self::user_frames), [`frame`](Self::frame)) and the
    /// message streams ([`messages`](Self::messages)). A channel the table
    /// holds no hash for, a channel recorded with the current recipe and every
    /// reserved channel are served as recorded. A channel whose hash the table
    /// keeps is served as recorded too, but each of its frames is checked. A
    /// frame that does not carry its channel's recorded hash is served as
    /// recorded and counted
    /// ([`hash_remap_miss_count`](Self::hash_remap_miss_count)).
    ///
    /// The frame walks serve a channel whose hash CHANGES from the in-memory
    /// copy a version 1 bag already uses: its frames take memory for the
    /// reader's lifetime and are refused above [`LEGACY_UPGRADE_CAP_BYTES`]. A
    /// channel whose hash the table keeps has no byte to rewrite: with the
    /// current 40-byte header its frames stay in the map and are checked in
    /// place, once per reader, taking no memory and no share of that limit (a
    /// 32-byte header channel is copied for its header, kept hash or not). A
    /// caller that holds one frame at a time should rewrite it with
    /// [`remap_frame_schema_hash`] on its own copy instead and install
    /// nothing.
    ///
    /// Call it once, before the first frame walk: the copy is built on that
    /// walk and cannot change afterwards, so a later call is refused, as is a
    /// second one.
    pub fn install_hash_remap(&self, remap: HashRemap) -> BagResult<()> {
        if self.legacy.get().is_some() {
            return Err(BagError::HashRemap {
                reason: "the reader has already built its frame copy without the remap".to_string(),
            });
        }
        self.hash_remap.set(remap).map_err(|_| BagError::HashRemap {
            reason: "a remap is already installed".to_string(),
        })
    }

    /// How many frames of a remapped channel were served UNCHANGED because
    /// they did not carry the hash their channel recorded (or were shorter
    /// than the hash). Counted once per accessor that serves one: each message
    /// stream, and the reader's one copy. The first of a run of them on a topic
    /// logs a warning, and the run's end is reported once.
    pub fn hash_remap_miss_count(&self) -> u64 {
        self.hash_remap_misses.load(Ordering::Relaxed)
    }

    // hot-path-alloc-ok-fn: recording read path, cold, once per unmatched frame.
    fn note_hash_remap_miss(&self, topic: &str, miss: &HashRemapMiss) {
        // Count before taking the latch lock, so a publisher that holds the
        // lock sees every miss whose latch update is still waiting for it.
        self.hash_remap_misses.fetch_add(1, Ordering::Release);
        #[cfg(any(test, feature = "test-helpers"))]
        self.note_stream_miss_about_to_lock();
        let mut latches = self
            .hash_remap_latches
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        self.note_hash_remap_miss_locked(&mut latches, topic, miss);
        self.apply_deferred_hits_locked(&mut latches);
    }

    /// Record an already counted miss on the latch map, with the latch lock
    /// already held by the caller.
    fn note_hash_remap_miss_locked(
        &self,
        latches: &mut BTreeMap<String, FailureRegimeLatch>,
        topic: &str,
        miss: &HashRemapMiss,
    ) {
        let decision = latches.entry(topic.to_string()).or_default().on_failure();
        match decision {
            RegimeDecision::Loud => tracing::warn!(
                topic = %topic,
                error = %miss,
                "a frame does not carry the schema hash its channel recorded, so it is served \
                 as recorded; later ones on this topic are counted only"
            ),
            RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
                topic = %topic,
                error = %miss,
                total_failures = total,
                suppressed,
                "frames on this topic still do not carry the schema hash their channel \
                 recorded, so they are served as recorded"
            ),
            RegimeDecision::Suppressed { suppressed } => tracing::debug!(
                topic = %topic,
                error = %miss,
                suppressed,
                "a frame does not carry the schema hash its channel recorded"
            ),
        }
    }

    /// A hit replayed by the legacy build itself. It is applied in file order
    /// and is never queued in legacy_deferred_hits, which is only for a
    /// message stream's leading hit while that build has not published.
    fn note_replayed_hash_remap_hit(&self, topic: &str) {
        if self.hash_remap_misses.load(Ordering::Relaxed) == 0 {
            return;
        }
        let mut latches = self
            .hash_remap_latches
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        self.note_hash_remap_hit_locked(&mut latches, topic);
    }

    /// A frame of a remapped channel was rewritten: close the topic's regime,
    /// and say so once when it had hidden repeats. Costs one atomic load until
    /// a miss has happened.
    fn note_hash_remap_hit(&self, topic: &str) {
        if self.hash_remap_misses.load(Ordering::Relaxed) == 0 {
            // TEST SEAM: pause before locking the deferred-hit state.
            #[cfg(any(test, feature = "test-helpers"))]
            self.pause_before_deferred_hit_insert();
            // Remember the hit and keep reading. The stream still records its
            // later misses while the build is paused before publishing.
            // The pending check and the insert share this lock with cleanup.
            let mut hits = self
                .legacy_deferred_hits
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if hits.pending {
                hits.topics.insert(topic.to_string());
            }
            return;
        }
        let mut latches = self
            .hash_remap_latches
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        self.note_hash_remap_hit_locked(&mut latches, topic);
    }

    /// Apply hits that a stream read before any miss was counted, once the
    /// legacy build has published and this miss has been latched.
    fn apply_deferred_hits_locked(&self, latches: &mut BTreeMap<String, FailureRegimeLatch>) {
        let topics = {
            let mut hits = self
                .legacy_deferred_hits
                .lock()
                .unwrap_or_else(std::sync::PoisonError::into_inner);
            if hits.pending || hits.topics.is_empty() {
                return;
            }
            std::mem::take(&mut hits.topics)
        };
        for topic in topics {
            self.note_hash_remap_hit_locked(latches, &topic);
        }
    }

    /// Close the topic's regime, with the latch lock already held.
    fn note_hash_remap_hit_locked(
        &self,
        latches: &mut BTreeMap<String, FailureRegimeLatch>,
        topic: &str,
    ) {
        if self.hash_remap_misses.load(Ordering::Relaxed) == 0 {
            return;
        }
        let recovered = latches
            .get_mut(topic)
            .and_then(FailureRegimeLatch::on_success);
        if let Some(suppressed) = recovered {
            tracing::info!(
                topic = %topic,
                suppressed,
                "frames on this topic carry the schema hash their channel recorded again"
            );
        }
    }

    /// A user-frame walk over the MAPPED bytes only, never translated: the
    /// source the upgraded copy is built from.
    fn raw_user_frames(&self) -> BagResult<UserFrameWalk<'_>> {
        self.user_frames_as_recorded()
    }

    /// [`user_frames`](Self::user_frames) without the version 1 upgrade: every
    /// frame is served from the map exactly as recorded, so a version 1
    /// channel's frames keep their 32-byte header. Builds nothing and holds
    /// nothing, at any bag size; a caller that reads headers must check
    /// [`legacy_wire_header_topics`](Self::legacy_wire_header_topics) and read
    /// those topics' frames in the version 1 layout. This is how
    /// `cerulion bag info` reports a version 1 bag past
    /// [`LEGACY_UPGRADE_CAP_BYTES`].
    pub fn user_frames_as_recorded(&self) -> BagResult<UserFrameWalk<'_>> {
        Ok(UserFrameWalk {
            walker: self.frame_walker()?,
            total_len: self.bytes().len(),
            reader_id: self.reader_id,
            legacy: None,
            last_user_log_time: 0,
        })
    }

    /// Lazily decompress and verify all `"zstd"` chunks in the finalized data
    /// section into a single arena owned by this reader. Never called for
    /// uncompressed bags (zero heap allocation on the uncompressed path).
    // hot-path-alloc-ok-fn: once per reader, compressed bags only.
    fn decompressed_chunks(&self) -> BagResult<&DecompressedChunks> {
        if let Some(built) = self.decompressed_chunks.get() {
            return Ok(built);
        }
        let bytes = self.bytes();
        let data_end = self.finalized_data_end()?;
        let data_section = &bytes[crate::record::MAGIC.len()..data_end];
        let max_chunk = self.max_decompressed_chunk_bytes.load(Ordering::Relaxed);
        let max_bag = self.max_decompressed_bag_bytes.load(Ordering::Relaxed);

        let mut built = DecompressedChunks::default();
        let mut pos = 0usize;
        while pos + 9 <= data_section.len() {
            let opcode = data_section[pos];
            let len =
                u64::from_le_bytes(data_section[pos + 1..pos + 9].try_into().unwrap()) as usize;
            let body_start = pos + 9;
            let body_end = body_start
                .checked_add(len)
                .ok_or_else(|| BagError::Malformed {
                    reason: format!("record length {len} at offset {pos} overflows the bag"),
                })?;
            if body_end > data_section.len() {
                return Err(BagError::Malformed {
                    reason: format!(
                        "record (opcode {opcode}) at offset {pos} claims {len} body bytes but \
                         only {} remain in the data section",
                        data_section.len() - body_start
                    ),
                });
            }
            pos = body_end;
            if opcode != crate::record::op::CHUNK {
                continue;
            }
            let body = &data_section[body_start..body_end];
            if let mcap::records::Record::Chunk { header, data } = mcap::parse_record(opcode, body)?
            {
                if header.compression.is_empty() {
                    continue;
                }
                if header.compression != "zstd" {
                    return Err(BagError::Compression {
                        kind: CompressionErrorKind::Unsupported,
                        reason: format!(
                            "chunk uses unsupported compression '{}'",
                            header.compression
                        ),
                    });
                }
                let expected_len = check_zstd_chunk_size(&header, max_chunk)?;
                let new_total = built.arena.len().checked_add(expected_len).ok_or_else(|| {
                    BagError::Compression {
                        kind: CompressionErrorKind::LimitExceeded,
                        reason: format!(
                            "total decompressed chunk bytes overflow the {max_bag}-byte limit"
                        ),
                    }
                })?;
                if new_total > max_bag {
                    return Err(BagError::Compression {
                        kind: CompressionErrorKind::LimitExceeded,
                        reason: format!(
                            "total decompressed chunk bytes ({new_total}) exceed the \
                             {max_bag}-byte reader limit"
                        ),
                    });
                }
                let decompressed = decompress_zstd_chunk(&header, &data, max_chunk)?;
                let arena_start = built.arena.len();
                let arena_len = decompressed.len();
                built.arena.extend_from_slice(&decompressed);
                let abs_body_start = crate::record::MAGIC.len() + body_start;
                built
                    .by_chunk_offset
                    .insert(abs_body_start, (arena_start, arena_len));
            }
        }
        Ok(self.decompressed_chunks.get_or_init(|| built))
    }

    /// The completeness of the bag's byte stream WITHOUT collecting any payloads
    /// — the memory-lean twin of [`recover_messages`](Self::recover_messages) for
    /// the replay gate. Streams every record (each message payload is touched but
    /// never retained), so peak memory is one message, not the whole file. A torn
    /// tail or bad chunk CRC stops the scan and yields
    /// [`BagCompleteness::TornTail`]; a clean end is classified
    /// [`Finalized`](BagCompleteness::Finalized) vs
    /// [`TruncatedAtChunkBoundary`](BagCompleteness::TruncatedAtChunkBoundary) by
    /// the same epilogue fingerprint as `recover_messages`.
    pub fn completeness(&self) -> BagResult<BagCompleteness> {
        // This is a FULL front-to-back walk (chunk-CRC + torn-tail
        // scan) touching every page — one of the pre-loop passes that peaked
        // RSS at 200 GB scale under `MADV_SEQUENTIAL` alone. Drive explicit
        // advise-behind with a per-pass cursor behind the EXACT on-disk read
        // position: every byte the scan has copied out of the map (see
        // [`scan_records`](Self::scan_records)). The 256 MiB batch keeps the
        // syscall coarse.
        let mut cursor = AdviseCursor::new();
        if let Err(e) = self.scan_records(|read_to| {
            self.advise_evict_behind_scoped(&mut cursor, read_to);
        }) {
            return Ok(BagCompleteness::TornTail(e));
        }
        Ok(if self.has_finalization_epilogue() {
            BagCompleteness::Finalized
        } else {
            BagCompleteness::TruncatedAtChunkBoundary
        })
    }

    fn scan_records(&self, mut read_to: impl FnMut(usize)) -> BagResult<()> {
        use mcap::records::{Channel, Record, SchemaHeader};
        use mcap::sans_io::{LinearReadEvent, LinearReader, LinearReaderOptions};
        use std::collections::HashMap;

        fn validate_record(
            record: Record<'_>,
            schemas: &mut HashMap<u16, (SchemaHeader, Vec<u8>)>,
            channels: &mut HashMap<u16, Channel>,
        ) -> BagResult<()> {
            match record {
                Record::Schema { header, data } => {
                    if header.id == 0 {
                        return Err(mcap::McapError::InvalidSchemaId.into());
                    }
                    match schemas.get(&header.id) {
                        Some((seen, seen_data)) if *seen != header || *seen_data != *data => {
                            return Err(mcap::McapError::ConflictingSchemas(header.name).into());
                        }
                        Some(_) => {}
                        None => {
                            schemas.insert(header.id, (header, data.into_owned()));
                        }
                    }
                }
                Record::Channel(channel) => {
                    if channel.schema_id != 0 && !schemas.contains_key(&channel.schema_id) {
                        return Err(mcap::McapError::UnknownSchema(
                            channel.topic,
                            channel.schema_id,
                        )
                        .into());
                    }
                    match channels.get(&channel.id) {
                        Some(seen) if *seen != channel => {
                            return Err(mcap::McapError::ConflictingChannels(channel.topic).into());
                        }
                        Some(_) => {}
                        None => {
                            channels.insert(channel.id, channel);
                        }
                    }
                }
                Record::Message { header, .. } if !channels.contains_key(&header.channel_id) => {
                    return Err(mcap::McapError::UnknownChannel(
                        header.sequence,
                        header.channel_id,
                    )
                    .into());
                }
                _ => {}
            }
            Ok(())
        }

        fn scan_chunk_body(
            body: &[u8],
            schemas: &mut HashMap<u16, (SchemaHeader, Vec<u8>)>,
            channels: &mut HashMap<u16, Channel>,
        ) -> BagResult<()> {
            let mut pos = 0usize;
            while pos < body.len() {
                let opcode = body[pos];
                validate_chunk_inner_opcode(opcode)?;
                if pos + 9 > body.len() {
                    return Err(BagError::Malformed {
                        reason: format!(
                            "{} trailing byte(s) after the last complete record inside a chunk \
                             body",
                            body.len() - pos
                        ),
                    });
                }
                let len_u64 = u64::from_le_bytes(body[pos + 1..pos + 9].try_into().unwrap());
                let len = usize::try_from(len_u64).map_err(|_| BagError::Malformed {
                    reason: format!("record length {len_u64} inside chunk overflows"),
                })?;
                let rec_start = pos + 9;
                let rec_end = rec_start
                    .checked_add(len)
                    .ok_or_else(|| BagError::Malformed {
                        reason: format!("record length {len} inside chunk overflows"),
                    })?;
                if rec_end > body.len() {
                    return Err(BagError::Malformed {
                        reason: format!(
                            "record (opcode {opcode}) at chunk offset {pos} claims {len} bytes \
                             but only {} remain",
                            body.len() - rec_start
                        ),
                    });
                }
                pos = rec_end;
                if opcode >= 0x80 {
                    continue;
                }
                let rec = mcap::parse_record(opcode, &body[rec_start..rec_end])?;
                validate_record(rec, schemas, channels)?;
            }
            Ok(())
        }

        let bytes = self.bytes();
        let max_chunk = self.max_decompressed_chunk_bytes.load(Ordering::Relaxed);
        let max_bag = self.max_decompressed_bag_bytes.load(Ordering::Relaxed);
        let mut total_decompressed = 0usize;
        let mut reader = LinearReader::new_with_options(
            LinearReaderOptions::default()
                .with_record_length_limit(bytes.len().max(max_chunk))
                .with_skip_end_magic(true)
                .with_emit_chunks(true),
        );
        let mut fed = 0usize;
        let mut schemas: HashMap<u16, (SchemaHeader, Vec<u8>)> = HashMap::new();
        let mut channels: HashMap<u16, Channel> = HashMap::new();
        while let Some(event) = reader.next_event() {
            match event? {
                LinearReadEvent::ReadRequest(need) => {
                    // Zero bytes tells the reader it reached EOF; it then
                    // reports a torn record or ends the stream cleanly.
                    let len = need.min(bytes.len() - fed);
                    reader.insert(len).copy_from_slice(&bytes[fed..fed + len]);
                    reader.notify_read(len);
                    fed += len;
                    read_to(fed);
                }
                LinearReadEvent::Record { data, opcode } => {
                    match mcap::parse_record(opcode, data)? {
                        Record::Chunk { header, data } => {
                            if header.compression.is_empty() {
                                if data.len() as u64 != header.uncompressed_size {
                                    return Err(BagError::Malformed {
                                        reason: format!(
                                            "uncompressed chunk length {} does not match header \
                                             uncompressed_size {}",
                                            data.len(),
                                            header.uncompressed_size
                                        ),
                                    });
                                }
                                if header.uncompressed_crc != 0 {
                                    let actual = crc32fast::hash(&data);
                                    if actual != header.uncompressed_crc {
                                        return Err(BagError::Malformed {
                                            reason: format!(
                                                "chunk CRC32 mismatch: expected 0x{:08x}, \
                                                 got 0x{:08x}",
                                                header.uncompressed_crc, actual
                                            ),
                                        });
                                    }
                                }
                                scan_chunk_body(&data, &mut schemas, &mut channels)?;
                            } else if header.compression == "zstd" {
                                let expected_len = check_zstd_chunk_size(&header, max_chunk)?;
                                let new_total = total_decompressed
                                    .checked_add(expected_len)
                                    .ok_or_else(|| BagError::Compression {
                                        kind: CompressionErrorKind::LimitExceeded,
                                        reason: format!(
                                            "total decompressed chunk bytes overflow the \
                                             {max_bag}-byte limit"
                                        ),
                                    })?;
                                if new_total > max_bag {
                                    return Err(BagError::Compression {
                                        kind: CompressionErrorKind::LimitExceeded,
                                        reason: format!(
                                            "total decompressed chunk bytes ({new_total}) exceed \
                                             the {max_bag}-byte reader limit"
                                        ),
                                    });
                                }
                                let decompressed =
                                    decompress_zstd_chunk(&header, &data, max_chunk)?;
                                total_decompressed = new_total;
                                scan_chunk_body(&decompressed, &mut schemas, &mut channels)?;
                            } else {
                                return Err(BagError::Compression {
                                    kind: CompressionErrorKind::Unsupported,
                                    reason: format!(
                                        "chunk uses unsupported compression '{}'",
                                        header.compression
                                    ),
                                });
                            }
                        }
                        other => validate_record(other, &mut schemas, &mut channels)?,
                    }
                }
            }
        }
        Ok(())
    }

    /// Build a per-topic index of [`FrameSpan`]s over the USER channels (the
    /// reserved `__cerulion/*` channels are excluded — the trace is decoded
    /// separately), in FILE (write) order, WITHOUT copying any payload.
    ///
    /// This is the zero-copy foundation of the replay memory bound: instead
    /// of `collect`ing every frame into an owned `Vec<u8>`, replay keeps only
    /// these 16-byte spans and resolves each frame on demand via [`frame`](Self::frame).
    ///
    /// It hand-walks the record framing (`[opcode u8][len u64 LE][body]`) over the
    /// data section `[MAGIC .. summary_start)` and recurses into each Chunk's
    /// uncompressed body, using [`mcap::parse_record`] to borrow each message's
    /// payload slice directly out of the map (the `mcap` crate's `MessageStream`
    /// deliberately COPIES uncompressed payloads to give `Message` a `'static`
    /// lifetime, so it cannot be used for a zero-copy index). Cerulion bags are
    /// never compressed (the writer's chunk `compression` is always `""`); a
    /// compressed chunk is refused loudly rather than silently mis-indexed.
    ///
    /// Requires a finalized bag (a readable footer with a non-zero
    /// `summary_start`); call the completeness gate first.
    pub fn user_message_index(&self) -> BagResult<IndexMap<String, Vec<FrameSpan>>> {
        let mut walk = self.user_frames()?;
        let mut by_topic: IndexMap<String, Vec<FrameSpan>> = IndexMap::new();
        while let Some((channel_id, span)) = walk.next_user_frame()? {
            let topic = walk.topic(channel_id);
            by_topic.entry(topic.to_string()).or_default().push(span);
        }
        Ok(by_topic)
    }

    /// Stream the USER-channel frames (reserved `__cerulion/*` excluded) as
    /// validated [`FrameSpan`]s in FILE order, WITHOUT building any index — the
    /// memory-scaler frame source. The retained
    /// [`user_message_index`](Self::user_message_index) costs ~16 B/frame, which
    /// a 300 GB-scale bag turns into gigabytes; a streaming consumer holds only
    /// its own bounded look-ahead instead.
    ///
    /// Each call starts a FRESH walk of the data section — sequential re-walks
    /// are the intended pattern. Requires a finalized bag (a readable, in-range
    /// footer `summary_start`), same as
    /// [`user_message_index`](Self::user_message_index).
    pub fn user_frames(&self) -> BagResult<UserFrameWalk<'_>> {
        let bytes = self.bytes();
        let walker = self.frame_walker()?;
        let legacy = Some(self.legacy_frames()?).filter(|l| !l.channels.is_empty());
        Ok(UserFrameWalk {
            walker,
            total_len: bytes.len(),
            reader_id: self.reader_id,
            legacy,
            last_user_log_time: 0,
        })
    }

    /// Continue a user-frame walk from a [`WalkPosition`] that
    /// [`UserFrameWalk::into_position`] saved on THIS bag: the streaming
    /// source for a consumer that cannot hold the walk's borrow across yields
    /// (a Python iterator over a shared reader) and must neither re-walk from
    /// the start nor retain a span index. The resumed walk yields exactly the
    /// frames the saved walk would have yielded next, at the same frontier.
    ///
    /// A position belongs to the reader that produced it: one from any other
    /// reader, even of a byte-identical file, is refused with
    /// [`BagError::ForeignWalkPosition`] before anything is sliced, so no
    /// content comparison is needed and no other file's bytes can ever be
    /// served under a saved channel table. The section bounds are still
    /// checked against this bag's data section.
    pub fn resume_user_frames(&self, position: WalkPosition) -> BagResult<UserFrameWalk<'_>> {
        let bytes = self.bytes();
        if position.reader_id != self.reader_id {
            return Err(BagError::ForeignWalkPosition {
                saved: position.reader_id,
                this: self.reader_id,
            });
        }
        let data_end = self.finalized_data_end()?;
        let mut stack = Vec::with_capacity(position.sections.len());
        for section in position.sections {
            match section.source {
                SectionPositionSource::Mapped => {
                    let in_range = section.start >= crate::record::MAGIC.len()
                        && section.start.saturating_add(section.len) <= data_end
                        && section.pos <= section.len;
                    if !in_range {
                        return Err(BagError::Malformed {
                            reason: format!(
                                "walk position ({} at {}..{}, read to {}) does not fit this bag's \
                                 {data_end}-byte data section",
                                section.name,
                                section.start,
                                section.start.saturating_add(section.len),
                                section.pos
                            ),
                        });
                    }
                    stack.push(WalkSection {
                        buf: &bytes[section.start..section.start + section.len],
                        pos: section.pos,
                        name: section.name,
                        source: SectionSource::Mapped {
                            file_start: section.start,
                        },
                    });
                }
                SectionPositionSource::Decompressed { chunk_file_end } => {
                    let decomp = self.decompressed_chunks()?;
                    let in_range = section.start.saturating_add(section.len) <= decomp.arena.len()
                        && section.pos <= section.len
                        && chunk_file_end <= data_end;
                    if !in_range {
                        return Err(BagError::Malformed {
                            reason: format!(
                                "decompressed walk position ({} at {}..{}, read to {}) does not \
                                 fit this bag's {}-byte decompressed arena",
                                section.name,
                                section.start,
                                section.start.saturating_add(section.len),
                                section.pos,
                                decomp.arena.len()
                            ),
                        });
                    }
                    stack.push(WalkSection {
                        buf: &decomp.arena[section.start..section.start + section.len],
                        pos: section.pos,
                        name: section.name,
                        source: SectionSource::Decompressed {
                            chunk_file_end,
                            arena_offset: section.start,
                        },
                    });
                }
            }
        }
        let legacy = Some(self.legacy_frames()?).filter(|l| !l.channels.is_empty());
        Ok(UserFrameWalk {
            walker: FrameWalker {
                reader: self,
                stack,
                channel_topics: position.channel_topics,
                map_base: bytes.as_ptr() as usize,
                map_len: bytes.len(),
                end_offset: data_end,
                last_log_time: 0,
            },
            total_len: bytes.len(),
            reader_id: self.reader_id,
            legacy,
            last_user_log_time: 0,
        })
    }

    /// Per-channel message counts from the summary's Statistics record, keyed by
    /// channel id (reserved `__cerulion/*` channels included): the metadata
    /// answer to "how many messages does each channel hold" that costs a footer
    /// read, not a data-section walk. `None` when the bag carries no Statistics
    /// (a foreign writer may omit the optional record; `BagWriter` always emits
    /// it), so a caller falls back to counting a [`user_frames`](Self::user_frames) walk.
    pub fn channel_message_counts(&self) -> BagResult<Option<BTreeMap<u16, u64>>> {
        Ok(mcap::Summary::read(&self.data)?
            .and_then(|summary| summary.stats)
            .map(|stats| stats.channel_message_counts))
    }

    /// Inspect the summary's chunk indexes (or top-level chunk headers in the
    /// data section when chunk indexes are omitted) to detect the chunk
    /// compression used by this bag. Returns [`ChunkCompression::zstd_default`]
    /// if any chunk uses `"zstd"`, otherwise [`ChunkCompression::None`].
    pub fn detected_chunk_compression(&self) -> BagResult<ChunkCompression> {
        if let Some(summary) = mcap::Summary::read(&self.data)? {
            if !summary.chunk_indexes.is_empty() {
                if summary
                    .chunk_indexes
                    .iter()
                    .any(|ci| ci.compression == "zstd")
                {
                    return Ok(ChunkCompression::zstd_default());
                }
                return Ok(ChunkCompression::None);
            }
        }
        let Ok(data_end) = self.finalized_data_end() else {
            return Ok(ChunkCompression::None);
        };
        let section = &self.bytes()[crate::record::MAGIC.len()..data_end];
        let mut pos = 0usize;
        while pos + 9 <= section.len() {
            let opcode = section[pos];
            let len = u64::from_le_bytes(section[pos + 1..pos + 9].try_into().unwrap()) as usize;
            let body_start = pos + 9;
            let body_end = body_start
                .checked_add(len)
                .ok_or_else(|| BagError::Malformed {
                    reason: format!("record length {len} at offset {pos} overflows the bag"),
                })?;
            if body_end > section.len() {
                return Err(BagError::Malformed {
                    reason: format!(
                        "record (opcode {opcode}) at offset {pos} claims {len} body bytes but \
                         only {} remain in the data section",
                        section.len() - body_start
                    ),
                });
            }
            pos = body_end;
            if opcode != crate::record::op::CHUNK {
                continue;
            }
            if let mcap::records::Record::Chunk { header, .. } =
                mcap::parse_record(opcode, &section[body_start..body_end])?
            {
                if header.compression == "zstd" {
                    return Ok(ChunkCompression::zstd_default());
                }
            }
        }
        Ok(ChunkCompression::None)
    }

    /// A fresh [`FrameWalker`] over this bag's finalized data section (the
    /// region `[MAGIC .. summary_start)`). Each caller gets its OWN walk —
    /// multiple sequential re-walks of the map are the intended pattern (the
    /// walk touches only record framing; the map is page-cache-hot on a repeat
    /// walk).
    fn frame_walker(&self) -> BagResult<FrameWalker<'_>> {
        let bytes = self.bytes();
        let data_end = self.finalized_data_end()?;
        // The data section starts right after the leading 8-byte magic. The map
        // base anchors the walk's ABSOLUTE file offsets (the advise-behind watermark).
        Ok(FrameWalker::new(
            self,
            &bytes[crate::record::MAGIC.len()..data_end],
            bytes.as_ptr() as usize,
            bytes.len(),
        ))
    }

    /// The end of the data section (the footer's `summary_start`) for a FINALIZED
    /// bag, with the range guard [`user_message_index`](Self::user_message_index)
    /// and [`scheduler_trace`](Self::scheduler_trace) both need before they slice
    /// `[MAGIC .. data_end)`.
    ///
    /// A finalized bag always carries a summary; this guards a zeroed/undersized/
    /// oversized `summary_start` rather than trusting it blindly. The lower bound
    /// is the leading 8-byte magic (the data section starts right after it): a
    /// `summary_start` corrupted into `[0, MAGIC.len())` would otherwise panic the
    /// downstream `bytes[MAGIC.len()..data_end]` slice — the finalization gate
    /// validates only the footer FINGERPRINT (frame + magics), never the
    /// `summary_start` VALUE, so this is the first place that value is trusted.
    fn finalized_data_end(&self) -> BagResult<usize> {
        let bytes = self.bytes();
        let footer = mcap::read::footer(bytes)?;
        let data_end = footer.summary_start as usize;
        if data_end < crate::record::MAGIC.len() || data_end > bytes.len() {
            return Err(BagError::Malformed {
                reason: format!(
                    "footer summary_start ({}) is out of range for a {}-byte bag — cannot \
                     read the data section without a finalized summary",
                    footer.summary_start,
                    bytes.len()
                ),
            });
        }
        Ok(data_end)
    }

    /// Decode a single message payload as a scheduler-trace record: `Ok(None)`
    /// when `topic` is not the trace channel, a hard [`BagError::Malformed`] for a
    /// wrong-length payload on it, else the decoded [`TraceRingRecord`]. Operates
    /// on a borrowed `&[u8]` so it serves BOTH the zero-copy walks
    /// ([`scheduler_trace`](Self::scheduler_trace) /
    /// [`trace_records`](Self::trace_records) — slices into the map) and the
    /// [`recover_scheduler_trace`](Self::recover_scheduler_trace) crash path (a
    /// [`BagMessage`]'s owned data). `trace_index` is the 0-based file-order
    /// index of this record WITHIN the trace channel — carried into the
    /// wrong-length error so a corrupt record is locatable.
    fn decode_trace_slice(
        topic: &str,
        data: &[u8],
        trace_index: usize,
    ) -> BagResult<Option<TraceRingRecord>> {
        if topic != SCHEDULER_TRACE_TOPIC {
            return Ok(None);
        }
        if data.len() != TRACE_RECORD_SIZE as usize {
            return Err(BagError::Malformed {
                reason: format!(
                    "channel {SCHEDULER_TRACE_TOPIC:?} message (trace record {trace_index}) \
                     payload is {} bytes, expected exactly {TRACE_RECORD_SIZE} (a \
                     TraceRingRecord)",
                    data.len()
                ),
            });
        }
        let arr: [u8; TRACE_RECORD_SIZE as usize] = data.try_into().unwrap();
        Ok(Some(TraceRingRecord::from_bytes(&arr)))
    }

    /// The channels (from the summary, or from data-section Schema and Channel
    /// declarations when the summary is absent or omits repeated channel
    /// records), each with its decoded `cerulion` descriptor.
    pub fn channels(&self) -> BagResult<Vec<BagChannel>> {
        if let Some(summary) = mcap::Summary::read(&self.data)? {
            let summary_complete = match summary.stats.as_ref() {
                Some(stats) => summary.channels.len() as u32 >= stats.channel_count,
                None => !summary.channels.is_empty(),
            };
            if summary_complete {
                let mut out: Vec<BagChannel> = Vec::with_capacity(summary.channels.len());
                for chan in summary.channels.values() {
                    out.push(Self::decode_channel(chan)?);
                }
                out.sort_by_key(|c| c.id);
                return Ok(out);
            }
            return self.scan_channels_from_data_section();
        }
        // No summary (summary_start == 0): recover channel declarations from the
        // data section, including channels with zero messages.
        self.scan_channels_from_data_section()
    }

    /// Collect all Schema and Channel declarations from the data section
    /// (both top-level and inside chunks, including channels with zero
    /// messages), enforcing bounded Zstd decompression.
    fn scan_channels_from_data_section(&self) -> BagResult<Vec<BagChannel>> {
        let mut iter = BoundedMessageIter::new(self, true, None)?;
        iter.collect_declared_channels()
    }

    /// Enumerate every top-level Attachment and Metadata record in the
    /// finalized data section in file order, without assuming that optional
    /// summary indexes are present or exhaustive.
    ///
    /// Chunk payloads are skipped in O(1) via their framing lengths without
    /// decompressing or reading chunk contents.
    pub fn data_section_attachments_and_metadata(
        &self,
    ) -> BagResult<(Vec<BagAttachment>, Vec<BagMetadata>)> {
        let data_end = self.finalized_data_end()?;
        let section = &self.bytes()[crate::record::MAGIC.len()..data_end];
        let mut attachments = Vec::new();
        let mut metadata = Vec::new();
        let mut pos = 0usize;
        while pos + 9 <= section.len() {
            let opcode = section[pos];
            let len = u64::from_le_bytes(section[pos + 1..pos + 9].try_into().unwrap()) as usize;
            let body_start = pos + 9;
            let body_end = body_start
                .checked_add(len)
                .ok_or_else(|| BagError::Malformed {
                    reason: format!("record length {len} at offset {pos} overflows the bag"),
                })?;
            if body_end > section.len() {
                return Err(BagError::Malformed {
                    reason: format!(
                        "record (opcode {opcode}) at offset {pos} claims {len} body bytes but \
                         only {} remain in the data section",
                        section.len() - body_start
                    ),
                });
            }
            pos = body_end;
            match opcode {
                crate::record::op::ATTACHMENT => {
                    let body = &section[body_start..body_end];
                    if let mcap::records::Record::Attachment { header, data, crc } =
                        mcap::parse_record(opcode, body)?
                    {
                        if crc != 0 && body.len() >= 4 {
                            let actual = crc32fast::hash(&body[..body.len() - 4]);
                            if actual != crc {
                                return Err(BagError::Malformed {
                                    reason: format!(
                                        "attachment '{}' CRC32 mismatch: expected 0x{crc:08x}, \
                                         got 0x{actual:08x}",
                                        header.name
                                    ),
                                });
                            }
                        }
                        attachments.push(BagAttachment {
                            name: header.name,
                            media_type: header.media_type,
                            log_time: header.log_time,
                            create_time: header.create_time,
                            data: data.into_owned(),
                        });
                    }
                }
                crate::record::op::METADATA => {
                    if let mcap::records::Record::Metadata(m) =
                        mcap::parse_record(opcode, &section[body_start..body_end])?
                    {
                        metadata.push(BagMetadata {
                            name: m.name,
                            metadata: m.metadata,
                        });
                    }
                }
                _ => {}
            }
        }
        if pos != section.len() {
            return Err(BagError::Malformed {
                reason: format!(
                    "{} byte(s) of residue after the last complete record in the data section",
                    section.len() - pos
                ),
            });
        }
        Ok((attachments, metadata))
    }

    fn decode_channel(chan: &mcap::Channel<'_>) -> BagResult<BagChannel> {
        let (schema_name, schema_encoding, descriptor) = match &chan.schema {
            Some(s) => {
                let descriptor = if s.encoding == SCHEMA_ENCODING {
                    Some(SchemaDescriptor::decode(&s.data)?)
                } else {
                    None
                };
                (s.name.clone(), s.encoding.clone(), descriptor)
            }
            None => (String::new(), String::new(), None),
        };
        Ok(BagChannel {
            id: chan.id,
            topic: chan.topic.clone(),
            schema_name,
            schema_encoding,
            message_encoding: chan.message_encoding.clone(),
            descriptor,
            provisioning: crate::ChannelProvisioning::from_metadata(chan.metadata.iter()),
        })
    }

    /// Iterate every message in FILE order — i.e. the order they were written
    /// (the writer emits messages in `write_message` call order; the `mcap`
    /// crate's `MessageStream` does not sort). Log-time monotonicity is the
    /// RECORDER's responsibility: Cerulion's recorder writes in arrival order,
    /// which is the determinism contract, so file order == arrival order.
    /// Fails hard on the first read error (use
    /// [`recover_messages`](Self::recover_messages) for a possibly-truncated
    /// bag).
    pub fn messages(&self) -> BagResult<impl Iterator<Item = BagResult<BagMessage>> + '_> {
        BoundedMessageIter::new(self, false, None)
    }

    /// STREAM the messages on ONE topic out of a possibly-truncated bag,
    /// copying ONLY the payloads that match.
    ///
    /// [`recover_messages`](Self::recover_messages) collects EVERY message into
    /// a `Vec<BagMessage>`, and `BagMessage` owns its payload
    /// (`m.data.into_owned()`), so a caller that wants one reserved channel out
    /// of a multi-gigabyte recording pays for the whole bag in resident memory
    /// before it can filter. That is what this exists to avoid: the topic test
    /// runs against the borrowed message BEFORE the `BagMessage` conversion, so
    /// a non-matching payload is never copied at all, and Zstd chunks are
    /// decompressed one at a time under the reader's bounded memory limits.
    ///
    /// Same recovery semantics as `recover_messages` (ignoring missing trailing
    /// magic so a crash-truncated tail is readable rather than fatal). The
    /// DIFFERENCE is who classifies the ending: this yields the mid-stream read
    /// error as an `Err` ITEM and stops there, leaving the caller to decide
    /// what a torn tail means for it, because a streaming reader cannot both
    /// return a summary verdict and stay lazy. A caller that needs
    /// [`BagCompleteness`] should use `recover_messages`.
    pub fn recover_messages_on_topic<'a>(
        &'a self,
        topic: &'a str,
    ) -> BagResult<impl Iterator<Item = BagResult<BagMessage>> + 'a> {
        BoundedMessageIter::new(self, true, Some(topic))
    }

    /// All complete messages from a possibly-truncated bag, plus how the bag
    /// ENDED ([`BagCompleteness`]). Complete messages before a torn tail or a
    /// bad chunk CRC are recovered; the corruption is REPORTED via
    /// [`BagCompleteness::TornTail`] (never silently swallowed), and a clean
    /// stream end is further classified as
    /// [`Finalized`](BagCompleteness::Finalized) vs
    /// [`TruncatedAtChunkBoundary`](BagCompleteness::TruncatedAtChunkBoundary)
    /// by fingerprinting the finalization epilogue. This is the crash-recovery
    /// path.
    pub fn recover_messages(&self) -> BagResult<(Vec<BagMessage>, BagCompleteness)> {
        let stream = BoundedMessageIter::new(self, true, None)?;
        let mut out = Vec::new();
        for item in stream {
            match item {
                Ok(m) => out.push(m),
                Err(e) => {
                    return Ok((out, BagCompleteness::TornTail(e)));
                }
            }
        }
        let completeness = if self.has_finalization_epilogue() {
            BagCompleteness::Finalized
        } else {
            BagCompleteness::TruncatedAtChunkBoundary
        };
        Ok((out, completeness))
    }

    /// `true` iff the file carries the finalization epilogue: both magics (the
    /// `mcap` crate's `footer()` checks them and parses the trailing footer
    /// fields) AND the Footer record's own frame (opcode `0x02`, content length
    /// 20) immediately before those fields — a fingerprint no
    /// truncated-at-a-boundary file matches.
    fn has_finalization_epilogue(&self) -> bool {
        if mcap::read::footer(&self.data).is_err() {
            return false;
        }
        // ... magic(8) | [0x02][20u64 LE] footer-frame(9) | fields(20) | magic(8)
        const TAIL: usize = 9 + 20 + 8;
        if self.data.len() < TAIL {
            return false;
        }
        let frame = &self.data[self.data.len() - TAIL..self.data.len() - TAIL + 9];
        frame[0] == 0x02 && frame[1..9] == 20u64.to_le_bytes()
    }

    /// All attachments (via the summary's attachment index).
    pub fn attachments(&self) -> BagResult<Vec<BagAttachment>> {
        let summary = match mcap::Summary::read(&self.data)? {
            Some(s) => s,
            None => return Ok(Vec::new()),
        };
        let mut out = Vec::with_capacity(summary.attachment_indexes.len());
        for index in &summary.attachment_indexes {
            let a = mcap::read::attachment(&self.data, index)?;
            out.push(BagAttachment {
                name: a.name,
                media_type: a.media_type,
                log_time: a.log_time,
                create_time: a.create_time,
                data: a.data.into_owned(),
            });
        }
        Ok(out)
    }

    /// The attachment with the given `name`, if present.
    pub fn attachment(&self, name: &str) -> BagResult<Option<BagAttachment>> {
        Ok(self.attachments()?.into_iter().find(|a| a.name == name))
    }

    /// All MCAP Metadata records (via the summary's metadata index).
    pub fn metadata(&self) -> BagResult<Vec<BagMetadata>> {
        let summary = match mcap::Summary::read(&self.data)? {
            Some(s) => s,
            None => return Ok(Vec::new()),
        };
        let mut out = Vec::with_capacity(summary.metadata_indexes.len());
        for index in &summary.metadata_indexes {
            let m = mcap::read::metadata(&self.data, index)?;
            out.push(BagMetadata {
                name: m.name,
                metadata: m.metadata,
            });
        }
        Ok(out)
    }

    /// Scan top-level Attachment records named `name_filter` directly from an
    /// unfinalized data section (e.g. after `SIGKILL`), stopping cleanly at
    /// `DATA_END`, EOF, or any torn trailing record. Chunk payloads are skipped
    /// in O(1) via their framing lengths.
    fn scan_unfinalized_attachments(&self, name_filter: &str) -> Vec<BagAttachment> {
        let bytes = self.bytes();
        if !bytes.starts_with(&crate::record::MAGIC) {
            return Vec::new();
        }
        let mut out = Vec::new();
        let mut pos = crate::record::MAGIC.len();
        while pos + 9 <= bytes.len() {
            let opcode = bytes[pos];
            let len = u64::from_le_bytes(bytes[pos + 1..pos + 9].try_into().unwrap()) as usize;
            let body_start = pos + 9;
            let Some(body_end) = body_start.checked_add(len) else {
                break;
            };
            if body_end > bytes.len() {
                break;
            }
            pos = body_end;
            if opcode == crate::record::op::DATA_END {
                break;
            }
            if opcode != crate::record::op::ATTACHMENT {
                continue;
            }
            let body = &bytes[body_start..body_end];
            let Ok(mcap::records::Record::Attachment { header, data, crc }) =
                mcap::parse_record(opcode, body)
            else {
                continue;
            };
            if header.name != name_filter {
                continue;
            }
            if crc != 0 && body.len() >= 4 {
                let actual = crc32fast::hash(&body[..body.len() - 4]);
                if actual != crc {
                    tracing::warn!(
                        attachment = name_filter,
                        expected_crc = crc,
                        actual_crc = actual,
                        "bag: skipping an attachment copy with a CRC32 mismatch in an \
                         unfinalized bag"
                    );
                    continue;
                }
            }
            out.push(BagAttachment {
                name: header.name,
                media_type: header.media_type,
                log_time: header.log_time,
                create_time: header.create_time,
                data: data.into_owned(),
            });
        }
        out
    }

    /// The bag's OWN schema provenance: the custom-type text plus the
    /// `schema_hash` -> name bindings its recorder resolved, merged across
    /// every [`SCHEMA_DOCS_ATTACHMENT`](crate::SCHEMA_DOCS_ATTACHMENT)
    /// attachment copy in file order (later copies extend earlier ones and win
    /// on key collision). A later copy that carries a type's text but not an
    /// earlier copy's hash binding for it withdraws that binding.
    ///
    /// A recorder writes an initial catalog at bag creation for types already
    /// known then, and may append a fuller copy later if a quiet topic resolves
    /// a new type mid-recording. Reading every copy ensures both early and late
    /// definitions survive, including on an unfinalized (`SIGKILL`) bag where
    /// the summary index is absent and attachments are scanned directly from
    /// the data section.
    ///
    /// WARN-NEVER-REFUSE, following the `__cerulion/recorder.json` precedent:
    /// every failure mode degrades gracefully rather than refusing the bag,
    /// because schema provenance is ADDITIVE.
    ///
    /// - ABSENT => `None`, silent.
    /// - MALFORMED / FUTURE catalog version on one copy => `warn!` and skip
    ///   that copy so it never loses definitions held by a valid copy.
    /// - Returns `None` only if no valid non-empty copy exists.
    pub fn schema_catalog(&self) -> Option<crate::BagSchemaCatalog> {
        let indexed: BagResult<Vec<BagAttachment>> = (|| {
            let summary = match mcap::Summary::read(&self.data)? {
                Some(s) => s,
                None => return Ok(Vec::new()),
            };
            let mut indexes: Vec<&mcap::records::AttachmentIndex> = summary
                .attachment_indexes
                .iter()
                .filter(|idx| idx.name == crate::SCHEMA_DOCS_ATTACHMENT)
                .collect();
            // Preserve later-copy-wins merge order even if Summary AttachmentIndex
            // records are not stored in ascending data-section offset order.
            indexes.sort_by_key(|idx| idx.offset);
            let mut out = Vec::with_capacity(indexes.len());
            for idx in indexes {
                let a = mcap::read::attachment(&self.data, idx)?;
                out.push(BagAttachment {
                    name: a.name,
                    media_type: a.media_type,
                    log_time: a.log_time,
                    create_time: a.create_time,
                    data: a.data.into_owned(),
                });
            }
            Ok(out)
        })();
        let copies: Vec<BagAttachment> = match indexed {
            Ok(all) => all,
            Err(e) => {
                tracing::debug!(
                    error = %e,
                    "bag: attachment index unreadable while looking for the schema catalog; \
                     falling back to data-section attachment scan"
                );
                self.scan_unfinalized_attachments(crate::SCHEMA_DOCS_ATTACHMENT)
            }
        };
        if copies.is_empty() {
            return None;
        }
        let mut merged = crate::BagSchemaCatalog::empty();
        let mut any_valid = false;
        for copy in copies {
            match crate::BagSchemaCatalog::decode(&copy.data) {
                Ok(c) => {
                    any_valid = true;
                    // A copy that redefines a type without repeating its binding
                    // withdraws it: the definition no longer reproduces that hash.
                    merged.hashes.retain(|h| {
                        c.name_for_hash(h.schema_hash).is_some()
                            || !c.docs.iter().any(|d| d.qualified == h.qualified)
                    });
                    merged.merge(c);
                }
                Err(e) => {
                    tracing::warn!(
                        attachment = crate::SCHEMA_DOCS_ATTACHMENT,
                        error = %e,
                        "bag: skipping an unreadable schema-provenance attachment copy; valid \
                         copies remain usable and frames still play byte-verbatim"
                    );
                }
            }
        }
        if any_valid && !merged.is_empty() {
            Some(merged)
        } else {
            None
        }
    }

    /// Decode the `__cerulion/scheduler_trace` channel to [`TraceRingRecord`]s
    /// (every record kind, in FILE order — the record-type filtering is the replay
    /// gate's job). STRICT: requires a FINALIZED bag — a readable, in-range footer
    /// `summary_start` (a stricter precondition than a
    /// `MessageStream` walk, which never reads the footer) — and fails hard on
    /// torn/corrupt framing (use
    /// [`recover_scheduler_trace`](Self::recover_scheduler_trace) after a recorder
    /// crash). A payload whose length is not exactly [`TRACE_RECORD_SIZE`] (40) is
    /// a hard error naming the channel + the record's file-order index.
    ///
    /// Memory bound: this walks the finalized bag's data section directly
    /// (via [`trace_records`](Self::trace_records)) and decodes each trace record
    /// from its BORROWED 40-byte slice — it does NOT go through the `mcap`
    /// crate's [`MessageStream`](mcap::MessageStream), which COPIES every
    /// uncompressed payload into an owned `Vec<u8>` (via [`BagMessage`]) to give
    /// `Message` a `'static` lifetime.
    ///
    /// This MATERIALIZES the whole channel (`O(record-count)` × 40 B). The
    /// memory scaler's streaming consumers use
    /// [`trace_records`](Self::trace_records) directly instead — this collector
    /// remains for small-trace tools and tests.
    pub fn scheduler_trace(&self) -> BagResult<Vec<TraceRingRecord>> {
        self.trace_records()?.collect()
    }

    /// Stream the `__cerulion/scheduler_trace` channel decoded to
    /// [`TraceRingRecord`]s (every record kind, in FILE order), WITHOUT
    /// materializing the channel: each record decodes from its borrowed 40-byte
    /// slice into the map as the iterator advances — the memory scaler's
    /// trace source (a 300 GB-scale bag's trace channel is ~40 B × hundreds of
    /// millions of records; collecting it would dominate replay's heap).
    ///
    /// Each call starts a FRESH walk of the data section — multiple sequential
    /// re-walks are the intended pattern (the framing walk is cheap and the map
    /// is page-cache-hot on a repeat walk). Same contract as
    /// [`scheduler_trace`](Self::scheduler_trace): requires a FINALIZED bag (a
    /// readable, in-range footer `summary_start` — the footer requirement the
    /// old stock-stream path did not have), fails hard on torn/corrupt framing
    /// or a wrong-length trace payload, at the same positions in the stream.
    pub fn trace_records(&self) -> BagResult<TraceRecordIter<'_>> {
        Ok(TraceRecordIter {
            walker: self.frame_walker()?,
            trace_index: 0,
            done: false,
        })
    }

    /// The crash-tolerant twin of [`scheduler_trace`](Self::scheduler_trace)
    /// for replay tooling: decodes trace records from every COMPLETE chunk of a
    /// possibly-truncated bag and surfaces how the bag ended
    /// ([`BagCompleteness`]). The 40-byte payload check still fails hard — a
    /// wrong-sized trace record is data corruption, not truncation.
    pub fn recover_scheduler_trace(&self) -> BagResult<(Vec<TraceRingRecord>, BagCompleteness)> {
        let (msgs, completeness) = self.recover_messages()?;
        let mut out = Vec::new();
        for m in &msgs {
            // `out.len()` is the trace-channel ordinal: only trace-channel
            // messages reach the decode's push, so it counts exactly them.
            if let Some(rec) = Self::decode_trace_slice(&m.topic, &m.data, out.len())? {
                out.push(rec);
            }
        }
        Ok((out, completeness))
    }
}

// ===========================================================================
// The pull-based framing walk (the ONE walk machinery)
// ===========================================================================

/// Validate `header.uncompressed_size` against `max_chunk_bytes` before any
/// allocation happens.
fn check_zstd_chunk_size(
    header: &mcap::records::ChunkHeader,
    max_chunk_bytes: usize,
) -> BagResult<usize> {
    let expected_len =
        usize::try_from(header.uncompressed_size).map_err(|_| BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            reason: format!(
                "zstd chunk claims uncompressed_size {} bytes, exceeding platform address space",
                header.uncompressed_size
            ),
        })?;
    if expected_len > max_chunk_bytes {
        return Err(BagError::Compression {
            kind: CompressionErrorKind::LimitExceeded,
            reason: format!(
                "zstd chunk claims uncompressed_size {} bytes, exceeding the {}-byte limit",
                header.uncompressed_size, max_chunk_bytes
            ),
        });
    }
    Ok(expected_len)
}

/// Decompress one `"zstd"` chunk body with strict bounds checks and CRC-32
/// verification against `header.uncompressed_crc` (when nonzero).
fn decompress_zstd_chunk(
    header: &mcap::records::ChunkHeader,
    compressed: &[u8],
    max_chunk_bytes: usize,
) -> BagResult<Vec<u8>> {
    let expected_len = check_zstd_chunk_size(header, max_chunk_bytes)?;
    let mut out = vec![0u8; expected_len];
    let n = zstd::zstd_safe::decompress(out.as_mut_slice(), compressed).map_err(|code| {
        BagError::Compression {
            kind: CompressionErrorKind::Codec,
            reason: format!(
                "zstd chunk decompression failed (claimed uncompressed_size {}): {}",
                header.uncompressed_size,
                zstd::zstd_safe::get_error_name(code)
            ),
        }
    })?;
    if n != expected_len {
        return Err(BagError::Compression {
            kind: CompressionErrorKind::Codec,
            reason: format!(
                "zstd chunk decompressed to {n} bytes, expected {expected_len} from chunk header"
            ),
        });
    }
    if header.uncompressed_crc != 0 {
        let actual_crc = crc32fast::hash(&out);
        if actual_crc != header.uncompressed_crc {
            return Err(BagError::Malformed {
                reason: format!(
                    "zstd chunk CRC32 mismatch: expected 0x{:08x}, got 0x{:08x}",
                    header.uncompressed_crc, actual_crc
                ),
            });
        }
    }
    Ok(out)
}

/// Active chunk buffer held by [`BoundedMessageIter`] while streaming one
/// chunk's records. Uncompressed chunks borrow directly from the mapped file;
/// Zstd chunks own one bounded decompressed buffer that is dropped as soon as
/// the chunk ends.
enum ActiveChunk<'a> {
    Uncompressed {
        buf: &'a [u8],
        pos: usize,
        declared_len: Option<u64>,
    },
    Decompressed {
        buf: Vec<u8>,
        pos: usize,
    },
}

fn validate_chunk_inner_opcode(opcode: u8) -> BagResult<()> {
    if opcode == crate::record::op::CHUNK {
        return Err(BagError::Malformed {
            reason: "nested chunk inside a chunk body is invalid".to_string(),
        });
    }
    if opcode < 0x80
        && !matches!(
            opcode,
            crate::record::op::SCHEMA | crate::record::op::CHANNEL | crate::record::op::MESSAGE
        )
    {
        return Err(BagError::Malformed {
            reason: format!("record opcode 0x{opcode:02x} is not valid inside a chunk body"),
        });
    }
    Ok(())
}

/// Streaming MCAP message iterator over a [`BagReader`] that routes Zstd chunk
/// decompression through [`decompress_zstd_chunk`] and enforces both the
/// per-chunk and per-bag decompressed byte ceilings.
struct BoundedMessageIter<'a> {
    reader: &'a BagReader,
    bytes: &'a [u8],
    pos: usize,
    ignore_end_magic: bool,
    topic_filter: Option<&'a str>,
    max_chunk_bytes: usize,
    max_bag_bytes: usize,
    total_decompressed: usize,
    schemas: std::collections::HashMap<u16, std::sync::Arc<mcap::Schema<'static>>>,
    channels: std::collections::HashMap<u16, std::sync::Arc<mcap::Channel<'static>>>,
    active_chunk: Option<ActiveChunk<'a>>,
    done: bool,
}

impl<'a> BoundedMessageIter<'a> {
    fn new(
        reader: &'a BagReader,
        ignore_end_magic: bool,
        topic_filter: Option<&'a str>,
    ) -> BagResult<Self> {
        Ok(Self {
            reader,
            bytes: reader.bytes(),
            pos: 0,
            ignore_end_magic,
            topic_filter,
            max_chunk_bytes: reader.max_decompressed_chunk_bytes.load(Ordering::Relaxed),
            max_bag_bytes: reader.max_decompressed_bag_bytes.load(Ordering::Relaxed),
            total_decompressed: 0,
            schemas: std::collections::HashMap::new(),
            channels: std::collections::HashMap::new(),
            active_chunk: None,
            done: false,
        })
    }

    /// Consume the data section and return every declared channel (including
    /// channels with zero messages), sorted by channel id.
    fn collect_declared_channels(&mut self) -> BagResult<Vec<BagChannel>> {
        while self.step(true)?.is_some() {}
        let mut out = Vec::with_capacity(self.channels.len());
        for chan in self.channels.values() {
            out.push(BagReader::decode_channel(chan)?);
        }
        out.sort_by_key(|c| c.id);
        Ok(out)
    }

    fn apply_schema(
        schemas: &mut std::collections::HashMap<u16, std::sync::Arc<mcap::Schema<'static>>>,
        header: mcap::records::SchemaHeader,
        data: std::borrow::Cow<'_, [u8]>,
    ) -> BagResult<()> {
        if header.id == 0 {
            return Err(mcap::McapError::InvalidSchemaId.into());
        }
        let schema = mcap::Schema {
            id: header.id,
            name: header.name,
            encoding: header.encoding,
            data: std::borrow::Cow::Owned(data.into_owned()),
        };
        match schemas.get(&schema.id) {
            Some(seen) if **seen != schema => {
                Err(mcap::McapError::ConflictingSchemas(schema.name).into())
            }
            Some(_) => Ok(()),
            None => {
                schemas.insert(schema.id, std::sync::Arc::new(schema));
                Ok(())
            }
        }
    }

    fn apply_channel(
        schemas: &std::collections::HashMap<u16, std::sync::Arc<mcap::Schema<'static>>>,
        channels: &mut std::collections::HashMap<u16, std::sync::Arc<mcap::Channel<'static>>>,
        chan: mcap::records::Channel,
    ) -> BagResult<()> {
        let schema = if chan.schema_id == 0 {
            None
        } else {
            match schemas.get(&chan.schema_id) {
                Some(s) => Some(std::sync::Arc::clone(s)),
                None => {
                    return Err(mcap::McapError::UnknownSchema(chan.topic, chan.schema_id).into());
                }
            }
        };
        let channel = mcap::Channel {
            id: chan.id,
            topic: chan.topic,
            schema,
            message_encoding: chan.message_encoding,
            metadata: chan.metadata,
        };
        match channels.get(&channel.id) {
            Some(seen) if **seen != channel => {
                Err(mcap::McapError::ConflictingChannels(channel.topic).into())
            }
            Some(_) => Ok(()),
            None => {
                channels.insert(channel.id, std::sync::Arc::new(channel));
                Ok(())
            }
        }
    }

    fn handle_message(
        &self,
        header: mcap::records::MessageHeader,
        data: std::borrow::Cow<'_, [u8]>,
        channels_only: bool,
    ) -> BagResult<Option<BagMessage>> {
        let channel = self
            .channels
            .get(&header.channel_id)
            .cloned()
            .ok_or_else(|| {
                BagError::from(mcap::McapError::UnknownChannel(
                    header.sequence,
                    header.channel_id,
                ))
            })?;
        if channels_only {
            return Ok(None);
        }
        if let Some(filter) = self.topic_filter {
            if channel.topic != filter {
                return Ok(None);
            }
        }
        let msg = mcap::Message {
            channel,
            sequence: header.sequence,
            log_time: header.log_time,
            publish_time: header.publish_time,
            data,
        };
        self.reader.own_message(msg).map(Some)
    }

    /// Advance until the next yielded message (`Ok(Some(msg))`), clean end of
    /// stream (`Ok(None)`), or read error (`Err`). When `channels_only` is
    /// true, messages are skipped without allocating payloads and scanning
    /// stops at `DataEnd`.
    fn step(&mut self, channels_only: bool) -> BagResult<Option<BagMessage>> {
        use mcap::records::Record;
        if self.done {
            return Ok(None);
        }
        if self.pos == 0 {
            if self.bytes.len() < crate::record::MAGIC.len()
                || self.bytes[..crate::record::MAGIC.len()] != crate::record::MAGIC
            {
                self.done = true;
                return Err(mcap::McapError::BadMagic.into());
            }
            self.pos = crate::record::MAGIC.len();
        }

        loop {
            if let Some(mut chunk) = self.active_chunk.take() {
                let (buf_len, next_rec) = {
                    let (buf, pos, declared_len) = match &mut chunk {
                        ActiveChunk::Uncompressed {
                            buf,
                            pos,
                            declared_len,
                        } => (*buf, pos, *declared_len),
                        ActiveChunk::Decompressed { buf, pos } => (buf.as_slice(), pos, None),
                    };
                    if *pos == buf.len() {
                        if declared_len.is_some() {
                            self.done = true;
                            return Err(mcap::McapError::UnexpectedEof.into());
                        }
                        (buf.len(), None)
                    } else {
                        let opcode = buf[*pos];
                        if let Err(e) = validate_chunk_inner_opcode(opcode) {
                            self.done = true;
                            return Err(e);
                        }
                        if *pos + 9 > buf.len() {
                            self.done = true;
                            if declared_len
                                .is_some_and(|declared| (*pos as u64).saturating_add(9) <= declared)
                            {
                                return Err(mcap::McapError::UnexpectedEof.into());
                            }
                            return Err(BagError::Malformed {
                                reason: format!(
                                    "{} trailing byte(s) after the last complete record inside a \
                                     chunk body",
                                    buf.len() - *pos
                                ),
                            });
                        }
                        let len_u64 =
                            u64::from_le_bytes(buf[*pos + 1..*pos + 9].try_into().unwrap());
                        let len = usize::try_from(len_u64).map_err(|_| {
                            self.done = true;
                            BagError::Malformed {
                                reason: format!("record length {len_u64} inside chunk overflows"),
                            }
                        })?;
                        let rec_start = *pos + 9;
                        let rec_end = rec_start.checked_add(len).ok_or_else(|| {
                            self.done = true;
                            BagError::Malformed {
                                reason: format!("record length {len} inside chunk overflows"),
                            }
                        })?;
                        if rec_end > buf.len() {
                            self.done = true;
                            if declared_len.is_some_and(|declared| (rec_end as u64) <= declared) {
                                return Err(mcap::McapError::UnexpectedEof.into());
                            }
                            return Err(BagError::Malformed {
                                reason: format!(
                                    "record (opcode {opcode}) at chunk offset {} claims {len} \
                                     bytes but only {} remain",
                                    *pos,
                                    buf.len() - rec_start
                                ),
                            });
                        }
                        *pos = rec_end;
                        (buf.len(), Some((opcode, rec_start, rec_end)))
                    }
                };
                let _ = buf_len;
                let Some((opcode, rec_start, rec_end)) = next_rec else {
                    // Chunk finished; keep `self.active_chunk` as None so its buffer drops.
                    continue;
                };
                if opcode >= 0x80 {
                    self.active_chunk = Some(chunk);
                    continue;
                }
                let result = {
                    let buf = match &chunk {
                        ActiveChunk::Uncompressed { buf, .. } => *buf,
                        ActiveChunk::Decompressed { buf, .. } => buf.as_slice(),
                    };
                    match mcap::parse_record(opcode, &buf[rec_start..rec_end]) {
                        Ok(Record::Schema { header, data }) => {
                            Self::apply_schema(&mut self.schemas, header, data).map(|()| None)
                        }
                        Ok(Record::Channel(chan)) => {
                            Self::apply_channel(&self.schemas, &mut self.channels, chan)
                                .map(|()| None)
                        }
                        Ok(Record::Message { header, data }) => {
                            self.handle_message(header, data, channels_only)
                        }
                        Ok(_) => Ok(None),
                        Err(e) => Err(BagError::from(e)),
                    }
                };
                self.active_chunk = Some(chunk);
                match result {
                    Ok(Some(msg)) => return Ok(Some(msg)),
                    Ok(None) => continue,
                    Err(e) => {
                        self.done = true;
                        return Err(e);
                    }
                }
            }

            // Top-level record in `self.bytes`.
            if self.pos == self.bytes.len() {
                self.done = true;
                if self.ignore_end_magic {
                    return Ok(None);
                }
                return Err(mcap::McapError::BadMagic.into());
            }
            if self.pos + crate::record::MAGIC.len() == self.bytes.len()
                && self.bytes[self.pos..] == crate::record::MAGIC
            {
                self.pos = self.bytes.len();
                self.done = true;
                return Ok(None);
            }
            if self.pos + 9 > self.bytes.len() {
                self.done = true;
                return Err(mcap::McapError::UnexpectedEof.into());
            }
            let opcode = self.bytes[self.pos];
            let len_u64 =
                u64::from_le_bytes(self.bytes[self.pos + 1..self.pos + 9].try_into().unwrap());
            let len = usize::try_from(len_u64).map_err(|_| {
                self.done = true;
                BagError::Malformed {
                    reason: format!(
                        "record length {len_u64} at offset {} overflows the bag",
                        self.pos
                    ),
                }
            })?;
            let body_start = self.pos + 9;
            let body_end = body_start.checked_add(len).ok_or_else(|| {
                self.done = true;
                BagError::Malformed {
                    reason: format!(
                        "record length {len} at offset {} overflows the bag",
                        self.pos
                    ),
                }
            })?;
            if body_end > self.bytes.len() {
                if self.ignore_end_magic && opcode == crate::record::op::CHUNK {
                    let avail = &self.bytes[body_start..];
                    if avail.len() >= crate::record::CHUNK_HEADER_LEN {
                        let compression_len = u32::from_le_bytes(avail[28..32].try_into().unwrap());
                        if compression_len == 0 {
                            let uncompressed_size =
                                u64::from_le_bytes(avail[16..24].try_into().unwrap());
                            let uncompressed_crc =
                                u32::from_le_bytes(avail[24..28].try_into().unwrap());
                            let compressed_size =
                                u64::from_le_bytes(avail[32..40].try_into().unwrap());
                            if compressed_size != uncompressed_size {
                                self.done = true;
                                return Err(BagError::Malformed {
                                    reason: format!(
                                        "uncompressed chunk length {compressed_size} does not \
                                         match header uncompressed_size {uncompressed_size}"
                                    ),
                                });
                            }
                            let header_plus_body = (crate::record::CHUNK_HEADER_LEN as u64)
                                .checked_add(compressed_size);
                            if header_plus_body.is_none_or(|n| n > len_u64) {
                                self.done = true;
                                return Err(mcap::McapError::UnexpectedEoc.into());
                            }
                            let records_avail = &avail[crate::record::CHUNK_HEADER_LEN..];
                            let body_len = usize::try_from(compressed_size)
                                .map_or(records_avail.len(), |n| n.min(records_avail.len()));
                            let chunk_buf = &records_avail[..body_len];
                            if body_len as u64 == compressed_size && uncompressed_crc != 0 {
                                let actual = crc32fast::hash(chunk_buf);
                                if actual != uncompressed_crc {
                                    self.done = true;
                                    return Err(BagError::Malformed {
                                        reason: format!(
                                            "chunk CRC32 mismatch: expected 0x{:08x}, got \
                                             0x{:08x}",
                                            uncompressed_crc, actual
                                        ),
                                    });
                                }
                            }
                            self.pos = self.bytes.len();
                            self.active_chunk = Some(ActiveChunk::Uncompressed {
                                buf: chunk_buf,
                                pos: 0,
                                declared_len: Some(compressed_size),
                            });
                            continue;
                        }
                    }
                }
                self.done = true;
                return Err(mcap::McapError::UnexpectedEof.into());
            }
            self.pos = body_end;
            let body = &self.bytes[body_start..body_end];

            match mcap::parse_record(opcode, body) {
                Ok(Record::Schema { header, data }) => {
                    if let Err(e) = Self::apply_schema(&mut self.schemas, header, data) {
                        self.done = true;
                        return Err(e);
                    }
                }
                Ok(Record::Channel(chan)) => {
                    if let Err(e) = Self::apply_channel(&self.schemas, &mut self.channels, chan) {
                        self.done = true;
                        return Err(e);
                    }
                }
                Ok(Record::Message { header, data }) => {
                    match self.handle_message(header, data, channels_only) {
                        Ok(Some(msg)) => return Ok(Some(msg)),
                        Ok(None) => {}
                        Err(e) => {
                            self.done = true;
                            return Err(e);
                        }
                    }
                }
                Ok(Record::Chunk { header, data }) => {
                    if header.compression.is_empty() {
                        if data.len() as u64 != header.uncompressed_size {
                            self.done = true;
                            return Err(BagError::Malformed {
                                reason: format!(
                                    "uncompressed chunk length {} does not match header \
                                     uncompressed_size {}",
                                    data.len(),
                                    header.uncompressed_size
                                ),
                            });
                        }
                        if header.uncompressed_crc != 0 {
                            let actual = crc32fast::hash(&data);
                            if actual != header.uncompressed_crc {
                                self.done = true;
                                return Err(BagError::Malformed {
                                    reason: format!(
                                        "chunk CRC32 mismatch: expected 0x{:08x}, got 0x{:08x}",
                                        header.uncompressed_crc, actual
                                    ),
                                });
                            }
                        }
                        let chunk_buf: &'a [u8] = match data {
                            std::borrow::Cow::Borrowed(b) => b,
                            std::borrow::Cow::Owned(_) => {
                                self.done = true;
                                return Err(BagError::Malformed {
                                    reason: "uncompressed chunk body is not borrowed from the bag \
                                             map"
                                    .to_string(),
                                });
                            }
                        };
                        self.active_chunk = Some(ActiveChunk::Uncompressed {
                            buf: chunk_buf,
                            pos: 0,
                            declared_len: None,
                        });
                    } else if header.compression == "zstd" {
                        let expected_len =
                            match check_zstd_chunk_size(&header, self.max_chunk_bytes) {
                                Ok(n) => n,
                                Err(e) => {
                                    self.done = true;
                                    return Err(e);
                                }
                            };
                        let new_total = match self.total_decompressed.checked_add(expected_len) {
                            Some(n) if n <= self.max_bag_bytes => n,
                            Some(n) => {
                                self.done = true;
                                return Err(BagError::Compression {
                                    kind: CompressionErrorKind::LimitExceeded,
                                    reason: format!(
                                        "total decompressed chunk bytes ({n}) exceed the \
                                         {}-byte reader limit",
                                        self.max_bag_bytes
                                    ),
                                });
                            }
                            None => {
                                self.done = true;
                                return Err(BagError::Compression {
                                    kind: CompressionErrorKind::LimitExceeded,
                                    reason: format!(
                                        "total decompressed chunk bytes overflow the {}-byte limit",
                                        self.max_bag_bytes
                                    ),
                                });
                            }
                        };
                        let decompressed =
                            match decompress_zstd_chunk(&header, &data, self.max_chunk_bytes) {
                                Ok(buf) => buf,
                                Err(e) => {
                                    self.done = true;
                                    return Err(e);
                                }
                            };
                        self.total_decompressed = new_total;
                        self.active_chunk = Some(ActiveChunk::Decompressed {
                            buf: decompressed,
                            pos: 0,
                        });
                    } else {
                        self.done = true;
                        return Err(BagError::Compression {
                            kind: CompressionErrorKind::Unsupported,
                            reason: format!(
                                "chunk uses unsupported compression '{}'",
                                header.compression
                            ),
                        });
                    }
                }
                Ok(Record::DataEnd(_)) => {
                    if channels_only {
                        self.done = true;
                        return Ok(None);
                    }
                }
                Ok(Record::Footer(_)) => {
                    self.done = true;
                    if self.ignore_end_magic {
                        return Ok(None);
                    }
                    if self.pos + crate::record::MAGIC.len() == self.bytes.len()
                        && self.bytes[self.pos..] == crate::record::MAGIC
                    {
                        self.pos = self.bytes.len();
                        return Ok(None);
                    }
                    return Err(mcap::McapError::BadMagic.into());
                }
                Ok(_) => {}
                Err(e) => {
                    self.done = true;
                    return Err(BagError::from(e));
                }
            }
        }
    }
}

impl Iterator for BoundedMessageIter<'_> {
    type Item = BagResult<BagMessage>;

    fn next(&mut self) -> Option<Self::Item> {
        match self.step(false) {
            Ok(Some(msg)) => Some(Ok(msg)),
            Ok(None) => None,
            Err(e) => Some(Err(e)),
        }
    }
}

/// Where a [`WalkSection`]'s bytes live.
#[derive(Debug, Clone, Copy)]
enum SectionSource {
    /// Borrowed directly from the bag's memory map starting at `file_start`.
    Mapped { file_start: usize },
    /// Borrowed from [`BagReader::decompressed_chunks`] at `arena_offset`,
    /// originating from a compressed chunk ending at `chunk_file_end` in the
    /// mapped file.
    Decompressed {
        chunk_file_end: usize,
        arena_offset: usize,
    },
}

/// One in-progress section of a [`FrameWalker`] walk: a borrowed buffer (the
/// data section, an uncompressed chunk body, or a decompressed Zstd chunk
/// body), the cursor position within it, its origin, and its name for error
/// messages.
struct WalkSection<'a> {
    buf: &'a [u8],
    pos: usize,
    name: &'static str,
    source: SectionSource,
}

struct FrameWalker<'a> {
    /// Owning reader for lazy Zstd chunk decompression when a compressed chunk
    /// is encountered. Untouched for uncompressed bags.
    reader: &'a BagReader,
    /// The section stack: the data section at the bottom, the currently-walked
    /// chunk body (if any) on top.
    stack: Vec<WalkSection<'a>>,
    /// channel id -> topic, accumulated from Channel records in walk order.
    channel_topics: std::collections::HashMap<u16, String>,
    /// The map base address (`bytes.as_ptr()`), used to compute absolute file
    /// offsets for mapped chunks.
    map_base: usize,
    /// Total length of the mapped bag file (boundary between mapped spans and
    /// decompressed-chunk spans).
    map_len: usize,
    /// The absolute file offset of the data section's end.
    end_offset: usize,
    last_log_time: u64,
}

impl<'a> FrameWalker<'a> {
    fn new(reader: &'a BagReader, data_section: &'a [u8], map_base: usize, map_len: usize) -> Self {
        let start = data_section.as_ptr() as usize - map_base;
        Self {
            reader,
            stack: vec![WalkSection {
                buf: data_section,
                pos: 0,
                name: "data section",
                source: SectionSource::Mapped { file_start: start },
            }],
            channel_topics: std::collections::HashMap::new(),
            map_base,
            map_len,
            end_offset: start + data_section.len(),
            last_log_time: 0,
        }
    }

    /// The absolute bag file offset the walk has READ up to (advise-behind
    /// watermark input).
    fn file_offset(&self) -> usize {
        match self.stack.last() {
            Some(top) => match top.source {
                SectionSource::Mapped { file_start } => file_start + top.pos,
                SectionSource::Decompressed { chunk_file_end, .. } => chunk_file_end,
            },
            None => self.end_offset,
        }
    }

    /// Advance to the next MESSAGE record, returning its channel id, payload
    /// slice, and resolved [`FrameSpan`]. `Ok(None)` means the walk consumed
    /// the data section cleanly.
    fn next_message(&mut self) -> BagResult<Option<(u16, &'a [u8], FrameSpan)>> {
        use mcap::records::Record;
        loop {
            let Some(top) = self.stack.last_mut() else {
                return Ok(None); // walk complete.
            };
            let (buf, pos, section, source) = (top.buf, top.pos, top.name, top.source);
            if pos + 9 > buf.len() {
                if pos != buf.len() {
                    return Err(BagError::Malformed {
                        reason: format!(
                            "{} byte(s) of residue after the last complete record in the \
                             {section} ({} bytes total) -- too short to be a record frame; the \
                             recording is corrupt",
                            buf.len() - pos,
                            buf.len()
                        ),
                    });
                }
                self.stack.pop();
                continue;
            }
            let opcode = buf[pos];
            let len = u64::from_le_bytes(buf[pos + 1..pos + 9].try_into().unwrap()) as usize;
            let body_start = pos + 9;
            let body_end = body_start
                .checked_add(len)
                .ok_or_else(|| BagError::Malformed {
                    reason: format!("record length {len} at offset {pos} overflows the bag"),
                })?;
            if body_end > buf.len() {
                return Err(BagError::Malformed {
                    reason: format!(
                        "record (opcode {opcode}) at offset {pos} claims {len} body bytes but \
                         only {} remain in the {section}",
                        buf.len() - body_start
                    ),
                });
            }
            top.pos = body_end;
            if !matches!(
                opcode,
                crate::record::op::CHANNEL | crate::record::op::MESSAGE | crate::record::op::CHUNK
            ) {
                continue;
            }
            let body = &buf[body_start..body_end];
            match mcap::parse_record(opcode, body)? {
                Record::Channel(chan) => {
                    self.channel_topics.insert(chan.id, chan.topic.clone());
                }
                Record::Message { header, data } => {
                    if !self.channel_topics.contains_key(&header.channel_id) {
                        return Err(BagError::Malformed {
                            reason: format!(
                                "message references unknown channel id {}",
                                header.channel_id
                            ),
                        });
                    }
                    let payload: &'a [u8] = match data {
                        std::borrow::Cow::Borrowed(b) => b,
                        std::borrow::Cow::Owned(_) => {
                            return Err(BagError::Malformed {
                                reason: "message payload slice is not borrowed from the walk \
                                         section"
                                    .to_string(),
                            });
                        }
                    };
                    let payload_rel = (payload.as_ptr() as usize)
                        .checked_sub(buf.as_ptr() as usize)
                        .filter(|&o| o + payload.len() <= buf.len())
                        .ok_or_else(|| BagError::Malformed {
                            reason: "message payload slice is outside its walk section".to_string(),
                        })?;
                    let span = match source {
                        SectionSource::Mapped { file_start } => FrameSpan {
                            offset: file_start + payload_rel,
                            len: payload.len(),
                        },
                        SectionSource::Decompressed { arena_offset, .. } => FrameSpan {
                            offset: self.map_len + arena_offset + payload_rel,
                            len: payload.len(),
                        },
                    };
                    self.last_log_time = header.log_time;
                    return Ok(Some((header.channel_id, payload, span)));
                }
                Record::Chunk { header, data } => {
                    if self.stack.len() > 1 {
                        return Err(BagError::Malformed {
                            reason: "nested chunk inside a chunk body is invalid".to_string(),
                        });
                    }
                    let SectionSource::Mapped { file_start } = source else {
                        return Err(BagError::Malformed {
                            reason: "nested chunk inside a decompressed chunk body is invalid"
                                .to_string(),
                        });
                    };
                    if header.compression.is_empty() {
                        let chunk_body: &'a [u8] = match data {
                            std::borrow::Cow::Borrowed(b) => b,
                            std::borrow::Cow::Owned(_) => {
                                return Err(BagError::Malformed {
                                    reason: "uncompressed chunk body is not borrowed from the bag \
                                             map"
                                    .to_string(),
                                });
                            }
                        };
                        let chunk_file_start = (chunk_body.as_ptr() as usize)
                            .checked_sub(self.map_base)
                            .filter(|&o| o + chunk_body.len() <= self.map_len)
                            .ok_or_else(|| BagError::Malformed {
                                reason: "uncompressed chunk body is outside the mapped bag"
                                    .to_string(),
                            })?;
                        self.stack.push(WalkSection {
                            buf: chunk_body,
                            pos: 0,
                            name: "chunk body",
                            source: SectionSource::Mapped {
                                file_start: chunk_file_start,
                            },
                        });
                    } else if header.compression == "zstd" {
                        let abs_body_start = file_start + body_start;
                        let chunk_file_end = file_start + body_end;
                        let decomp = self.reader.decompressed_chunks()?;
                        let &(arena_offset, arena_len) = decomp
                            .by_chunk_offset
                            .get(&abs_body_start)
                            .ok_or_else(|| BagError::Malformed {
                                reason: format!(
                                    "zstd chunk at byte offset {abs_body_start} missing from \
                                     decompressed chunk table"
                                ),
                            })?;
                        self.stack.push(WalkSection {
                            buf: &decomp.arena[arena_offset..arena_offset + arena_len],
                            pos: 0,
                            name: "chunk body",
                            source: SectionSource::Decompressed {
                                chunk_file_end,
                                arena_offset,
                            },
                        });
                    } else {
                        return Err(BagError::Compression {
                            kind: CompressionErrorKind::Unsupported,
                            reason: format!(
                                "chunk uses unsupported compression '{}'",
                                header.compression
                            ),
                        });
                    }
                }
                _ => {}
            }
        }
    }

    /// The topic for a channel id [`next_message`](Self::next_message) yielded
    /// (which validated the mapping exists before yielding). Empty for an
    /// unknown id — unreachable for yielded ids.
    fn topic(&self, channel_id: u16) -> &str {
        self.channel_topics
            .get(&channel_id)
            .map_or("", String::as_str)
    }
}

/// Streaming walk over the USER-channel frames of a finalized bag — see
/// [`BagReader::user_frames`]. Yields each user message as a validated
/// [`FrameSpan`] (reserved `__cerulion/*` channels are skipped).
///
/// Not an [`Iterator`]: the topic of a yielded frame is resolved via
/// [`topic`](Self::topic) (the channel table lives inside the walk, so an
/// `Iterator` could not lend it alongside the item).
pub struct UserFrameWalk<'a> {
    walker: FrameWalker<'a>,
    /// The map length (span bounds boundary).
    total_len: usize,
    /// The id of the reader this walk belongs to, carried into its
    /// [`WalkPosition`].
    reader_id: u64,
    /// For a version 1 bag: where each of its user frames was upgraded to.
    legacy: Option<&'a LegacyFrames>,
    last_user_log_time: u64,
}

impl UserFrameWalk<'_> {
    /// Advance to the next USER message, returning its channel id + validated
    /// [`FrameSpan`]. `Ok(None)` = the walk consumed the data section cleanly.
    pub fn next_user_frame(&mut self) -> BagResult<Option<(u16, FrameSpan)>> {
        while let Some((channel_id, _data, span)) = self.walker.next_message()? {
            let topic = self.walker.topic(channel_id);
            if topic.starts_with(RESERVED_PREFIX) {
                continue; // reserved (trace/manifest) — decoded separately.
            }
            if let Some(legacy) = self.legacy.filter(|l| l.channels.contains(&channel_id)) {
                match legacy.lookup(span.offset) {
                    Some(LegacySlot::Upgraded(at, len)) => {
                        let decomp_len = self
                            .walker
                            .reader
                            .decompressed_chunks
                            .get()
                            .map_or(0, |d| d.arena.len());
                        self.last_user_log_time = self.walker.last_log_time;
                        return Ok(Some((
                            channel_id,
                            FrameSpan {
                                offset: self.total_len + decomp_len + at,
                                len,
                            },
                        )));
                    }
                    Some(LegacySlot::Unchanged) => {}
                    None => {
                        debug_assert!(false, "a version 1 frame missing from the upgraded copy");
                        tracing::error!(
                            topic = %self.walker.topic(channel_id),
                            offset = span.offset,
                            "a version 1 frame is missing from the upgraded copy; refusing \
                             rather than serving it in the 32-byte layout"
                        );
                        return Err(BagError::LegacyUpgrade {
                            reason: format!(
                                "a frame on '{}' at byte {} is missing from the upgraded copy",
                                self.walker.topic(channel_id),
                                span.offset
                            ),
                        });
                    }
                }
            }
            self.last_user_log_time = self.walker.last_log_time;
            return Ok(Some((channel_id, span)));
        }
        Ok(None)
    }

    /// The topic for a channel id [`next_user_frame`](Self::next_user_frame)
    /// yielded. Empty for an unknown id — unreachable for yielded ids (the
    /// underlying walk validates the mapping before yielding).
    pub fn topic(&self, channel_id: u16) -> &str {
        self.walker.topic(channel_id)
    }

    /// The MCAP `log_time` (ns) of the frame [`next_user_frame`](Self::next_user_frame)
    /// yielded last: the time the recorder stamped, which is not the wire
    /// header's `timestamp_ns`. `0` before the first frame; a skipped reserved
    /// message does not change it. A walk resumed from a [`WalkPosition`]
    /// starts again at `0` until its next frame.
    pub fn last_log_time(&self) -> u64 {
        self.last_user_log_time
    }

    /// The absolute bag offset this walk has read up to — the
    /// advise-behind watermark input (see `FrameWalker::file_offset`).
    pub fn file_frontier(&self) -> usize {
        self.walker.file_offset()
    }

    /// Save this walk's place and release its borrow of the reader, for
    /// [`BagReader::resume_user_frames`]. The channel table moves into the
    /// position (no copy), so suspending after every frame costs no more than
    /// the walk itself.
    pub fn into_position(self) -> WalkPosition {
        WalkPosition {
            reader_id: self.reader_id,
            sections: self
                .walker
                .stack
                .into_iter()
                .map(|section| match section.source {
                    SectionSource::Mapped { file_start } => SectionPosition {
                        source: SectionPositionSource::Mapped,
                        start: file_start,
                        len: section.buf.len(),
                        pos: section.pos,
                        name: section.name,
                    },
                    SectionSource::Decompressed {
                        chunk_file_end,
                        arena_offset,
                    } => SectionPosition {
                        source: SectionPositionSource::Decompressed { chunk_file_end },
                        start: arena_offset,
                        len: section.buf.len(),
                        pos: section.pos,
                        name: section.name,
                    },
                })
                .collect(),
            channel_topics: self.walker.channel_topics,
        }
    }
}

/// A suspended [`UserFrameWalk`]: the id of its reader, its section stack as
/// map or decompressed-arena offsets and the channel table it had accumulated.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WalkPosition {
    reader_id: u64,
    sections: Vec<SectionPosition>,
    channel_topics: std::collections::HashMap<u16, String>,
}

/// Origin of one suspended [`WalkSection`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SectionPositionSource {
    Mapped,
    Decompressed { chunk_file_end: usize },
}

/// One suspended [`WalkSection`]: its origin, byte range and read position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct SectionPosition {
    source: SectionPositionSource,
    start: usize,
    len: usize,
    pos: usize,
    name: &'static str,
}

/// Streaming iterator over the `__cerulion/scheduler_trace` channel — see
/// [`BagReader::trace_records`]. Yields each [`TraceRingRecord`] decoded from
/// its borrowed 40-byte slice into the map; never materializes the channel.
/// Fused on error: after yielding an `Err`, the iterator is done (the walk
/// position is no longer trustworthy).
pub struct TraceRecordIter<'a> {
    walker: FrameWalker<'a>,
    /// File-order ordinal of the NEXT trace-channel record (0-based) — names
    /// the offending record in the wrong-length error.
    trace_index: usize,
    done: bool,
}

impl TraceRecordIter<'_> {
    /// The absolute bag offset this trace walk has read up to — the
    /// advise-behind watermark input. Each yielded trace record is copied out
    /// (`TraceRingRecord::from_bytes`) at or before this offset, so nothing
    /// borrowed into the map is retained behind the frontier.
    pub fn file_frontier(&self) -> usize {
        self.walker.file_offset()
    }
}

impl Iterator for TraceRecordIter<'_> {
    type Item = BagResult<TraceRingRecord>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        loop {
            match self.walker.next_message() {
                Ok(Some((channel_id, data, _span))) => {
                    let topic = self.walker.topic(channel_id);
                    match BagReader::decode_trace_slice(topic, data, self.trace_index) {
                        Ok(Some(rec)) => {
                            self.trace_index += 1;
                            return Some(Ok(rec));
                        }
                        Ok(None) => continue, // not the trace channel.
                        Err(e) => {
                            self.done = true;
                            return Some(Err(e));
                        }
                    }
                }
                Ok(None) => {
                    self.done = true;
                    return None;
                }
                Err(e) => {
                    self.done = true;
                    return Some(Err(e));
                }
            }
        }
    }
}

// ===========================================================================
// Advise-behind — pure watermark-math oracle tests
// ===========================================================================
#[cfg(test)]
mod advise_behind_tests {
    use super::{advise_behind_region, page_size};

    const P: usize = 4096; // an ordinary 4 KiB page for the pure-math oracle.
    const B: usize = 256 * 1024 * 1024; // the production batch.

    #[test]
    fn page_size_is_a_power_of_two_and_at_least_4kib() {
        let ps = page_size();
        assert!(
            ps.is_power_of_two(),
            "page size {ps} must be a power of two"
        );
        assert!(ps >= 4096, "page size {ps} implausibly small");
        assert_eq!(page_size(), ps, "cached page size must be stable");
    }

    #[test]
    fn below_batch_threshold_never_advises() {
        // Watermark advanced, but not a full batch past last_end.
        assert_eq!(advise_behind_region(0, B - 1, usize::MAX, B, P), None);
        assert_eq!(advise_behind_region(B, 2 * B - P, usize::MAX, B, P), None);
        // Boundary CONTROL (the inclusive edge): exactly AT the batch
        // threshold the region fires — proving the two None cases above are
        // the threshold's doing, not a dead helper.
        assert_eq!(advise_behind_region(0, B, usize::MAX, B, P), Some((0, B)));
    }

    #[test]
    fn end_is_watermark_aligned_down_to_a_page_never_past_min() {
        // Watermark deep into a page → end rounds DOWN to the page base, so the
        // advised region ends strictly at-or-before the min cursor (the
        // never-advise-past-min invariant).
        let wm = B + 3 * P + 1234;
        let (start, end) = advise_behind_region(0, wm, usize::MAX, B, P).unwrap();
        assert_eq!(start, 0);
        assert_eq!(end, B + 3 * P, "end must be page-aligned DOWN");
        assert!(end % P == 0, "end must be page-aligned");
        assert!(end <= wm, "must never advise past the min cursor watermark");
    }

    #[test]
    fn region_starts_exactly_where_the_last_eviction_ended() {
        // Batch 1: [0, B). Batch 2 must begin at B (no gap, no overlap).
        let (s1, e1) = advise_behind_region(0, B + P, usize::MAX, B, P).unwrap();
        assert_eq!((s1, e1), (0, (B + P) & !(P - 1)));
        let (s2, e2) = advise_behind_region(e1, e1 + B + 7 * P, usize::MAX, B, P).unwrap();
        assert_eq!(s2, e1, "next region must start where the prior ended");
        assert!(e2 > s2 && (e2 - s2) >= B);
    }

    #[test]
    fn watermark_capped_to_map_len() {
        // A watermark past the map end (usize::MAX sentinel from an empty
        // contributor) is capped to the map length, then aligned down.
        let map_len = 10 * B + 777;
        let (start, end) = advise_behind_region(0, usize::MAX, map_len, B, P).unwrap();
        assert_eq!(start, 0);
        assert_eq!(end, map_len & !(P - 1));
        assert!(end <= map_len);
    }

    #[test]
    fn zero_and_not_started_cursors_never_advise() {
        // A cursor still at offset 0 (not started) → nothing behind it.
        assert_eq!(advise_behind_region(0, 0, usize::MAX, B, P), None);
        // Watermark below last_end (a transient min dip) → None, no rewind.
        assert_eq!(advise_behind_region(2 * B, B, usize::MAX, B, P), None);
        // Empty map.
        assert_eq!(advise_behind_region(0, B, 0, B, P), None);
    }

    #[test]
    fn monotonic_batched_sweep_covers_without_gaps_or_overlap() {
        // Simulate a min cursor climbing byte-by-batch; assert the advised
        // regions tile [0, aligned_frontier) contiguously and each is >= batch.
        let map_len = 8 * B + 5 * P + 99;
        let mut last = 0usize;
        let mut covered = 0usize;
        // The cursor advances in fine steps (a page at a time is finer than a
        // real per-record step, but exercises the batching identically).
        let mut wm = 0usize;
        while wm < map_len {
            wm = (wm + 3 * P).min(map_len);
            if let Some((start, end)) = advise_behind_region(last, wm, map_len, B, P) {
                assert_eq!(start, last, "no gap between consecutive advised regions");
                assert!(end - start >= B, "each syscall covers at least one batch");
                assert!(end <= wm, "never past the current min cursor");
                covered = end;
                last = end;
            }
        }
        // Everything but the final sub-batch tail is covered.
        assert!(
            covered >= map_len - B - P,
            "the sweep left more than a tail uncovered"
        );
        assert!(covered <= (map_len & !(P - 1)));
    }
}

#[cfg(test)]
mod log_time_tests {
    use super::BagReader;
    use crate::{BagWriter, BagWriterConfig, TopicSchema, NONDETERMINISM_TOPIC};

    fn topic(name: &str) -> TopicSchema {
        TopicSchema {
            topic: name.into(),
            schema_name: "std_msgs/UInt8".into(),
            schema_hash: 0xA,
            wire_fixed_size: 0,
        }
    }

    fn temp_bag(label: &str) -> std::path::PathBuf {
        std::env::temp_dir().join(format!(
            "cerulion_reader_log_time_{label}_{}.mcap",
            std::process::id()
        ))
    }

    #[test]
    fn walk_yields_the_recorded_log_time_across_chunks_and_resumes() {
        let path = temp_bag("chunks");
        let mut writer = BagWriter::create(
            &path,
            BagWriterConfig::default(),
            &[topic("/a"), topic("/b")],
        )
        .unwrap();
        let written = [("/a", 500u64, 7u64), ("/b", 100, 8), ("/a", 300, 9)];
        for (i, (name, log, publish)) in written.into_iter().enumerate() {
            writer
                .write_message(name, i as u32, log, publish, &[&[i as u8; 4]])
                .unwrap();
            if i == 1 {
                writer.flush_chunk().unwrap();
            }
        }
        writer.finalize().unwrap();

        let reader = BagReader::open(&path).unwrap();
        let mut walk = reader.user_frames().unwrap();
        assert_eq!(walk.last_log_time(), 0, "no frame yielded yet");
        let mut seen = Vec::new();
        while let Some((channel, _span)) = walk.next_user_frame().unwrap() {
            seen.push((walk.topic(channel).to_string(), walk.last_log_time()));
            walk = reader.resume_user_frames(walk.into_position()).unwrap();
        }
        assert_eq!(
            seen,
            vec![
                ("/a".to_string(), 500),
                ("/b".to_string(), 100),
                ("/a".to_string(), 300)
            ]
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_skipped_reserved_message_does_not_change_the_last_log_time() {
        let path = temp_bag("reserved");
        let mut writer =
            BagWriter::create(&path, BagWriterConfig::default(), &[topic("/a")]).unwrap();
        writer.write_message("/a", 0, 500, 500, &[&[1; 4]]).unwrap();
        writer
            .write_message(NONDETERMINISM_TOPIC, 1, 900, 900, &[&[2; 4]])
            .unwrap();
        writer.finalize().unwrap();

        let reader = BagReader::open(&path).unwrap();
        let mut walk = reader.user_frames().unwrap();
        assert!(walk.next_user_frame().unwrap().is_some());
        assert_eq!(walk.last_log_time(), 500);
        assert!(walk.next_user_frame().unwrap().is_none());
        assert_eq!(
            walk.last_log_time(),
            500,
            "the trailing reserved message was skipped"
        );
        std::fs::remove_file(&path).ok();
    }
    #[test]
    fn legacy_build_notes_stays_in_cap_at_limit_and_overflows_past_it() {
        use super::{
            BTreeMap, HashRemapMiss, LegacyBuildNotes, LegacyFrames, LEGACY_BUILD_NOTE_CAP,
        };
        let built = LegacyFrames::default();
        let topics = BTreeMap::new();
        let mut notes = LegacyBuildNotes::new(false, &built, &topics);
        let miss = HashRemapMiss::Different {
            expected: 1,
            found: 2,
        };
        // Consecutive hits with no open regime record nothing.
        for _ in 0..100 {
            assert!(!notes.needs_hit_note());
            notes.record_remap_hit("/a");
        }
        assert!(notes.entries.is_empty());
        assert!(!notes.is_overflowed());

        // Fill up to the exact cap: 64 misses stay in-cap.
        for _ in 0..LEGACY_BUILD_NOTE_CAP {
            notes.record_remap_miss("/a", miss);
        }
        assert!(!notes.is_overflowed());
        assert_eq!(notes.entries.len(), LEGACY_BUILD_NOTE_CAP);

        // One more note overflows and frees the buffer.
        notes.record_remap_hit("/a");
        assert!(notes.is_overflowed());
        assert!(notes.entries.is_empty());
        assert_eq!(notes.entries.capacity(), 0);
        assert!(notes.open_regimes.is_empty());
    }

    #[test]
    fn legacy_build_notes_deduplicates_consecutive_hits_and_tracks_prior_misses() {
        use super::{BTreeMap, LegacyBuildNotes, LegacyFrames};
        let mut built = LegacyFrames::default();
        built.kept.insert(1, 0xAA);
        let mut topics = BTreeMap::new();
        topics.insert(1u16, "/kept");
        let mut notes = LegacyBuildNotes::new(true, &built, &topics);
        assert!(notes.needs_hit_note());
        // First hit closes the pre-existing open regime; later hits are no-ops.
        notes.record_remap_hit("/kept");
        notes.record_remap_hit("/kept");
        notes.record_remap_hit("/kept");
        assert!(!notes.is_overflowed());
        assert_eq!(notes.entries.len(), 1);
        assert!(!notes.needs_hit_note());
    }
}
