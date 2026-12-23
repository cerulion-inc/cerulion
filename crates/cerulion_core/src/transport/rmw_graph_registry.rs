// SPDX-License-Identifier: AGPL-3.0-only
//! The cross-process rmw topic graph registry `/__cerulion/rmw_graph`.
//!
//! A process that lists its rmw endpoints holds one [`RmwGraphWriter`]. The
//! writer keeps the process's `(topic, type_name)` pairs and publishes them as
//! snapshot frames on [`RMW_GRAPH_REGISTRY_SERVICE_NAME`]. A reader in another
//! process gathers one snapshot from every live writer with
//! [`TransportManager::gather_rmw_graph`](super::TransportManager::gather_rmw_graph).
//!
//! # Writer and doorbell
//!
//! The writer sends its snapshot each time its pair set changes. A
//! background pump waits on the doorbell event service
//! [`RMW_GRAPH_DOORBELL_SERVICE_NAME`] and sends again when a reader rings
//! it, or after [`RMW_GRAPH_REPUBLISH_INTERVAL`] when no ring comes. A
//! reader rings at most once per drain pass. It rings again as soon as a pass
//! brings a frame of a writer that is not yet whole, with 1 ms between
//! passes, so a writer whose snapshot needs many sends is paced by its own
//! answers, also when a send repeats parts the reader already holds (a part
//! lost to a full queue returns when the writer's cursor wraps). With no such
//! frame it rings once every 20 ms.
//! The writer opens its ports on the first `add` or `remove`. When that open
//! fails, the pair counts are kept and the open runs again on the next `add`
//! or `remove`.
//!
//! One send carries at most [`send_budget`] parts: an even share of half a
//! reader queue among the publishers listed on the registry service. A reader
//! queue then holds two sends of every listed writer, so a send does not push
//! out the parts of an earlier one. The next send starts at the part after
//! the last one sent and wraps past the end, so a snapshot of `P` parts lands
//! whole within `P.div_ceil(send_budget(listed))` sends, even when `P` is
//! larger than [`RMW_GRAPH_QUEUE_DEPTH`]. A writer alone on the service sends
//! 64 parts a send. Each other gather that runs at the same time adds rings.
//! When more than two sends of one writer reach a reader between two of its
//! drains, that queue drops its oldest parts. The cursor has moved on by
//! then, so a later send usually carries the dropped parts again, but a
//! gather that overlaps others has no fixed bound.
//!
//! # Gather verdict
//!
//! The writers a gather must hear are the publishers that iceoryx2 lists on
//! the registry service, minus the publishers whose owner node is `Dead`, minus
//! the caller's own writer ([`required_writers`]). The gather reads the node
//! list once, when it starts, and never removes a node. It reads the publisher
//! list again on each pass. So a writer whose node dies during the gather
//! stays required while its publisher is listed, a writer that joins during
//! the gather becomes required, and a writer whose publisher leaves the list
//! during the gather (it dropped its writer, or another process removed its
//! stale ports) stops being required and its entries leave the result.
//! With no required writer it returns [`GatherCompleteness::Settled`] at once,
//! without a subscriber or a ring.
//! Otherwise it returns `Settled` as soon as each writer required at the
//! current pass delivered a complete generation, or
//! [`GatherCompleteness::Incomplete`] when its [`RmwGraphGatherWindow`] ends
//! first. The window has two bounds: `idle`, the longest the gather waits
//! with no progress, and `limit`, the longest it runs at all. Progress is a
//! frame of a writer that has not yet delivered a whole generation. A writer
//! whose snapshot needs many sends keeps the gather going while it answers,
//! and a writer that does not answer ends it after `idle`. The entries of an
//! `Incomplete` gather are still real.
//!
//! # Wire contract (frame v1)
//!
//! One frame kind: a snapshot part carrying `(topic, type_name)` pairs for one
//! generation of a writer process. All multi-byte integers are little-endian:
//!
//! ```text
//! offset  size  field
//!      0     2  magic       (0xCE, 0x52)
//!      2     1  version     (1)
//!      3     1  reserved    (0)
//!      4    16  writer_id   (u128, UniquePublisherId::value())
//!     20     4  generation  (u32)
//!     24     2  part_index  (u16, 0..part_count)
//!     26     2  part_count  (u16, >= 1)
//!     28     2  entry_count (u16)
//!     30   var  entries     (entry_count x [topic_len(u16), type_len(u16), topic, type])
//! ```
//!
//! An empty writer emits one part with `part_index = 0`, `part_count = 1`, and
//! `entry_count = 0`, so no separate presence frame kind exists.
//!
//! # Static configuration stability
//!
//! The sizing constants ([`RMW_GRAPH_MAX_WRITERS`], [`RMW_GRAPH_MAX_READERS`],
//! [`RMW_GRAPH_MAX_NODES`], [`RMW_GRAPH_QUEUE_DEPTH`], [`RMW_GRAPH_FRAME_LEN`],
//! [`RMW_GRAPH_DOORBELL_MAX_LISTENERS`], [`RMW_GRAPH_DOORBELL_MAX_NOTIFIERS`])
//! and frame v1 are fixed for [`RMW_GRAPH_REGISTRY_SERVICE_NAME`] and
//! [`RMW_GRAPH_DOORBELL_SERVICE_NAME`]. Both writers and readers open the
//! services with these constants, so an incompatible change requires new
//! service names.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use iceoryx2::node::{Node, NodeState, NodeView};
use iceoryx2::port::listener::Listener;
use iceoryx2::port::notifier::Notifier;
use iceoryx2::port::publisher::Publisher;
use iceoryx2::port::subscriber::Subscriber;
use iceoryx2::prelude::{CallbackProgression, SemanticString, ServiceName};
use iceoryx2::service::attribute::AttributeSpecifier;
use iceoryx2::service::port_factory::publish_subscribe::PortFactory;
use iceoryx2::service::port_factory::PortFactory as _;

use super::failure_regime_latch::{lock_regime_latch, FailureRegimeLatch, RegimeDecision};
use super::{CerService, TransportManager};
use crate::error::{TransportError, TransportResult};

pub use super::mirror_registry::GatherCompleteness;

/// Fixed iceoryx2 pub/sub service name for the rmw topic graph registry.
/// Carries no `/data` suffix so `TransportManager::list_topics` and
/// `cerulion_bagd` never surface it as a user topic.
pub const RMW_GRAPH_REGISTRY_SERVICE_NAME: &str = "/__cerulion/rmw_graph";

/// Fixed iceoryx2 event service name for the rmw topic graph doorbell.
/// Carries no `/data` suffix and uses a distinct service name from
/// [`RMW_GRAPH_REGISTRY_SERVICE_NAME`].
pub const RMW_GRAPH_DOORBELL_SERVICE_NAME: &str = "/__cerulion/rmw_graph/event";

/// Fixed iceoryx2 event service name for cross-process rmw graph change
/// notifications (writer -> watcher). Distinct from
/// [`RMW_GRAPH_DOORBELL_SERVICE_NAME`] (reader -> writer) so gather rings
/// never wake graph watchers, and carries no `/data` suffix.
pub const RMW_GRAPH_CHANGE_SERVICE_NAME: &str = "/__cerulion/rmw_graph/change";

/// Maximum concurrent rmw writer processes on one host (fixed for service v1).
pub const RMW_GRAPH_MAX_WRITERS: usize = 64;

/// Maximum concurrent rmw graph readers on one host (fixed for service v1).
pub const RMW_GRAPH_MAX_READERS: usize = 16;

/// Per-reader subscriber queue depth (fixed for service v1; at least
/// `2 * RMW_GRAPH_MAX_WRITERS`, so [`send_budget`] is at least one part).
pub const RMW_GRAPH_QUEUE_DEPTH: usize = 128;

/// Maximum iceoryx2 nodes that may open the registry or doorbell service at
/// once: every writer process plus every reader process (fixed for service
/// v1). A reader in a writer's own process shares that writer's node.
pub const RMW_GRAPH_MAX_NODES: usize = RMW_GRAPH_MAX_WRITERS + RMW_GRAPH_MAX_READERS;

/// Maximum change-service listeners (one per watching process).
pub const RMW_GRAPH_CHANGE_MAX_LISTENERS: usize = RMW_GRAPH_MAX_NODES;

/// Maximum change-service notifiers (one per writer process).
pub const RMW_GRAPH_CHANGE_MAX_NOTIFIERS: usize = RMW_GRAPH_MAX_WRITERS;

/// Idle kernel poll cap for [`RmwGraphChangeWatcher`]; a local shutdown
/// doorbell interrupts it immediately on drop.
#[cfg(unix)]
const WATCHER_POLL_CAP: Duration = Duration::from_secs(60);

/// Backoff after a listener drain error so a permanently readable fd cannot
/// spin a core.
const WATCHER_ERROR_BACKOFF: Duration = Duration::from_millis(20);

/// Fallback timed-wait cadence when no local shutdown doorbell is available.
const WATCHER_FALLBACK_POLL: Duration = Duration::from_millis(50);

/// How long a writer's pump waits for a doorbell ring before it sends its
/// snapshot again anyway. The doorbell answers a gather within a few drain
/// passes; this interval serves a gather only when the doorbell could not be
/// opened or rung on the writer or the reader side.
pub const RMW_GRAPH_REPUBLISH_INTERVAL: Duration = Duration::from_millis(500);

/// The pause between two drain passes of a gather while no writer sends new
/// parts. A ring then goes out once per pass.
const GATHER_POLL: Duration = Duration::from_millis(20);

/// The pause between two drain passes while a writer that is not whole answers. A live writer
/// answers a ring within a few milliseconds, so one ring per [`GATHER_POLL`]
/// would hear a snapshot of many sends several times slower than the writer
/// can send it.
const GATHER_STREAM_POLL: Duration = Duration::from_millis(1);

/// Maximum doorbell listeners (one per live writer process).
pub const RMW_GRAPH_DOORBELL_MAX_LISTENERS: usize = RMW_GRAPH_MAX_WRITERS;

/// Maximum doorbell notifiers (one per writer for teardown plus one per reader).
pub const RMW_GRAPH_DOORBELL_MAX_NOTIFIERS: usize = RMW_GRAPH_MAX_WRITERS + RMW_GRAPH_MAX_READERS;

/// Maximum serialized frame size in bytes (fixed for service v1).
pub const RMW_GRAPH_FRAME_LEN: usize = 2048;

/// Maximum byte length of a single ROS topic name in a frame.
pub const MAX_RMW_GRAPH_TOPIC_LEN: usize = 256;

/// Maximum byte length of a single ROS type name in a frame.
pub const MAX_RMW_GRAPH_TYPE_LEN: usize = 256;

/// Leading magic bytes (`0xCE, 0x52`), distinct from `reg_channel`,
/// `mirror_registry`, `run_registry`, and `ingress_build`.
pub const RMW_GRAPH_MAGIC: [u8; 2] = [0xCE, 0x52];

/// Wire format version 1 (fixed for [`RMW_GRAPH_REGISTRY_SERVICE_NAME`]).
pub const RMW_GRAPH_VERSION: u8 = 1;

/// Fixed frame header length in bytes.
pub const RMW_GRAPH_HEADER_LEN: usize = 2 + 1 + 1 + 16 + 4 + 2 + 2 + 2;

/// Per-entry length prefix size in bytes (`topic_len(2) + type_len(2)`).
pub const RMW_GRAPH_ENTRY_HEADER_LEN: usize = 4;

// Fixed header field offsets, defined once so encode and decode cannot drift.
const OFF_VERSION: usize = 2;
const OFF_RESERVED: usize = 3;
const OFF_WRITER_ID: usize = 4;
const OFF_GENERATION: usize = 20;
const OFF_PART_INDEX: usize = 24;
const OFF_PART_COUNT: usize = 26;
const OFF_ENTRY_COUNT: usize = 28;
const MAX_PER_WRITER_POOL_BYTES: usize = 8 * 1024 * 1024;

const _: () = assert!(OFF_ENTRY_COUNT + 2 == RMW_GRAPH_HEADER_LEN);
const _: () = assert!(
    RMW_GRAPH_HEADER_LEN
        + RMW_GRAPH_ENTRY_HEADER_LEN
        + MAX_RMW_GRAPH_TOPIC_LEN
        + MAX_RMW_GRAPH_TYPE_LEN
        <= RMW_GRAPH_FRAME_LEN,
    "one worst-case (topic, type) entry must fit inside a single frame"
);
const _: () = assert!(
    RMW_GRAPH_QUEUE_DEPTH >= 2 * RMW_GRAPH_MAX_WRITERS,
    "reader queue depth must hold two sends of one part from every writer"
);
const _: () = assert!(
    RMW_GRAPH_FRAME_LEN * (RMW_GRAPH_MAX_READERS * (RMW_GRAPH_QUEUE_DEPTH + 2) + 2)
        < MAX_PER_WRITER_POOL_BYTES,
    "per-writer shared-memory pool must stay under 8 MiB"
);
const _: () = assert!(
    MAX_RMW_GRAPH_TOPIC_LEN <= u16::MAX as usize && MAX_RMW_GRAPH_TYPE_LEN <= u16::MAX as usize,
    "entry length bounds must fit in u16"
);

/// One `(topic, type_name)` entry carried in a snapshot part frame.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct RmwGraphEntry {
    pub topic: String,
    pub type_name: String,
}

/// One decoded snapshot part frame from the rmw graph registry wire.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RmwGraphFrame {
    pub writer_id: u128,
    pub generation: u32,
    pub part_index: u16,
    pub part_count: u16,
    pub entries: Vec<RmwGraphEntry>,
}

/// Why an rmw graph snapshot frame failed to encode or decode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum RmwGraphFrameError {
    /// A topic name is empty.
    #[error("empty topic name")]
    EmptyTopic,
    /// A ROS type name is empty.
    #[error("empty type name")]
    EmptyType,
    /// A topic name exceeds [`MAX_RMW_GRAPH_TOPIC_LEN`] bytes.
    #[error("topic length {len} exceeds the {MAX_RMW_GRAPH_TOPIC_LEN}-byte limit")]
    TopicTooLong { len: usize },
    /// A ROS type name exceeds [`MAX_RMW_GRAPH_TYPE_LEN`] bytes.
    #[error("type length {len} exceeds the {MAX_RMW_GRAPH_TYPE_LEN}-byte limit")]
    TypeTooLong { len: usize },
    /// A snapshot would require more than `u16::MAX` parts.
    #[error("snapshot requires {count} parts, exceeding the u16 limit")]
    TooManyParts { count: usize },
    /// The raw frame is shorter than [`RMW_GRAPH_HEADER_LEN`].
    #[error("frame is {len} bytes, shorter than the {RMW_GRAPH_HEADER_LEN}-byte header")]
    TruncatedHeader { len: usize },
    /// The raw frame exceeds [`RMW_GRAPH_FRAME_LEN`].
    #[error("frame is {len} bytes, exceeding the {RMW_GRAPH_FRAME_LEN}-byte limit")]
    FrameTooLarge { len: usize },
    /// The leading magic bytes are not [`RMW_GRAPH_MAGIC`].
    #[error("bad frame magic (not an rmw graph frame)")]
    BadMagic,
    /// The version byte is not [`RMW_GRAPH_VERSION`].
    #[error("unsupported frame version {found} (expected {RMW_GRAPH_VERSION})")]
    BadVersion { found: u8 },
    /// The reserved header byte is non-zero.
    #[error("non-zero reserved header byte {found} (expected 0)")]
    BadReserved { found: u8 },
    /// `part_count` is zero or `part_index >= part_count`.
    #[error("invalid part bounds: part_index={part_index}, part_count={part_count}")]
    InvalidPartBounds { part_index: u16, part_count: u16 },
    /// The frame ended before entry `entry_index` completed.
    #[error("frame truncated while reading entry {entry_index}")]
    TruncatedEntry { entry_index: usize },
    /// Unconsumed bytes remain after the declared `entry_count` entries.
    #[error("frame carries {trailing} trailing bytes after the declared entries")]
    TrailingBytes { trailing: usize },
    /// Topic or type bytes are not valid UTF-8.
    #[error("topic or type bytes are not valid UTF-8")]
    InvalidUtf8,
}

fn read_u16_le(bytes: &[u8], offset: usize) -> Option<u16> {
    let slice = bytes.get(offset..offset + 2)?;
    Some(u16::from_le_bytes([slice[0], slice[1]]))
}

fn read_u32_le(bytes: &[u8], offset: usize) -> Option<u32> {
    let slice = bytes.get(offset..offset + 4)?;
    Some(u32::from_le_bytes([slice[0], slice[1], slice[2], slice[3]]))
}

fn read_u128_le(bytes: &[u8], offset: usize) -> Option<u128> {
    let slice = bytes.get(offset..offset + 16)?;
    let mut arr = [0u8; 16];
    arr.copy_from_slice(slice);
    Some(u128::from_le_bytes(arr))
}

/// Check that one `(topic, type_name)` pair can be carried in a frame: both
/// names non-empty and within [`MAX_RMW_GRAPH_TOPIC_LEN`] and
/// [`MAX_RMW_GRAPH_TYPE_LEN`].
fn validate_entry(topic: &str, type_name: &str) -> Result<(), RmwGraphFrameError> {
    if topic.is_empty() {
        return Err(RmwGraphFrameError::EmptyTopic);
    }
    if type_name.is_empty() {
        return Err(RmwGraphFrameError::EmptyType);
    }
    if topic.len() > MAX_RMW_GRAPH_TOPIC_LEN {
        return Err(RmwGraphFrameError::TopicTooLong { len: topic.len() });
    }
    if type_name.len() > MAX_RMW_GRAPH_TYPE_LEN {
        return Err(RmwGraphFrameError::TypeTooLong {
            len: type_name.len(),
        });
    }
    Ok(())
}

fn write_part(
    writer_id: u128,
    generation: u32,
    part_index: u16,
    part_count: u16,
    entries: &[(&str, &str)],
) -> Vec<u8> {
    let payload_len: usize = entries
        .iter()
        .map(|(t, ty)| RMW_GRAPH_ENTRY_HEADER_LEN + t.len() + ty.len())
        .sum();
    let mut buf = Vec::with_capacity(RMW_GRAPH_HEADER_LEN + payload_len);
    buf.extend_from_slice(&RMW_GRAPH_MAGIC);
    buf.push(RMW_GRAPH_VERSION);
    buf.push(0);
    buf.extend_from_slice(&writer_id.to_le_bytes());
    buf.extend_from_slice(&generation.to_le_bytes());
    buf.extend_from_slice(&part_index.to_le_bytes());
    buf.extend_from_slice(&part_count.to_le_bytes());
    buf.extend_from_slice(&(entries.len() as u16).to_le_bytes());
    for &(topic, type_name) in entries {
        buf.extend_from_slice(&(topic.len() as u16).to_le_bytes());
        buf.extend_from_slice(&(type_name.len() as u16).to_le_bytes());
        buf.extend_from_slice(topic.as_bytes());
        buf.extend_from_slice(type_name.as_bytes());
    }
    buf
}

/// Encode a writer's `(topic, type_name)` set for one `generation` into one or
/// more bounded snapshot part frames (each at most [`RMW_GRAPH_FRAME_LEN`]
/// bytes).
///
/// Entries are validated before any frame is allocated, then deduplicated and
/// sorted so output frames are canonical regardless of input order. An empty
/// entry set produces a single 30-byte frame with `part_index = 0`,
/// `part_count = 1`, and `entry_count = 0`.
pub fn encode_snapshot<'a, I>(
    writer_id: u128,
    generation: u32,
    entries: I,
) -> Result<Vec<Vec<u8>>, RmwGraphFrameError>
where
    I: IntoIterator<Item = (&'a str, &'a str)>,
{
    let mut sorted = BTreeSet::new();
    for (topic, type_name) in entries {
        validate_entry(topic, type_name)?;
        sorted.insert((topic, type_name));
    }

    if sorted.is_empty() {
        return Ok(vec![write_part(writer_id, generation, 0, 1, &[])]);
    }

    let mut parts: Vec<Vec<(&str, &str)>> = Vec::new();
    let mut current: Vec<(&str, &str)> = Vec::new();
    let mut current_bytes = RMW_GRAPH_HEADER_LEN;
    for (topic, type_name) in sorted {
        let entry_bytes = RMW_GRAPH_ENTRY_HEADER_LEN + topic.len() + type_name.len();
        if !current.is_empty() && current_bytes + entry_bytes > RMW_GRAPH_FRAME_LEN {
            parts.push(current);
            current = Vec::new();
            current_bytes = RMW_GRAPH_HEADER_LEN;
        }
        current.push((topic, type_name));
        current_bytes += entry_bytes;
    }
    if !current.is_empty() {
        parts.push(current);
    }

    let part_count = u16::try_from(parts.len())
        .map_err(|_| RmwGraphFrameError::TooManyParts { count: parts.len() })?;
    let mut frames = Vec::with_capacity(parts.len());
    for (idx, part) in parts.iter().enumerate() {
        frames.push(write_part(
            writer_id, generation, idx as u16, part_count, part,
        ));
    }
    Ok(frames)
}

fn parse_entry_slice(
    bytes: &[u8],
    cursor: usize,
    entry_index: usize,
) -> Result<(&str, &str, usize), RmwGraphFrameError> {
    let topic_len = usize::from(
        read_u16_le(bytes, cursor).ok_or(RmwGraphFrameError::TruncatedEntry { entry_index })?,
    );
    let type_len = usize::from(
        read_u16_le(bytes, cursor + 2).ok_or(RmwGraphFrameError::TruncatedEntry { entry_index })?,
    );
    if topic_len == 0 {
        return Err(RmwGraphFrameError::EmptyTopic);
    }
    if topic_len > MAX_RMW_GRAPH_TOPIC_LEN {
        return Err(RmwGraphFrameError::TopicTooLong { len: topic_len });
    }
    if type_len == 0 {
        return Err(RmwGraphFrameError::EmptyType);
    }
    if type_len > MAX_RMW_GRAPH_TYPE_LEN {
        return Err(RmwGraphFrameError::TypeTooLong { len: type_len });
    }
    let topic_start = cursor + RMW_GRAPH_ENTRY_HEADER_LEN;
    let topic_end = topic_start.saturating_add(topic_len);
    let type_end = topic_end.saturating_add(type_len);
    if type_end > bytes.len() {
        return Err(RmwGraphFrameError::TruncatedEntry { entry_index });
    }
    let topic = std::str::from_utf8(&bytes[topic_start..topic_end])
        .map_err(|_| RmwGraphFrameError::InvalidUtf8)?;
    let type_name = std::str::from_utf8(&bytes[topic_end..type_end])
        .map_err(|_| RmwGraphFrameError::InvalidUtf8)?;
    Ok((topic, type_name, type_end))
}

/// Decode one snapshot part frame from raw wire bytes.
///
/// Every header field, length prefix, byte bound, and UTF-8 check runs before
/// any heap allocation so hostile or truncated frames never over-allocate.
pub fn decode_frame(bytes: &[u8]) -> Result<RmwGraphFrame, RmwGraphFrameError> {
    if bytes.len() < RMW_GRAPH_HEADER_LEN {
        return Err(RmwGraphFrameError::TruncatedHeader { len: bytes.len() });
    }
    if bytes.len() > RMW_GRAPH_FRAME_LEN {
        return Err(RmwGraphFrameError::FrameTooLarge { len: bytes.len() });
    }
    if bytes[0..2] != RMW_GRAPH_MAGIC {
        return Err(RmwGraphFrameError::BadMagic);
    }
    if bytes[OFF_VERSION] != RMW_GRAPH_VERSION {
        return Err(RmwGraphFrameError::BadVersion {
            found: bytes[OFF_VERSION],
        });
    }
    if bytes[OFF_RESERVED] != 0 {
        return Err(RmwGraphFrameError::BadReserved {
            found: bytes[OFF_RESERVED],
        });
    }

    let truncated_header = || RmwGraphFrameError::TruncatedHeader { len: bytes.len() };
    let writer_id = read_u128_le(bytes, OFF_WRITER_ID).ok_or_else(truncated_header)?;
    let generation = read_u32_le(bytes, OFF_GENERATION).ok_or_else(truncated_header)?;
    let part_index = read_u16_le(bytes, OFF_PART_INDEX).ok_or_else(truncated_header)?;
    let part_count = read_u16_le(bytes, OFF_PART_COUNT).ok_or_else(truncated_header)?;
    let entry_count = read_u16_le(bytes, OFF_ENTRY_COUNT).ok_or_else(truncated_header)?;

    if part_count == 0 || part_index >= part_count {
        return Err(RmwGraphFrameError::InvalidPartBounds {
            part_index,
            part_count,
        });
    }

    // Pass 1 validates every entry length, boundary, and UTF-8 slice before
    // allocating the output vector or any owned strings.
    let count = usize::from(entry_count);
    let mut cursor = RMW_GRAPH_HEADER_LEN;
    for entry_index in 0..count {
        let (_, _, next) = parse_entry_slice(bytes, cursor, entry_index)?;
        cursor = next;
    }
    if cursor != bytes.len() {
        return Err(RmwGraphFrameError::TrailingBytes {
            trailing: bytes.len() - cursor,
        });
    }

    let mut entries = Vec::with_capacity(count);
    let mut cursor = RMW_GRAPH_HEADER_LEN;
    for entry_index in 0..count {
        let (topic, type_name, next) = parse_entry_slice(bytes, cursor, entry_index)?;
        entries.push(RmwGraphEntry {
            topic: topic.to_string(),
            type_name: type_name.to_string(),
        });
        cursor = next;
    }

    Ok(RmwGraphFrame {
        writer_id,
        generation,
        part_index,
        part_count,
        entries,
    })
}

/// How long a gather that has not settled may run; see the module docs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RmwGraphGatherWindow {
    /// The longest the gather waits with no progress: since the last pass
    /// that brought a frame of a writer that was not whole, or since the
    /// start before the first.
    pub idle: Duration,
    /// The longest the gather runs, however long progress continues.
    pub limit: Duration,
}

impl RmwGraphGatherWindow {
    /// A window that ends after `window` whether parts arrive or not.
    #[must_use]
    pub const fn fixed(window: Duration) -> Self {
        Self {
            idle: window,
            limit: window,
        }
    }

    /// How long a gather may still run, `elapsed` after its start and
    /// `since_progress` after its last pass with progress (`None` before the
    /// first). Zero means the gather ends now.
    #[must_use]
    pub fn time_left(&self, elapsed: Duration, since_progress: Option<Duration>) -> Duration {
        let idle_left = self.idle.saturating_sub(since_progress.unwrap_or(elapsed));
        idle_left.min(self.limit.saturating_sub(elapsed))
    }
}

/// Result of folding snapshot frames for a gather pass: sorted deduplicated
/// `topic -> sorted unique type names`, paired with [`GatherCompleteness`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RmwGraphGather {
    pub topics: BTreeMap<String, BTreeSet<String>>,
    pub completeness: GatherCompleteness,
}

#[derive(Debug, Clone)]
struct GenerationBuffer {
    part_count: u16,
    inconsistent: bool,
    parts: BTreeMap<u16, Vec<RmwGraphEntry>>,
}

impl GenerationBuffer {
    fn is_complete(&self) -> bool {
        !self.inconsistent && self.parts.len() == usize::from(self.part_count)
    }
}

#[derive(Debug, Clone, Default)]
struct WriterFoldState {
    newest_complete: Option<(u32, Vec<RmwGraphEntry>)>,
    pending: BTreeMap<u32, GenerationBuffer>,
}

/// Pure per-writer generation fold for an rmw graph gather.
///
/// A writer counts as heard only once every part (`0..part_count`) of a single
/// generation has arrived with consistent `part_count`. Across generations from
/// one writer, the newest complete generation wins. When finalized against a
/// `required` writer set, any required writer with no complete generation
/// produces [`GatherCompleteness::Incomplete`] while still contributing entries
/// heard in its newest partial generation.
#[derive(Debug, Clone, Default)]
pub struct RmwGraphGatherFold {
    writers: BTreeMap<u128, WriterFoldState>,
}

impl RmwGraphGatherFold {
    /// Create an empty gather fold.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Record one decoded snapshot part frame. Returns whether the fold
    /// stored a part it did not hold: `false` for a malformed index, a part of
    /// a generation no newer than the writer's newest complete one, a part
    /// whose `part_count` disagrees with its generation, and a repeat.
    pub fn ingest(&mut self, frame: RmwGraphFrame) -> bool {
        if frame.part_count == 0 || frame.part_index >= frame.part_count {
            return false;
        }
        let writer = self.writers.entry(frame.writer_id).or_default();
        if let Some((complete_gen, _)) = &writer.newest_complete {
            if frame.generation <= *complete_gen {
                return false;
            }
        }
        let buf = writer
            .pending
            .entry(frame.generation)
            .or_insert_with(|| GenerationBuffer {
                part_count: frame.part_count,
                inconsistent: false,
                parts: BTreeMap::new(),
            });
        if buf.part_count != frame.part_count {
            buf.inconsistent = true;
            return false;
        }
        if buf.inconsistent {
            return false;
        }
        match buf.parts.entry(frame.part_index) {
            std::collections::btree_map::Entry::Vacant(slot) => {
                slot.insert(frame.entries);
            }
            std::collections::btree_map::Entry::Occupied(_) => return false,
        }
        if buf.is_complete() {
            if let Some(done) = writer.pending.remove(&frame.generation) {
                let entries = done.parts.into_values().flatten().collect();
                writer.newest_complete = Some((frame.generation, entries));
                writer.pending.retain(|&g, _| g > frame.generation);
            }
        }
        true
    }

    /// Whether `writer_id` has delivered at least one complete generation.
    #[must_use]
    pub fn is_writer_complete(&self, writer_id: u128) -> bool {
        self.writers
            .get(&writer_id)
            .is_some_and(|w| w.newest_complete.is_some())
    }

    /// Whether every writer in `required` has delivered a complete generation.
    #[must_use]
    pub fn is_settled(&self, required: &BTreeSet<u128>) -> bool {
        required.iter().all(|id| self.is_writer_complete(*id))
    }

    /// Produce the union of entries and [`GatherCompleteness`] for `required`.
    #[must_use]
    pub fn finish(&self, required: &BTreeSet<u128>) -> RmwGraphGather {
        let mut topics: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        let mut writers_heard = 0usize;
        for &writer_id in required {
            let Some(writer) = self.writers.get(&writer_id) else {
                continue;
            };
            if let Some((_, entries)) = &writer.newest_complete {
                writers_heard += 1;
                insert_entries(&mut topics, entries);
            } else if let Some((_, partial)) = writer.pending.iter().next_back() {
                for entries in partial.parts.values() {
                    insert_entries(&mut topics, entries);
                }
            }
        }
        let completeness = if writers_heard == required.len() {
            GatherCompleteness::Settled
        } else {
            GatherCompleteness::Incomplete {
                live_writers: required.len(),
                writers_heard,
            }
        };
        RmwGraphGather {
            topics,
            completeness,
        }
    }
}

fn insert_entries(topics: &mut BTreeMap<String, BTreeSet<String>>, entries: &[RmwGraphEntry]) {
    for entry in entries {
        topics
            .entry(entry.topic.clone())
            .or_default()
            .insert(entry.type_name.clone());
    }
}

/// Compute the exact set of remote writer publisher IDs a gather must hear
/// from before returning [`GatherCompleteness::Settled`].
///
/// Each element of `listed` is `(publisher_id, owner_node_id)` from iceoryx2's
/// `dynamic_config().list_publishers(...)`. Publishers whose `owner_node_id` is
/// in `dead_nodes` (observed in `NodeState::Dead`) or whose `publisher_id`
/// equals `own_writer` are excluded. Publishers whose owner node is alive,
/// absent from the node listing, or `Inaccessible` remain required.
#[must_use]
pub fn required_writers<N: Ord>(
    listed: &[(u128, N)],
    dead_nodes: &BTreeSet<N>,
    own_writer: Option<u128>,
) -> BTreeSet<u128> {
    listed
        .iter()
        .filter(|(publisher_id, node_id)| {
            own_writer != Some(*publisher_id) && !dead_nodes.contains(node_id)
        })
        .map(|(publisher_id, _)| *publisher_id)
        .collect()
}

// ---------------------------------------------------------------------------
// Shared-memory services
// ---------------------------------------------------------------------------

fn service_name(name: &str) -> TransportResult<ServiceName> {
    name.try_into().map_err(|e| TransportError::Internal {
        reason: format!("rmw graph registry: invalid service name '{name}': {e:?}"),
    })
}

/// Serializes iceoryx2 service `open` / `open_or_create` calls for the RMW
/// graph registry services within this process. In iceoryx2 0.10, two threads
/// calling `open_or_create()` concurrently on the same `Node` for a
/// not-yet-existing service can both enter `create()` and panic inside
/// `RegisteredServices::insert()`. Cold setup/discovery path only.
static SERVICE_OPEN_LOCK: Mutex<()> = Mutex::new(());

/// Open the registry pub/sub service. Writers and readers both call this, so
/// every side states the same static config and `open_or_create` agrees.
fn open_registry_service(
    node: &Node<CerService>,
) -> TransportResult<PortFactory<CerService, [u8], ()>> {
    let _guard = SERVICE_OPEN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    node.service_builder(&service_name(RMW_GRAPH_REGISTRY_SERVICE_NAME)?)
        .publish_subscribe::<[u8]>()
        .subscriber_max_buffer_size(RMW_GRAPH_QUEUE_DEPTH)
        .max_subscribers(RMW_GRAPH_MAX_READERS)
        .max_publishers(RMW_GRAPH_MAX_WRITERS)
        .max_nodes(RMW_GRAPH_MAX_NODES)
        .history_size(0)
        .enable_safe_overflow(true)
        .open_or_create()
        .map_err(|e| TransportError::Internal {
            reason: format!(
                "rmw graph registry: could not open the service \
                 '{RMW_GRAPH_REGISTRY_SERVICE_NAME}': {e:?}"
            ),
        })
}

/// Open an already-existing registry pub/sub service read-only (never creating
/// it). Used by background watcher sync: if the service does not exist yet,
/// there are no remote writers to monitor.
#[cfg(any(target_os = "linux", target_os = "macos"))]
fn open_existing_registry_service(
    node: &Node<CerService>,
) -> Option<PortFactory<CerService, [u8], ()>> {
    let _guard = SERVICE_OPEN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    let name = service_name(RMW_GRAPH_REGISTRY_SERVICE_NAME).ok()?;
    node.service_builder(&name)
        .publish_subscribe::<[u8]>()
        .subscriber_max_buffer_size(RMW_GRAPH_QUEUE_DEPTH)
        .max_subscribers(RMW_GRAPH_MAX_READERS)
        .max_publishers(RMW_GRAPH_MAX_WRITERS)
        .max_nodes(RMW_GRAPH_MAX_NODES)
        .history_size(0)
        .enable_safe_overflow(true)
        .open()
        .ok()
}

/// Open the doorbell event service, with the same static config on every side.
fn open_doorbell_service(
    node: &Node<CerService>,
) -> TransportResult<iceoryx2::service::port_factory::event::PortFactory<CerService>> {
    let _guard = SERVICE_OPEN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    node.service_builder(&service_name(RMW_GRAPH_DOORBELL_SERVICE_NAME)?)
        .event()
        .event_id_max_value(super::CERULION_MAX_EVENT_ID)
        .max_listeners(RMW_GRAPH_DOORBELL_MAX_LISTENERS)
        .max_notifiers(RMW_GRAPH_DOORBELL_MAX_NOTIFIERS)
        .max_nodes(RMW_GRAPH_MAX_NODES)
        .open_or_create()
        .map_err(|e| TransportError::Internal {
            reason: format!(
                "rmw graph registry: could not open the doorbell service \
                 '{RMW_GRAPH_DOORBELL_SERVICE_NAME}': {e:?}"
            ),
        })
}

/// Open the cross-process change-notification event service, with the same
/// static config on every side.
fn open_change_service(
    node: &Node<CerService>,
) -> TransportResult<iceoryx2::service::port_factory::event::PortFactory<CerService>> {
    let _guard = SERVICE_OPEN_LOCK.lock().unwrap_or_else(|e| e.into_inner());
    node.service_builder(&service_name(RMW_GRAPH_CHANGE_SERVICE_NAME)?)
        .event()
        .event_id_max_value(super::CERULION_MAX_EVENT_ID)
        .max_listeners(RMW_GRAPH_CHANGE_MAX_LISTENERS)
        .max_notifiers(RMW_GRAPH_CHANGE_MAX_NOTIFIERS)
        .max_nodes(RMW_GRAPH_MAX_NODES)
        .open_or_create()
        .map_err(|e| TransportError::Internal {
            reason: format!(
                "rmw graph registry: could not open the change service \
                 '{RMW_GRAPH_CHANGE_SERVICE_NAME}': {e:?}"
            ),
        })
}

/// Per-node count of live [`RmwGraphChangeWatcher`] listeners in THIS process,
/// keyed by `node.id().value()`. Stored out-of-line so `TransportManager`'s
/// ABI-pinned struct layout is untouched.
static LOCAL_WATCHERS: Mutex<BTreeMap<u128, usize>> = Mutex::new(BTreeMap::new());

fn local_watcher_count(node_id: u128) -> usize {
    LOCAL_WATCHERS
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .get(&node_id)
        .copied()
        .unwrap_or(0)
}

fn add_local_watcher(node_id: u128) {
    let mut map = LOCAL_WATCHERS.lock().unwrap_or_else(|e| e.into_inner());
    *map.entry(node_id).or_insert(0) += 1;
}

fn remove_local_watcher(node_id: u128) {
    let mut map = LOCAL_WATCHERS.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(count) = map.get_mut(&node_id) {
        if *count > 1 {
            *count -= 1;
        } else {
            map.remove(&node_id);
        }
    }
}

/// PURE: whether a writer should ring [`RMW_GRAPH_CHANGE_SERVICE_NAME`].
///
/// `total_listeners` is the change service's current listener count and
/// `local_watchers` is the number of listeners opened by THIS
/// `TransportManager`. Ringing only when `total_listeners > local_watchers`
/// avoids a self-wake when no remote watcher is present, while waking every
/// remote watcher as soon as one is listening.
#[must_use]
pub(crate) fn should_notify_remote_watchers(total_listeners: usize, local_watchers: usize) -> bool {
    total_listeners > local_watchers
}

/// The listener a writer's pump waits on and the notifier its teardown rings.
fn open_writer_doorbell(
    node: &Node<CerService>,
) -> TransportResult<(Listener<CerService>, Notifier<CerService>)> {
    let service = open_doorbell_service(node)?;
    let listener = service
        .listener_builder()
        .create()
        .map_err(|e| TransportError::Internal {
            reason: format!("rmw graph registry: could not create the doorbell listener: {e:?}"),
        })?;
    let notifier = service
        .notifier_builder()
        .create()
        .map_err(|e| TransportError::Internal {
            reason: format!("rmw graph registry: could not create the doorbell notifier: {e:?}"),
        })?;
    Ok((listener, notifier))
}

/// Log one failure of the condition `what` on its latch: loud at a regime's
/// head and at each decade, debug in between.
fn report_failure(latch: &mut FailureRegimeLatch, what: &'static str, error: &str) {
    match latch.on_failure() {
        RegimeDecision::Loud => tracing::warn!(
            service = RMW_GRAPH_REGISTRY_SERVICE_NAME,
            what,
            error = %error,
            "rmw graph registry degraded; cross-process queries may miss topics or publishers \
             until it recovers"
        ),
        RegimeDecision::Suppressed { suppressed } => tracing::debug!(
            service = RMW_GRAPH_REGISTRY_SERVICE_NAME,
            what,
            error = %error,
            suppressed,
            "rmw graph registry degraded; cross-process queries may miss topics or publishers \
             until it recovers"
        ),
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            service = RMW_GRAPH_REGISTRY_SERVICE_NAME,
            what,
            error = %error,
            total_failures = total,
            suppressed,
            "rmw graph registry degraded; cross-process queries may miss topics or publishers \
             until it recovers"
        ),
    }
}

fn report_recovery(latch: &mut FailureRegimeLatch, what: &'static str) {
    if let Some(suppressed) = latch.on_success() {
        tracing::info!(
            service = RMW_GRAPH_REGISTRY_SERVICE_NAME,
            what,
            suppressed,
            "rmw graph registry recovered"
        );
    }
}

// ---------------------------------------------------------------------------
// Writer
// ---------------------------------------------------------------------------

/// How many parts one send of a writer carries when `listed_writers`
/// publishers are listed on the registry service: an even share of half a
/// reader queue, and at least one part.
///
/// A reader drains its queue once per pass and rings at most once per pass
/// (see the module docs), so a writer sends about once between two drains.
/// At this budget a queue holds two sends of every listed writer, so a send
/// does not push out the parts of an earlier one.
#[must_use]
pub fn send_budget(listed_writers: usize) -> usize {
    (RMW_GRAPH_QUEUE_DEPTH / (2 * listed_writers.max(1))).max(1)
}

/// The part indices one send carries and the cursor of the next send: at most
/// `budget` parts of a `part_count`-part snapshot, from `cursor` on, wrapping
/// past the last part.
///
/// The cursor moves on by every part sent, so successive sends walk the
/// whole snapshot and a snapshot of more parts than a reader queue holds
/// still lands whole within `part_count.div_ceil(budget)` sends.
fn send_window(part_count: usize, cursor: usize, budget: usize) -> (Vec<usize>, usize) {
    if part_count == 0 {
        return (Vec::new(), 0);
    }
    let start = cursor % part_count;
    let len = budget.max(1).min(part_count);
    let parts = (0..len).map(|i| (start + i) % part_count).collect();
    (parts, (start + len) % part_count)
}

struct WriterPorts {
    factory: PortFactory<CerService, [u8], ()>,
    publisher: Publisher<CerService, [u8], ()>,
    writer_id: u128,
}

struct ChangeNotifyPorts {
    factory: iceoryx2::service::port_factory::event::PortFactory<CerService>,
    notifier: Notifier<CerService>,
}

struct WriterState {
    /// `(topic, type_name)` to the number of local endpoints that use it.
    pairs: BTreeMap<(String, String), usize>,
    /// Monotonic retirement epoch (starts at 1, incremented on every
    /// [`RmwGraphWriter::retire`]). Endpoint registrations carry the epoch they
    /// were added in so destroying a stale handle from a retired context cannot
    /// decrement or delete a newer context's registration.
    retire_epoch: u64,
    /// Bumped each time the set of pairs changes. Every frame of one
    /// generation carries the same snapshot, so a reader may complete a
    /// generation from parts of different sends.
    generation: u32,
    /// The encoded parts of the current generation, made on its first send.
    frames: Option<Vec<Vec<u8>>>,
    /// The part the next send starts at; see [`send_window`].
    cursor: usize,
    ports: Option<WriterPorts>,
    /// Notifier on [`RMW_GRAPH_CHANGE_SERVICE_NAME`], opened lazily on the
    /// first graph transition.
    change_ports: Option<ChangeNotifyPorts>,
    /// Frames sent so far, raised once per send when the send ends.
    frames_sent: u64,
    /// When set, the pump sends only after a ring. The pump reads it under
    /// the state lock, so once the setter returns no interval send is
    /// running. Only a test sets it.
    timed_sends_held: bool,
    open_failures: FailureRegimeLatch,
    send_failures: FailureRegimeLatch,
    change_failures: FailureRegimeLatch,
}

impl WriterState {
    /// Open the publisher if it is not open. Returns whether it opened now.
    fn open_ports(&mut self, node: &Node<CerService>) -> bool {
        if self.ports.is_some() {
            return false;
        }
        let opened = open_registry_service(node).and_then(|factory| {
            let publisher = factory
                .publisher_builder()
                .initial_max_slice_len(RMW_GRAPH_FRAME_LEN)
                .create()
                .map_err(|e| TransportError::Internal {
                    reason: format!("rmw graph registry: could not create the publisher: {e:?}"),
                })?;
            Ok((factory, publisher))
        });
        match opened {
            Ok((factory, publisher)) => {
                let writer_id = publisher.id().value();
                self.ports = Some(WriterPorts {
                    factory,
                    publisher,
                    writer_id,
                });
                report_recovery(&mut self.open_failures, "open");
                true
            }
            Err(e) => {
                report_failure(&mut self.open_failures, "open", &e.to_string());
                false
            }
        }
    }

    /// Forget the encoded parts after the pair set changed, so the next send
    /// encodes the new generation from its first part.
    fn snapshot_changed(&mut self) {
        self.frames = None;
        self.cursor = 0;
    }

    /// Send the next window of parts of the current generation.
    fn publish(&mut self) {
        let Some(ports) = &self.ports else {
            return;
        };
        if self.frames.is_none() {
            match encode_snapshot(
                ports.writer_id,
                self.generation,
                self.pairs.keys().map(|(t, ty)| (t.as_str(), ty.as_str())),
            ) {
                Ok(frames) => self.frames = Some(frames),
                Err(e) => {
                    report_failure(&mut self.send_failures, "encode", &e.to_string());
                    return;
                }
            }
        }
        let frames = self.frames.as_deref().unwrap_or_default();
        let budget = send_budget(ports.factory.dynamic_config().number_of_publishers());
        let (parts, next_cursor) = send_window(frames.len(), self.cursor, budget);
        let mut count = 0u64;
        for idx in parts {
            let frame = &frames[idx];
            let sent = match ports.publisher.loan_slice_uninit(frame.len()) {
                Ok(sample) => sample
                    .write_from_slice(frame)
                    .send()
                    .map(|_| ())
                    .map_err(|e| e.to_string()),
                Err(e) => Err(e.to_string()),
            };
            if let Err(e) = sent {
                // The next send starts at the part that failed.
                self.cursor = idx;
                self.frames_sent += count;
                report_failure(&mut self.send_failures, "send", &e);
                return;
            }
            count += 1;
        }
        self.cursor = next_cursor;
        self.frames_sent += count;
        report_recovery(&mut self.send_failures, "send");
    }

    /// Ring [`RMW_GRAPH_CHANGE_SERVICE_NAME`] if any remote watcher is
    /// listening. Opens the change notifier lazily and retries on failure.
    fn notify_change(&mut self, transport: &TransportManager, notifies_sent: &AtomicU64) {
        if self.change_ports.is_none() {
            let opened =
                open_change_service(&transport.node).and_then(|factory| {
                    let notifier = factory.notifier_builder().create().map_err(|e| {
                        TransportError::Internal {
                            reason: format!(
                                "rmw graph registry: could not create the change notifier: {e:?}"
                            ),
                        }
                    })?;
                    Ok((factory, notifier))
                });
            match opened {
                Ok((factory, notifier)) => {
                    self.change_ports = Some(ChangeNotifyPorts { factory, notifier });
                    report_recovery(&mut self.change_failures, "change_open");
                }
                Err(e) => {
                    report_failure(&mut self.change_failures, "change_open", &e.to_string());
                    return;
                }
            }
        }
        let Some(ports) = &self.change_ports else {
            return;
        };
        let total_listeners = ports.factory.dynamic_config().number_of_listeners();
        let local_watchers = local_watcher_count(transport.node.id().value());
        if !should_notify_remote_watchers(total_listeners, local_watchers) {
            return;
        }
        apply_change_notify_result(
            ports
                .notifier
                .notify()
                .map(|_| ())
                .map_err(|e| format!("{e:?}")),
            &mut self.change_failures,
            notifies_sent,
        );
    }
}

/// Apply the outcome of one change-service notification to its failure latch
/// and counter. Split out so unit tests can exercise both the failure and
/// recovery arms deterministically.
fn apply_change_notify_result(
    result: Result<(), String>,
    latch: &mut FailureRegimeLatch,
    notifies_sent: &AtomicU64,
) {
    match result {
        Ok(()) => {
            notifies_sent.fetch_add(1, Ordering::Relaxed);
            report_recovery(latch, "change_notify");
        }
        Err(e) => {
            report_failure(latch, "change_notify", &e);
        }
    }
}

/// Apply the outcome of one watcher listener drain to its failure latch, wake
/// counter, and callback. Returns `true` when the caller should back off
/// (drain error) so a permanently readable fd cannot spin a core.
fn apply_watch_drain_result(
    result: Result<u64, String>,
    latch: &mut FailureRegimeLatch,
    wakes: &AtomicU64,
    mut on_change: impl FnMut(),
) -> bool {
    match result {
        Ok(count) => {
            report_recovery(latch, "change_watch_drain");
            if count > 0 {
                wakes.fetch_add(1, Ordering::Relaxed);
                on_change();
            }
            false
        }
        Err(e) => {
            report_failure(latch, "change_watch_drain", &e);
            true
        }
    }
}

struct WriterShared {
    state: Mutex<WriterState>,
    rings_answered: AtomicU64,
    change_notifies_sent: AtomicU64,
}

impl WriterShared {
    fn lock(&self) -> std::sync::MutexGuard<'_, WriterState> {
        self.state.lock().unwrap_or_else(|e| e.into_inner())
    }
}

/// The background pump, joined on drop.
struct PumpHandle {
    exit: Arc<AtomicBool>,
    /// Rung on drop so the pump leaves its wait at once. `None` when the
    /// doorbell could not be opened. A drop then, or a drop after a failed
    /// wait, waits out at most one [`RMW_GRAPH_REPUBLISH_INTERVAL`].
    wake: Option<Notifier<CerService>>,
    join: Option<JoinHandle<()>>,
}

impl Drop for PumpHandle {
    fn drop(&mut self) {
        self.exit.store(true, Ordering::Relaxed);
        if let Some(wake) = &self.wake {
            let _ = wake.notify();
        }
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

#[derive(Default)]
struct PumpSlot {
    handle: Option<PumpHandle>,
    failures: FailureRegimeLatch,
}

/// The writer half of the rmw graph registry: one per process that lists its
/// rmw endpoints, made by [`TransportManager::open_rmw_graph_writer`].
///
/// [`add`](Self::add) and [`remove`](Self::remove) count local endpoints per
/// `(topic, type_name)` pair. The publisher opens on the first call; a failed
/// open is logged once per failure regime and runs again on the next call, and
/// the counts are kept either way. Dropping the writer stops its pump and
/// releases its ports, so other processes stop listing its pairs.
pub struct RmwGraphWriter {
    // Field order is drop order: the pump joins first, then the ports in
    // `shared` drop, then the transport that owns their node.
    pump: Mutex<PumpSlot>,
    shared: Arc<WriterShared>,
    publisher_markers: Mutex<BTreeMap<u128, PublisherMarker>>,
    transport: Arc<TransportManager>,
}

impl std::fmt::Debug for RmwGraphWriter {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RmwGraphWriter")
            .field("writer_id", &self.writer_id())
            .finish_non_exhaustive()
    }
}

impl RmwGraphWriter {
    pub(crate) fn new(transport: Arc<TransportManager>) -> Self {
        Self {
            pump: Mutex::new(PumpSlot::default()),
            publisher_markers: Mutex::new(BTreeMap::new()),
            shared: Arc::new(WriterShared {
                state: Mutex::new(WriterState {
                    pairs: BTreeMap::new(),
                    retire_epoch: 1,
                    generation: 0,
                    frames: None,
                    cursor: 0,
                    ports: None,
                    change_ports: None,
                    frames_sent: 0,
                    timed_sends_held: false,
                    open_failures: FailureRegimeLatch::new(),
                    send_failures: FailureRegimeLatch::new(),
                    change_failures: FailureRegimeLatch::new(),
                }),
                rings_answered: AtomicU64::new(0),
                change_notifies_sent: AtomicU64::new(0),
            }),
            transport,
        }
    }

    /// Count one more local endpoint on `(topic, type_name)` and publish the
    /// new snapshot when the pair is new.
    ///
    /// # Errors
    ///
    /// [`RmwGraphFrameError`] when a name is empty or longer than its frame
    /// limit. Nothing is recorded then. A shared-memory failure is not an
    /// error here: it is logged, and the pair is kept for the next attempt.
    pub fn add(&self, topic: &str, type_name: &str) -> Result<(), RmwGraphFrameError> {
        self.add_in_epoch(topic, type_name).map(|_| ())
    }

    /// Same as [`Self::add`], returning the writer's current retirement epoch
    /// so the caller can pass it to [`Self::remove_in_epoch`] and prevent
    /// cleanup of a stale handle after [`Self::retire`] from removing a newer
    /// context's registration.
    ///
    /// # Errors
    ///
    /// Same as [`Self::add`].
    pub fn add_in_epoch(&self, topic: &str, type_name: &str) -> Result<u64, RmwGraphFrameError> {
        let mut recorded_epoch = 0u64;
        self.add_in_epoch_recording(topic, type_name, &mut recorded_epoch, true)
    }

    /// Same as [`Self::add_in_epoch`], also writing the registration epoch into
    /// `recorded_epoch` immediately after counting `(topic, type_name)` and
    /// BEFORE publishing or notifying. If a host tracing subscriber panics
    /// during publish or change notification, the caller still holds the exact
    /// epoch needed to remove the counted entry on destroy.
    ///
    /// Pass `notify_change = false` when accompanying endpoint metadata (such
    /// as a publisher marker via [`Self::advertise_publisher`]) must exist
    /// before remote watchers wake, then call [`Self::notify_remote_change`].
    ///
    /// # Errors
    ///
    /// Same as [`Self::add`]. `recorded_epoch` is untouched on validation error.
    pub fn add_in_epoch_recording(
        &self,
        topic: &str,
        type_name: &str,
        recorded_epoch: &mut u64,
        notify_change: bool,
    ) -> Result<u64, RmwGraphFrameError> {
        validate_entry(topic, type_name)?;
        let mut state = self.shared.lock();
        let epoch = state.retire_epoch;
        let count = state
            .pairs
            .entry((topic.to_string(), type_name.to_string()))
            .or_insert(0);
        *count += 1;
        *recorded_epoch = epoch;
        let changed = *count == 1;
        self.sync(state, changed, notify_change);
        Ok(epoch)
    }

    /// Ring the cross-process graph change service once when a remote listener
    /// is present. Used after [`Self::add_in_epoch_recording`] with
    /// `notify_change = false` once accompanying endpoint metadata has been
    /// published.
    pub fn notify_remote_change(&self) {
        let mut state = self.shared.lock();
        state.notify_change(&self.transport, &self.shared.change_notifies_sent);
    }

    /// Count one less local endpoint on `(topic, type_name)`. The pair leaves
    /// the snapshot when its count reaches zero. A pair that was never added
    /// changes nothing.
    pub fn remove(&self, topic: &str, type_name: &str) {
        let epoch = self.shared.lock().retire_epoch;
        self.remove_in_epoch(topic, type_name, epoch);
    }

    /// Count one less local endpoint on `(topic, type_name)` only if this
    /// writer is still in `epoch` (the epoch returned by [`Self::add_in_epoch`]).
    /// A remove carrying an older retired epoch is a no-op so stale handle
    /// cleanup after [`Self::retire`] cannot delete a new context's entry.
    pub fn remove_in_epoch(&self, topic: &str, type_name: &str, epoch: u64) {
        let mut state = self.shared.lock();
        if state.retire_epoch != epoch {
            return;
        }
        let key = (topic.to_string(), type_name.to_string());
        let (changed, removed) = match state.pairs.get_mut(&key) {
            Some(count) if *count > 1 => {
                *count -= 1;
                (false, true)
            }
            Some(_) => {
                state.pairs.remove(&key);
                (true, true)
            }
            None => (false, false),
        };
        self.sync(state, changed, removed);
    }

    /// The writer identity other processes see in this writer's frames (its
    /// publisher id). `None` until the publisher has opened.
    #[must_use]
    pub fn writer_id(&self) -> Option<u128> {
        self.shared.lock().ports.as_ref().map(|p| p.writer_id)
    }

    /// How many doorbell wake-ups this writer's pump has counted. Rings that
    /// arrive together may count once.
    #[must_use]
    pub fn doorbell_rings_answered(&self) -> u64 {
        self.shared.rings_answered.load(Ordering::Relaxed)
    }

    /// How many frames this writer has sent. A send raises it once, when it
    /// ends, by the frames it sent: after its last frame, or at the frame
    /// that failed to send.
    #[must_use]
    pub fn frames_sent(&self) -> u64 {
        self.shared.lock().frames_sent
    }

    /// How many cross-process change notifications this writer has sent on
    /// [`RMW_GRAPH_CHANGE_SERVICE_NAME`].
    #[must_use]
    pub fn change_notifies_sent(&self) -> u64 {
        self.shared.change_notifies_sent.load(Ordering::Relaxed)
    }

    /// Hold or release the sends the pump makes with no ring, so that each
    /// ring a test sends causes exactly one send and nothing else moves
    /// [`frames_sent`](Self::frames_sent). A send that is running when this is
    /// called ends before it returns. Sends after `add`, `remove` or a ring
    /// are not held.
    #[cfg(any(test, feature = "test-helpers"))]
    pub fn hold_timed_sends_for_test(&self, held: bool) {
        self.shared.lock().timed_sends_held = held;
    }

    fn sync(
        &self,
        mut state: std::sync::MutexGuard<'_, WriterState>,
        changed: bool,
        notify_change: bool,
    ) {
        if changed {
            state.snapshot_changed();
        }
        let opened_now = state.open_ports(&self.transport.node);
        if state.ports.is_none() {
            return;
        }
        if changed {
            state.generation = state.generation.wrapping_add(1);
        }
        if changed || opened_now {
            state.publish();
        }
        drop(state);
        self.ensure_pump();
        if notify_change {
            let mut state = self.shared.lock();
            state.notify_change(&self.transport, &self.shared.change_notifies_sent);
        }
    }

    fn ensure_pump(&self) {
        let mut slot = self.pump.lock().unwrap_or_else(|e| e.into_inner());
        if slot.handle.is_some() {
            return;
        }
        let (listener, wake) = match open_writer_doorbell(&self.transport.node) {
            Ok((listener, notifier)) => (Some(listener), Some(notifier)),
            Err(e) => {
                report_failure(&mut slot.failures, "doorbell", &e.to_string());
                (None, None)
            }
        };
        let exit = Arc::new(AtomicBool::new(false));
        let exit_thread = Arc::clone(&exit);
        let shared = Arc::clone(&self.shared);
        let spawned = std::thread::Builder::new()
            .name("cer-rmw-graph".to_string())
            .spawn(move || pump_loop(&exit_thread, &shared, listener));
        match spawned {
            Ok(join) => {
                if wake.is_some() {
                    report_recovery(&mut slot.failures, "pump");
                }
                slot.handle = Some(PumpHandle {
                    exit,
                    wake,
                    join: Some(join),
                });
            }
            Err(e) => report_failure(&mut slot.failures, "pump", &e.to_string()),
        }
    }

    /// Retire this writer on orderly shutdown: stop its pump, clear its
    /// recorded pairs and publisher markers, release its registry publisher
    /// port, and notify remote watchers if any pairs or markers were live.
    /// Safe to call before a later `add`, which lazily re-opens the ports and
    /// pump.
    pub fn retire(&self) {
        // Stop the pump first so no background send races teardown.
        if let Some(handle) = self
            .pump
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .handle
            .take()
        {
            drop(handle);
        }
        let mut state = self.shared.lock();
        let had_pairs = !state.pairs.is_empty();
        let retired_markers = {
            let mut markers = self
                .publisher_markers
                .lock()
                .unwrap_or_else(|e| e.into_inner());
            std::mem::take(&mut *markers)
        };
        let had_markers = !retired_markers.is_empty();
        state.retire_epoch = state.retire_epoch.wrapping_add(1).max(1);
        state.pairs.clear();
        state.snapshot_changed();
        // Drop the publisher markers and registry publisher BEFORE notifying
        // watchers so a watcher that immediately gathers or queries publishers
        // no longer sees this writer's retired endpoints.
        drop(retired_markers);
        state.ports = None;
        if had_pairs || had_markers {
            state.notify_change(&self.transport, &self.shared.change_notifies_sent);
        }
        state.change_ports = None;
    }
}

impl Drop for RmwGraphWriter {
    fn drop(&mut self) {
        self.retire();
    }
}

// ---------------------------------------------------------------------------
// Change watcher (writer -> watcher cross-process graph guard wake)
// ---------------------------------------------------------------------------

/// Background watcher on [`RMW_GRAPH_CHANGE_SERVICE_NAME`] that invokes a
/// callback whenever a remote [`RmwGraphWriter`] transitions its graph or
/// exits abruptly.
///
/// Blocks in `poll(2)` on Unix with a local shutdown doorbell (zero CPU in
/// steady state, immediate teardown on drop without waking other processes).
/// Drains every queued notification per wake so bursts coalesce into a single
/// callback invocation rather than a wake storm. On Linux (`pidfd_open`) and
/// macOS (`kqueue` `EVFILT_PROC` `NOTE_EXIT`), also monitors live remote writer
/// PIDs in the same kernel wait so abrupt publisher exits wake blocked
/// listeners immediately.
pub struct RmwGraphChangeWatcher {
    exit: Arc<AtomicBool>,
    #[cfg(unix)]
    shutdown: Option<Arc<crate::wake::Doorbell>>,
    wakes: Arc<AtomicU64>,
    join: Option<JoinHandle<()>>,
}

impl std::fmt::Debug for RmwGraphChangeWatcher {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RmwGraphChangeWatcher")
            .field("wakes", &self.wakes())
            .finish_non_exhaustive()
    }
}

/// Owns a change-service [`Listener`] and keeps [`LOCAL_WATCHERS`] accurate
/// across normal exit, thread-spawn failure, and unwind: decrements the
/// counter BEFORE dropping `listener` so
/// `number_of_listeners() >= local_watchers` always holds.
struct LocalWatcherGuard {
    transport: Arc<TransportManager>,
    node_id: u128,
    listener: Option<Listener<CerService>>,
}

impl LocalWatcherGuard {
    fn new(transport: Arc<TransportManager>, listener: Listener<CerService>) -> Self {
        let node_id = transport.node.id().value();
        add_local_watcher(node_id);
        Self {
            transport,
            node_id,
            listener: Some(listener),
        }
    }

    fn listener(&self) -> &Listener<CerService> {
        self.listener.as_ref().expect("listener live until drop")
    }
}

impl Drop for LocalWatcherGuard {
    fn drop(&mut self) {
        remove_local_watcher(self.node_id);
        self.listener = None;
    }
}

impl RmwGraphChangeWatcher {
    pub(crate) fn start<F>(transport: Arc<TransportManager>, on_change: F) -> TransportResult<Self>
    where
        F: Fn() + Send + 'static,
    {
        let service = open_change_service(&transport.node)?;
        let listener =
            service
                .listener_builder()
                .create()
                .map_err(|e| TransportError::Internal {
                    reason: format!(
                        "rmw graph registry: could not create the change listener: {e:?}"
                    ),
                })?;
        let guard = LocalWatcherGuard::new(transport, listener);

        let exit = Arc::new(AtomicBool::new(false));
        let wakes = Arc::new(AtomicU64::new(0));
        #[cfg(unix)]
        let shutdown = crate::wake::Doorbell::new().ok().map(Arc::new);

        let exit_t = Arc::clone(&exit);
        let wakes_t = Arc::clone(&wakes);
        #[cfg(unix)]
        let shutdown_t = shutdown.clone();

        let spawned = std::thread::Builder::new()
            .name("cer-rmw-gwatch".to_string())
            .spawn(move || {
                #[cfg(unix)]
                watch_loop(
                    &exit_t,
                    &guard.transport,
                    guard.listener(),
                    shutdown_t.as_deref(),
                    &wakes_t,
                    &on_change,
                );
                #[cfg(not(unix))]
                watch_loop_timed(&exit_t, guard.listener(), &wakes_t, &on_change);
                drop(guard);
            });

        match spawned {
            Ok(join) => Ok(Self {
                exit,
                #[cfg(unix)]
                shutdown,
                wakes,
                join: Some(join),
            }),
            Err(e) => Err(TransportError::Internal {
                reason: format!(
                    "rmw graph registry: could not spawn the change watcher thread: {e}"
                ),
            }),
        }
    }

    /// How many coalesced remote graph-change batches this watcher has
    /// observed and forwarded to its callback.
    #[must_use]
    pub fn wakes(&self) -> u64 {
        self.wakes.load(Ordering::Relaxed)
    }
}

impl Drop for RmwGraphChangeWatcher {
    fn drop(&mut self) {
        self.exit.store(true, Ordering::Release);
        #[cfg(unix)]
        if let Some(shutdown) = &self.shutdown {
            shutdown.ring();
        }
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

/// Live remote writer processes currently listed on
/// [`RMW_GRAPH_REGISTRY_SERVICE_NAME`], as `node_id -> pid`. Excludes this
/// process's own node/pid and nodes already reported `NodeState::Dead`.
#[cfg(any(target_os = "linux", target_os = "macos"))]
fn remote_writer_pids(node: &Node<CerService>, own_node_id: u128) -> BTreeMap<u128, libc::pid_t> {
    let Some(factory) = open_existing_registry_service(node) else {
        return BTreeMap::new();
    };
    let dead = dead_nodes(node.config());
    let own_pid = std::process::id();
    let mut live = BTreeMap::new();
    factory.dynamic_config().list_publishers(|details| {
        let node_id = details.node_id.value();
        if node_id == own_node_id || dead.contains(&node_id) {
            return CallbackProgression::Continue;
        }
        if let Ok(pid) = details.node_id.pid::<CerService>() {
            let raw = pid.value();
            if raw > 0 && raw as u32 != own_pid {
                live.insert(node_id, raw as libc::pid_t);
            }
        }
        CallbackProgression::Continue
    });
    live
}

/// macOS kernel process-exit monitor backed by a single `kqueue` fd
/// (`EVFILT_PROC` + `NOTE_EXIT` + `EV_ONESHOT`), directly pollable in
/// `FdWakeSet` with zero idle CPU.
#[cfg(target_os = "macos")]
struct ProcessExitMonitor {
    kq: std::os::unix::io::RawFd,
    watched: BTreeMap<u128, libc::pid_t>,
    dead_fired: BTreeSet<u128>,
}

#[cfg(target_os = "macos")]
impl ProcessExitMonitor {
    fn new() -> Option<Self> {
        // SAFETY: `kqueue` takes no pointers and returns a fresh fd or -1.
        let kq = unsafe { libc::kqueue() };
        if kq < 0 {
            return None;
        }
        // SAFETY: `kq` is a valid owned fd.
        unsafe {
            let flags = libc::fcntl(kq, libc::F_GETFD);
            if flags >= 0 {
                libc::fcntl(kq, libc::F_SETFD, flags | libc::FD_CLOEXEC);
            }
        }
        Some(Self {
            kq,
            watched: BTreeMap::new(),
            dead_fired: BTreeSet::new(),
        })
    }

    fn poll_fds(&self) -> [std::os::unix::io::RawFd; 1] {
        [self.kq]
    }

    /// Synchronize watched PIDs against `live_writers`. Returns `true` if any
    /// previously-watched writer is no longer listed or any newly-observed
    /// writer had already exited (`ESRCH`) before registration.
    fn sync(&mut self, live_writers: &BTreeMap<u128, libc::pid_t>) -> bool {
        let mut exited = false;
        self.dead_fired.retain(|id| live_writers.contains_key(id));
        let stale: Vec<(u128, libc::pid_t)> = self
            .watched
            .iter()
            .filter(|(id, _)| !live_writers.contains_key(id))
            .map(|(&id, &pid)| (id, pid))
            .collect();
        for (id, pid) in stale {
            self.watched.remove(&id);
            let ev = libc::kevent {
                ident: pid as libc::uintptr_t,
                filter: libc::EVFILT_PROC,
                flags: libc::EV_DELETE,
                fflags: 0,
                data: 0,
                udata: std::ptr::null_mut(),
            };
            // SAFETY: single stack `kevent` passed by pointer with count 1.
            unsafe {
                libc::kevent(self.kq, &ev, 1, std::ptr::null_mut(), 0, std::ptr::null());
            }
            exited = true;
        }
        for (&node_id, &pid) in live_writers {
            if pid <= 0 || self.watched.contains_key(&node_id) || self.dead_fired.contains(&node_id)
            {
                continue;
            }
            let ev = libc::kevent {
                ident: pid as libc::uintptr_t,
                filter: libc::EVFILT_PROC,
                flags: libc::EV_ADD | libc::EV_ONESHOT,
                fflags: libc::NOTE_EXIT,
                data: 0,
                udata: std::ptr::null_mut(),
            };
            // SAFETY: single stack `kevent` passed by pointer with count 1.
            let rc =
                unsafe { libc::kevent(self.kq, &ev, 1, std::ptr::null_mut(), 0, std::ptr::null()) };
            if rc == 0 {
                self.watched.insert(node_id, pid);
            } else if std::io::Error::last_os_error().raw_os_error() == Some(libc::ESRCH) {
                self.dead_fired.insert(node_id);
                exited = true;
            }
        }
        exited
    }

    /// Drain all queued `NOTE_EXIT` events without blocking. Returns the count
    /// of exited remote writer processes observed.
    fn drain_exits(&mut self) -> usize {
        let mut events: [libc::kevent; 16] = unsafe { std::mem::zeroed() };
        let zero = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        let mut total = 0usize;
        loop {
            // SAFETY: `events` is valid for `events.len()` entries; `zero` is non-blocking.
            let n = unsafe {
                libc::kevent(
                    self.kq,
                    std::ptr::null(),
                    0,
                    events.as_mut_ptr(),
                    events.len() as libc::c_int,
                    &zero,
                )
            };
            if n <= 0 {
                break;
            }
            for ev in &events[..n as usize] {
                let pid = ev.ident as libc::pid_t;
                let exited_ids: Vec<u128> = self
                    .watched
                    .iter()
                    .filter(|(_, &p)| p == pid)
                    .map(|(&id, _)| id)
                    .collect();
                for id in exited_ids {
                    self.watched.remove(&id);
                    self.dead_fired.insert(id);
                }
                total += 1;
            }
            if (n as usize) < events.len() {
                break;
            }
        }
        total
    }
}

#[cfg(target_os = "macos")]
impl Drop for ProcessExitMonitor {
    fn drop(&mut self) {
        // SAFETY: `kq` is owned exclusively by this monitor.
        unsafe {
            libc::close(self.kq);
        }
    }
}

/// Linux kernel process-exit monitor backed by `pidfd_open(2)` fds watched
/// directly in `FdWakeSet` (`poll(2)`), zero idle CPU.
#[cfg(target_os = "linux")]
struct ProcessExitMonitor {
    /// Ordered list of `(node_id, pidfd)` matching indices `2..` in `FdWakeSet`.
    watched: Vec<(u128, std::os::unix::io::RawFd)>,
    dead_fired: BTreeSet<u128>,
}

#[cfg(target_os = "linux")]
impl ProcessExitMonitor {
    fn new() -> Option<Self> {
        Some(Self {
            watched: Vec::new(),
            dead_fired: BTreeSet::new(),
        })
    }

    /// Synchronize watched `pidfd`s against `live_writers`. Returns
    /// `(fd_set_changed, exited)` where `exited` is `true` if any
    /// previously-watched writer is no longer listed or any newly-observed
    /// writer had already exited (`ESRCH`) before registration.
    fn sync(&mut self, live_writers: &BTreeMap<u128, libc::pid_t>) -> (bool, bool) {
        let mut changed = false;
        let mut exited = false;
        self.dead_fired.retain(|id| live_writers.contains_key(id));
        let mut idx = 0;
        while idx < self.watched.len() {
            let (node_id, fd) = self.watched[idx];
            if !live_writers.contains_key(&node_id) {
                self.watched.swap_remove(idx);
                // SAFETY: `fd` is owned exclusively by this monitor.
                unsafe {
                    libc::close(fd);
                }
                changed = true;
                exited = true;
            } else {
                idx += 1;
            }
        }
        for (&node_id, &pid) in live_writers {
            if pid <= 0
                || self.dead_fired.contains(&node_id)
                || self.watched.iter().any(|&(id, _)| id == node_id)
            {
                continue;
            }
            // SAFETY: `pidfd_open(pid, PIDFD_NONBLOCK)` takes scalar arguments
            // and returns a fresh fd or -1.
            let fd = unsafe {
                libc::syscall(
                    libc::SYS_pidfd_open,
                    pid as libc::c_long,
                    libc::PIDFD_NONBLOCK as libc::c_long,
                ) as std::os::unix::io::RawFd
            };
            if fd >= 0 {
                self.watched.push((node_id, fd));
                changed = true;
            } else if std::io::Error::last_os_error().raw_os_error() == Some(libc::ESRCH) {
                self.dead_fired.insert(node_id);
                exited = true;
            }
        }
        (changed, exited)
    }

    /// Consume fired indices `>= 2` from `FdWakeSet::fired()`, closing each
    /// exited `pidfd` so it cannot re-fire. Returns the number of exits.
    fn consume_fired(&mut self, fired: &[usize]) -> usize {
        let mut to_remove: Vec<usize> = fired
            .iter()
            .filter_map(|&fi| fi.checked_sub(2))
            .filter(|&i| i < self.watched.len())
            .collect();
        to_remove.sort_unstable();
        to_remove.dedup();
        let count = to_remove.len();
        for i in to_remove.into_iter().rev() {
            let (node_id, fd) = self.watched.remove(i);
            self.dead_fired.insert(node_id);
            // SAFETY: `fd` is owned exclusively by this monitor.
            unsafe {
                libc::close(fd);
            }
        }
        count
    }

    fn fds(&self) -> impl Iterator<Item = std::os::unix::io::RawFd> + '_ {
        self.watched.iter().map(|&(_, fd)| fd)
    }
}

#[cfg(target_os = "linux")]
impl Drop for ProcessExitMonitor {
    fn drop(&mut self) {
        for (_, fd) in self.watched.drain(..) {
            // SAFETY: each `fd` is owned exclusively by this monitor.
            unsafe {
                libc::close(fd);
            }
        }
    }
}

#[cfg(any(target_os = "linux", target_os = "macos"))]
fn startup_sync_exit_monitor(
    mon: &mut ProcessExitMonitor,
    wake_set: &mut crate::wake::FdWakeSet,
    live: &BTreeMap<u128, libc::pid_t>,
    exit: &AtomicBool,
    wakes: &AtomicU64,
    on_change: &(impl Fn() + Send),
) {
    #[cfg(target_os = "macos")]
    let startup_exited = {
        for fd in mon.poll_fds() {
            wake_set.watch(fd);
        }
        mon.sync(live)
    };
    #[cfg(target_os = "linux")]
    let startup_exited = {
        let (_, exited) = mon.sync(live);
        for fd in mon.fds() {
            wake_set.watch(fd);
        }
        exited
    };
    if startup_exited && !exit.load(Ordering::Acquire) {
        wakes.fetch_add(1, Ordering::Relaxed);
        on_change();
    }
}

#[cfg(unix)]
fn watch_loop(
    exit: &AtomicBool,
    transport: &TransportManager,
    listener: &Listener<CerService>,
    shutdown: Option<&crate::wake::Doorbell>,
    wakes: &AtomicU64,
    on_change: &(impl Fn() + Send),
) {
    let Some(shutdown) = shutdown else {
        watch_loop_timed(exit, listener, wakes, on_change);
        return;
    };
    use iceoryx2_bb_posix::file_descriptor::FileDescriptorBased;
    // SAFETY: `listener` stays live for the entire duration of `watch_loop` and
    // is never closed while watched by `wake_set`.
    let listener_fd = unsafe { listener.file_descriptor().native_handle() };
    let shutdown_fd = shutdown.poll_fd();
    #[cfg(any(target_os = "linux", target_os = "macos"))]
    let own_node_id = transport.node.id().value();
    #[cfg(not(any(target_os = "linux", target_os = "macos")))]
    let _ = transport;

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    let mut exit_monitor = ProcessExitMonitor::new();

    let mut wake_set = crate::wake::FdWakeSet::new();
    wake_set.watch(listener_fd);
    wake_set.watch(shutdown_fd);

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    if let Some(mon) = &mut exit_monitor {
        let live = remote_writer_pids(&transport.node, own_node_id);
        startup_sync_exit_monitor(mon, &mut wake_set, &live, exit, wakes, on_change);
    }

    let mut drain_failures = FailureRegimeLatch::new();

    while !exit.load(Ordering::Acquire) {
        let outcome = wake_set.wait(WATCHER_POLL_CAP);
        if exit.load(Ordering::Acquire) {
            break;
        }
        if outcome == crate::wake::FdWake::Fired {
            if wake_set.fired().contains(&1) {
                shutdown.drain();
                if exit.load(Ordering::Acquire) {
                    break;
                }
            }
            let listener_fired = wake_set.fired().contains(&0);
            let mut should_fire = false;

            // Consume pending exit notifications BEFORE refreshing `exit_monitor`
            // or rebuilding `wake_set`, so fired indices and queued `NOTE_EXIT`
            // events are never discarded.
            #[cfg(target_os = "macos")]
            if wake_set.fired().contains(&2) {
                if let Some(mon) = &mut exit_monitor {
                    if mon.drain_exits() > 0 {
                        should_fire = true;
                    }
                }
            }
            #[cfg(target_os = "linux")]
            if let Some(mon) = &mut exit_monitor {
                if mon.consume_fired(wake_set.fired()) > 0 {
                    wake_set.clear();
                    wake_set.watch(listener_fd);
                    wake_set.watch(shutdown_fd);
                    for fd in mon.fds() {
                        wake_set.watch(fd);
                    }
                    should_fire = true;
                }
            }

            if listener_fired {
                let mut change_drained = false;
                let backoff = apply_watch_drain_result(
                    listener.try_wait(|_| {}).map_err(|e| e.to_string()),
                    &mut drain_failures,
                    wakes,
                    || {
                        change_drained = true;
                    },
                );
                if backoff {
                    std::thread::sleep(WATCHER_ERROR_BACKOFF);
                    if exit.load(Ordering::Acquire) {
                        break;
                    }
                }
                // Refresh watched processes BEFORE calling `on_change()` so any
                // writer still alive when `on_change()` wakes the listener is
                // already armed in `exit_monitor` / `wake_set`, and any writer
                // that disappeared before `remote_writer_pids()` is reported.
                #[cfg(target_os = "macos")]
                if let Some(mon) = &mut exit_monitor {
                    if mon.drain_exits() > 0 {
                        should_fire = true;
                    }
                    let live = remote_writer_pids(&transport.node, own_node_id);
                    if mon.sync(&live) {
                        should_fire = true;
                    }
                }
                #[cfg(target_os = "linux")]
                if let Some(mon) = &mut exit_monitor {
                    let live = remote_writer_pids(&transport.node, own_node_id);
                    let (changed, exited) = mon.sync(&live);
                    if changed {
                        wake_set.clear();
                        wake_set.watch(listener_fd);
                        wake_set.watch(shutdown_fd);
                        for fd in mon.fds() {
                            wake_set.watch(fd);
                        }
                    }
                    if exited {
                        should_fire = true;
                    }
                }
                if change_drained {
                    // `apply_watch_drain_result` already incremented `wakes` for
                    // this batch; coalesce any exit observed in the same pass
                    // into this single `on_change()` invocation.
                    should_fire = false;
                    on_change();
                }
            }
            if should_fire {
                wakes.fetch_add(1, Ordering::Relaxed);
                on_change();
            }
        }
    }
}

fn watch_loop_timed(
    exit: &AtomicBool,
    listener: &Listener<CerService>,
    wakes: &AtomicU64,
    on_change: &(impl Fn() + Send),
) {
    let mut wait_failures = FailureRegimeLatch::new();
    while !exit.load(Ordering::Acquire) {
        let result = listener
            .timed_wait(|_| {}, WATCHER_FALLBACK_POLL)
            .map_err(|e| e.to_string());
        if exit.load(Ordering::Acquire) {
            break;
        }
        let backoff = apply_watch_drain_result(result, &mut wait_failures, wakes, on_change);
        if backoff {
            std::thread::sleep(WATCHER_ERROR_BACKOFF);
        }
    }
}

/// Until told to exit: wait for a doorbell ring or one
/// [`RMW_GRAPH_REPUBLISH_INTERVAL`], then send the current snapshot again.
fn pump_loop(exit: &AtomicBool, shared: &WriterShared, doorbell: Option<Listener<CerService>>) {
    let mut wait_failures = FailureRegimeLatch::new();
    while !exit.load(Ordering::Relaxed) {
        let rang = match doorbell.as_ref() {
            Some(listener) => match listener.timed_wait(|_| {}, RMW_GRAPH_REPUBLISH_INTERVAL) {
                Ok(rings) => {
                    shared.rings_answered.fetch_add(rings, Ordering::Relaxed);
                    report_recovery(&mut wait_failures, "doorbell_wait");
                    rings > 0
                }
                Err(e) => {
                    report_failure(&mut wait_failures, "doorbell_wait", &e.to_string());
                    // A failing wait returns at once; sleep so it cannot spin.
                    std::thread::sleep(RMW_GRAPH_REPUBLISH_INTERVAL);
                    false
                }
            },
            None => {
                std::thread::sleep(RMW_GRAPH_REPUBLISH_INTERVAL);
                false
            }
        };
        if exit.load(Ordering::Relaxed) {
            return;
        }
        let mut state = shared.lock();
        if rang || !state.timed_sends_held {
            state.publish();
        }
    }
}

// ---------------------------------------------------------------------------
// Gather
// ---------------------------------------------------------------------------

// Process-wide, because a ROS tool can gather about ten times a second and a
// latch per gather would log on every call.
//
// A gather that cannot open or ring the doorbell.
static GATHER_DOORBELL_FAILURES: Mutex<FailureRegimeLatch> = Mutex::new(FailureRegimeLatch::new());
// Both refused frame kinds (`decode` and `writer_id`).
static MALFORMED_FAILURES: Mutex<FailureRegimeLatch> = Mutex::new(FailureRegimeLatch::new());
static RECEIVE_FAILURES: Mutex<FailureRegimeLatch> = Mutex::new(FailureRegimeLatch::new());
static NODE_LIST_FAILURES: Mutex<FailureRegimeLatch> = Mutex::new(FailureRegimeLatch::new());
static PUBLISHER_LOOKUP_FAILURES: Mutex<FailureRegimeLatch> = Mutex::new(FailureRegimeLatch::new());

/// `(publisher_id, owner_node_id)` of every publisher on the supplied service.
fn listed_writers(factory: &PortFactory<CerService, [u8], ()>) -> Vec<(u128, u128)> {
    let mut listed = Vec::new();
    factory.dynamic_config().list_publishers(|details| {
        listed.push((details.publisher_id.value(), details.node_id.value()));
        CallbackProgression::Continue
    });
    listed
}

/// Requested QoS plus the queue depth Cerulion actually provisioned for an
/// endpoint.
///
/// A `TRANSIENT_LOCAL` publisher's depth is clamped and its subscriber queue
/// ceiling raised. Each subscription has its own bounded port. Endpoint info
/// queries serve [`Self::provisioned_depth`] rather than echoing
/// [`Self::requested_depth`].
///
/// Only depth carries a provisioned value. The other three axes describe the
/// request.
///
/// The JSON field names are part of the publisher marker's versioned attribute
/// format.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct QosSnapshot {
    /// `rmw_qos_reliability_policy_t` value, as REQUESTED.
    pub reliability: u32,
    /// `rmw_qos_durability_policy_t` value, as REQUESTED.
    pub durability: u32,
    /// `rmw_qos_history_policy_t` value, as REQUESTED.
    pub history: u32,
    /// Requested depth. Never substitute this for [`Self::provisioned_depth`].
    pub requested_depth: usize,
    /// The queue depth Cerulion actually provisioned for this endpoint:
    ///
    /// - PUBLISHER: the clamped retained history (`TRANSIENT_LOCAL` /
    ///   `BEST_AVAILABLE` clamped to the transport cap; `VOLATILE` is 0), not
    ///   the topic's `subscriber_max_buffer_size` ceiling.
    /// - SUBSCRIPTION: the live port buffer, independent of retained history.
    ///
    /// This is what `rmw_get_{publishers,subscriptions}_info_by_topic`
    /// reports. `rmw_subscription_get_actual_qos` reports the same port depth.
    pub provisioned_depth: usize,
}

/// One publisher or subscription endpoint on a topic, backing
/// `rmw_get_{publishers,subscriptions}_info_by_topic`.
#[derive(Clone)]
pub struct EndpointRecord {
    /// Owning node's name.
    pub node_name: String,
    /// Owning node's namespace.
    pub node_namespace: String,
    /// The topic's ROS graph type name ("pkg/msg/Name").
    pub type_name: String,
    /// Entity gid (== `rmw_get_gid_for_publisher` for a publisher).
    pub endpoint_gid: [u8; 16],
    /// QoS the endpoint was created with.
    pub qos: QosSnapshot,
}

type PublisherMarker = iceoryx2::service::port_factory::event::PortFactory<CerService>;

const PUBLISHER_MARKER_PREFIX: &str = "/__cerulion/rmw_publisher/v1/";

fn publisher_marker_name(id: u128) -> TransportResult<ServiceName> {
    service_name(&format!("{PUBLISHER_MARKER_PREFIX}{id:032x}"))
}

fn data_service_name(topic: &str) -> TransportResult<ServiceName> {
    const SUFFIX: &[u8] = b"/data";
    let total = topic.len().saturating_add(SUFFIX.len());
    let mut buf = [0u8; 512];
    if total <= buf.len() {
        buf[..topic.len()].copy_from_slice(topic.as_bytes());
        buf[topic.len()..total].copy_from_slice(SUFFIX);
        if let Ok(name) = std::str::from_utf8(&buf[..total]) {
            return service_name(name);
        }
    }
    Err(TransportError::Internal {
        reason: format!("rmw publisher discovery: invalid topic service name '{topic}/data'"),
    })
}

fn parse_publisher_marker_id(service_name: &str) -> Option<u128> {
    let hex = service_name.strip_prefix(PUBLISHER_MARKER_PREFIX)?;
    if hex.len() != 32
        || !hex
            .bytes()
            .all(|b| b.is_ascii_digit() || matches!(b, b'a'..=b'f'))
    {
        return None;
    }
    u128::from_str_radix(hex, 16).ok()
}

fn publisher_error(reason: impl std::fmt::Debug) -> TransportError {
    TransportError::Internal {
        reason: format!("rmw publisher discovery: {reason:?}"),
    }
}

/// Stack capacity for live remote `(publisher_id, owner_node_id)` pairs
/// collected during a publisher lookup. Topics with more simultaneous remote
/// publishers than this fall back to a non-allocating re-scan via
/// `Service::list_publish_subscribe_publishers`.
#[cfg(iceoryx2_list_publish_subscribe_publishers)]
const STACK_PUBLISHER_PORT_CAP: usize = 64;

fn is_alive_data_node(data_nodes: &[NodeState<CerService>], node_id: u128) -> bool {
    data_nodes
        .iter()
        .any(|state| matches!(state, NodeState::Alive(node) if node.id().value() == node_id))
}

struct PublisherMarkerRef<'a> {
    endpoint_gid: [u8; 16],
    node_name: &'a str,
    node_namespace: &'a str,
    type_name: &'a str,
    qos: QosSnapshot,
}

fn parse_publisher_marker<'a, F>(
    details: &'a iceoryx2::service::ServiceDetails<CerService>,
    topic: &str,
    own_node_id: u128,
    data_nodes: &[NodeState<CerService>],
    mut owns_publisher_port: F,
) -> TransportResult<Option<PublisherMarkerRef<'a>>>
where
    F: FnMut(u128, u128) -> TransportResult<bool>,
{
    use iceoryx2::service::static_config::messaging_pattern::MessagingPattern;
    if !matches!(
        details.static_details.messaging_pattern(),
        MessagingPattern::Event(_)
    ) {
        return Ok(None);
    }
    let Some(id) = parse_publisher_marker_id(details.static_details.name().as_str()) else {
        return Ok(None);
    };
    let Some(dynamic) = details.dynamic_details.as_ref() else {
        return Ok(None);
    };
    let [NodeState::Alive(view)] = dynamic.nodes.as_slice() else {
        return Ok(None);
    };
    let owner = view.id().value();
    if owner == own_node_id {
        return Ok(None);
    }
    if !is_alive_data_node(data_nodes, owner) {
        return Ok(None);
    }
    let attributes = details.static_details.attributes();
    let field = |key: &str| -> Option<&'a str> {
        let key = key.try_into().ok()?;
        if attributes.number_of_key_values(&key) != 1 {
            return None;
        }
        let value = attributes.key_value(&key, 0)?;
        let text = std::str::from_utf8(value.as_bytes()).ok()?;
        if text.contains('\0') {
            return None;
        }
        Some(text)
    };
    if field("topic") != Some(topic) {
        return Ok(None);
    }
    if !owns_publisher_port(id, owner)? {
        return Ok(None);
    }
    let Some(node_name) = field("name") else {
        return Ok(None);
    };
    let Some(node_namespace) = field("namespace") else {
        return Ok(None);
    };
    let Some(type_name) = field("type") else {
        return Ok(None);
    };
    let Some(qos_raw) = field("qos") else {
        return Ok(None);
    };
    let Ok(qos) = serde_json::from_str::<QosSnapshot>(qos_raw) else {
        return Ok(None);
    };
    Ok(Some(PublisherMarkerRef {
        endpoint_gid: id.to_le_bytes(),
        node_name,
        node_namespace,
        type_name,
        qos,
    }))
}

/// Test seam for proving the marker inclusion predicate allocates no heap
/// memory on real iceoryx2 service details.
#[cfg(any(test, feature = "test-helpers"))]
#[must_use]
pub fn matches_publisher_marker_for_test(
    details: &iceoryx2::service::ServiceDetails<CerService>,
    topic: &str,
    own_node_id: u128,
    data_nodes: &[NodeState<CerService>],
    data_publishers: &[(u128, u128)],
) -> bool {
    parse_publisher_marker(details, topic, own_node_id, data_nodes, |id, owner| {
        Ok(data_publishers.contains(&(id, owner)))
    })
    .ok()
    .flatten()
    .is_some()
}

impl RmwGraphWriter {
    /// Keep the ROS identity beside the publisher's data port. A versioned
    /// marker leaves the topic registry wire format unchanged. Readers never
    /// open the marker, so they cannot keep it alive past publisher destroy.
    pub fn advertise_publisher(&self, topic: &str, record: &EndpointRecord) -> TransportResult<()> {
        let id = u128::from_le_bytes(record.endpoint_gid);
        let qos = serde_json::to_string(&record.qos).map_err(publisher_error)?;
        let mut attributes = AttributeSpecifier::new();
        for (key, text) in [
            ("topic", topic),
            ("type", record.type_name.as_str()),
            ("name", record.node_name.as_str()),
            ("namespace", record.node_namespace.as_str()),
            ("qos", &qos),
        ] {
            attributes = attributes
                .define(
                    &key.try_into().map_err(publisher_error)?,
                    &text.try_into().map_err(publisher_error)?,
                )
                .map_err(publisher_error)?;
        }
        let marker = self
            .transport
            .node
            .service_builder(&publisher_marker_name(id)?)
            .event()
            .event_id_max_value(super::CERULION_MAX_EVENT_ID)
            .max_nodes(1)
            .create_with_attributes(&attributes)
            .map_err(publisher_error)?;
        self.publisher_markers
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .insert(id, marker);
        Ok(())
    }

    /// Withdraw even when a loan keeps the data port alive after destroy.
    pub fn withdraw_publisher(&self, gid: [u8; 16]) {
        self.publisher_markers
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .remove(&u128::from_le_bytes(gid));
    }

    /// Append live remote publishers on `topic`, sorted by `endpoint_gid`,
    /// without opening `{topic}/data` or joining its node slots.
    ///
    /// # Errors
    ///
    /// Returns an error if service inspection or listing fails. Absence of
    /// `{topic}/data` is a legitimate empty result (`Ok(())`).
    pub fn append_remote_publishers(
        &self,
        topic: &str,
        records: &mut Vec<EndpointRecord>,
    ) -> TransportResult<()> {
        let start = records.len();
        let outcome = self.visit_remote_publishers(topic, |marker| {
            records.push(EndpointRecord {
                node_name: marker.node_name.to_owned(),
                node_namespace: marker.node_namespace.to_owned(),
                type_name: marker.type_name.to_owned(),
                endpoint_gid: marker.endpoint_gid,
                qos: marker.qos,
            });
        });
        match outcome {
            Ok(()) => {
                records[start..].sort_unstable_by_key(|record| record.endpoint_gid);
                report_recovery(
                    &mut lock_regime_latch(&PUBLISHER_LOOKUP_FAILURES),
                    "publisher lookup",
                );
                Ok(())
            }
            Err(error) => {
                records.truncate(start);
                report_failure(
                    &mut lock_regime_latch(&PUBLISHER_LOOKUP_FAILURES),
                    "publisher lookup",
                    &error.to_string(),
                );
                Err(error)
            }
        }
    }

    /// Count live remote publishers on `topic` using the exact same inclusion
    /// rules as [`Self::append_remote_publishers`], without constructing owned
    /// [`EndpointRecord`]s or strings.
    ///
    /// # Errors
    ///
    /// Returns an error if service inspection or listing fails. Absence of
    /// `{topic}/data` is a legitimate empty result (`Ok(0)`).
    pub fn count_remote_publishers(&self, topic: &str) -> TransportResult<usize> {
        let mut count = 0usize;
        let outcome = self.visit_remote_publishers(topic, |_| {
            count += 1;
        });
        match outcome {
            Ok(()) => {
                report_recovery(
                    &mut lock_regime_latch(&PUBLISHER_LOOKUP_FAILURES),
                    "publisher lookup",
                );
                Ok(count)
            }
            Err(error) => {
                report_failure(
                    &mut lock_regime_latch(&PUBLISHER_LOOKUP_FAILURES),
                    "publisher lookup",
                    &error.to_string(),
                );
                Err(error)
            }
        }
    }

    fn visit_remote_publishers<F>(&self, topic: &str, mut on_match: F) -> TransportResult<()>
    where
        F: FnMut(PublisherMarkerRef<'_>),
    {
        use iceoryx2::service::{messaging_pattern::MessagingPattern, Service};
        let node = &self.transport.node;
        let own_node_id = node.id().value();
        let data_name = data_service_name(topic)?;
        let Some(data_details) = CerService::details(
            &data_name,
            node.config(),
            MessagingPattern::PublishSubscribe,
        )
        .map_err(publisher_error)?
        else {
            return Ok(());
        };
        let Some(dynamic) = data_details.dynamic_details else {
            return Ok(());
        };
        let has_remote_alive = dynamic.nodes.iter().any(
            |state| matches!(state, NodeState::Alive(view) if view.id().value() != own_node_id),
        );
        if !has_remote_alive {
            return Ok(());
        }

        #[cfg(iceoryx2_list_publish_subscribe_publishers)]
        let (stack_pubs, stack_len, overflowed) = {
            let mut stack_pubs = [(0u128, 0u128); STACK_PUBLISHER_PORT_CAP];
            let mut stack_len = 0usize;
            let mut overflowed = false;
            let exists = CerService::list_publish_subscribe_publishers(
                &data_name,
                node.config(),
                |pub_details| {
                    let owner_id = pub_details.node_id.value();
                    if owner_id == own_node_id || !is_alive_data_node(&dynamic.nodes, owner_id) {
                        return CallbackProgression::Continue;
                    }
                    let pair = (pub_details.publisher_id.value(), owner_id);
                    if stack_len < STACK_PUBLISHER_PORT_CAP {
                        stack_pubs[stack_len] = pair;
                        stack_len += 1;
                    } else {
                        overflowed = true;
                    }
                    CallbackProgression::Continue
                },
            )
            .map_err(publisher_error)?;
            if !exists || stack_len == 0 {
                return Ok(());
            }
            (stack_pubs, stack_len, overflowed)
        };

        let mut lookup_error: Option<TransportError> = None;
        CerService::list(node.config(), |details| {
            let parsed = parse_publisher_marker(
                &details,
                topic,
                own_node_id,
                &dynamic.nodes,
                |pub_id, owner_id| {
                    #[cfg(iceoryx2_list_publish_subscribe_publishers)]
                    {
                        if stack_pubs[..stack_len].contains(&(pub_id, owner_id)) {
                            return Ok(true);
                        }
                        if !overflowed {
                            return Ok(false);
                        }
                        let mut found = false;
                        let exists = CerService::list_publish_subscribe_publishers(
                            &data_name,
                            node.config(),
                            |pub_details| {
                                if pub_details.publisher_id.value() == pub_id
                                    && pub_details.node_id.value() == owner_id
                                {
                                    found = true;
                                    CallbackProgression::Stop
                                } else {
                                    CallbackProgression::Continue
                                }
                            },
                        )
                        .map_err(publisher_error)?;
                        Ok(exists && found)
                    }
                    #[cfg(not(iceoryx2_list_publish_subscribe_publishers))]
                    {
                        // Without `Service::list_publish_subscribe_publishers`,
                        // we cannot prove that `owner_id` owns publisher port
                        // `pub_id` on `{topic}/data` without joining the
                        // service; fail closed rather than trust an unverified
                        // marker.
                        let _ = (pub_id, owner_id);
                        Ok(false)
                    }
                },
            );
            match parsed {
                Ok(Some(marker)) => {
                    on_match(marker);
                    CallbackProgression::Continue
                }
                Ok(None) => CallbackProgression::Continue,
                Err(err) => {
                    lookup_error = Some(err);
                    CallbackProgression::Stop
                }
            }
        })
        .map_err(publisher_error)?;
        if let Some(err) = lookup_error {
            return Err(err);
        }
        Ok(())
    }
}

/// The ids of the nodes iceoryx2 reports `Dead`. Reads only; never reaps.
fn dead_nodes(config: &iceoryx2::config::Config) -> BTreeSet<u128> {
    let mut dead = BTreeSet::new();
    let listed = Node::<CerService>::list(config, |state| {
        if let NodeState::Dead(view) = &state {
            dead.insert(view.id().value());
        }
        CallbackProgression::Continue
    });
    match listed {
        Ok(()) => report_recovery(&mut lock_regime_latch(&NODE_LIST_FAILURES), "node_list"),
        Err(e) => report_failure(
            &mut lock_regime_latch(&NODE_LIST_FAILURES),
            "node_list",
            &format!("{e:?}"),
        ),
    }
    dead
}

/// What one drain pass took from the queue.
struct Drained {
    /// Frames refused: frames that fail to decode, and frames whose writer id
    /// is not the id of the publisher that sent them.
    malformed: usize,
    /// Whether the pass brought a frame of a writer that had not yet
    /// delivered a whole generation: a new part, or a repeat of one held.
    progress: bool,
}

/// Drain at most one queue of frames into `fold`.
fn drain_into(
    subscriber: &Subscriber<CerService, [u8], ()>,
    fold: &mut RmwGraphGatherFold,
) -> Drained {
    let mut malformed = 0usize;
    let mut progress = false;
    for _ in 0..RMW_GRAPH_QUEUE_DEPTH {
        match subscriber.receive() {
            Ok(Some(sample)) => match decode_frame(sample.payload()) {
                // A frame speaks only for the publisher that sent it, so no
                // peer can replace or settle another writer's snapshot.
                Ok(frame) if frame.writer_id != sample.header().publisher_id().value() => {
                    malformed += 1;
                    report_failure(
                        &mut lock_regime_latch(&MALFORMED_FAILURES),
                        "writer_id",
                        "frame writer id is not its publisher id",
                    );
                }
                Ok(frame) => {
                    let was_whole = fold.is_writer_complete(frame.writer_id);
                    progress |= fold.ingest(frame) || !was_whole;
                }
                Err(e) => {
                    malformed += 1;
                    report_failure(
                        &mut lock_regime_latch(&MALFORMED_FAILURES),
                        "decode",
                        &e.to_string(),
                    );
                }
            },
            Ok(None) => break,
            Err(e) => {
                report_failure(
                    &mut lock_regime_latch(&RECEIVE_FAILURES),
                    "receive",
                    &e.to_string(),
                );
                return Drained {
                    malformed,
                    progress,
                };
            }
        }
    }
    report_recovery(&mut lock_regime_latch(&RECEIVE_FAILURES), "receive");
    Drained {
        malformed,
        progress,
    }
}

/// What a gather that has not settled does before its next drain pass:
/// whether it rings the doorbell first, and how long it pauses.
///
/// `progress` is whether the pass that just ended brought a frame of a writer
/// that was not whole (see [`Drained`]), `since_ring` the time since the last
/// ring, and `since_progress` the time since the last pass with progress
/// (`None` before the first). A pass with progress rings again, so a writer
/// whose snapshot needs many sends is paced by its own answers. Without
/// progress a ring goes out once per [`GATHER_POLL`], as for a writer that
/// does not answer. The pause is [`GATHER_STREAM_POLL`] while progress was
/// made within the last [`GATHER_POLL`],
/// else [`GATHER_POLL`]. A ring goes out at most once per drain pass, so a
/// reader queue still holds every send that reaches it between two drains
/// (see [`send_budget`]).
fn next_pass(
    progress: bool,
    since_ring: Duration,
    since_progress: Option<Duration>,
) -> (bool, Duration) {
    let ring = progress || since_ring >= GATHER_POLL;
    let streaming = since_progress.is_some_and(|d| d < GATHER_POLL);
    let pause = if streaming {
        GATHER_STREAM_POLL
    } else {
        GATHER_POLL
    };
    (ring, pause)
}

/// The reader's doorbell notifier for one gather. Without one the gather
/// still hears each writer's interval send, only later.
fn open_gather_notifier(node: &Node<CerService>) -> Option<Notifier<CerService>> {
    let notifier = open_doorbell_service(node).and_then(|service| {
        service
            .notifier_builder()
            .create()
            .map_err(|e| TransportError::Internal {
                reason: format!("rmw graph registry: could not create a gather notifier: {e:?}"),
            })
    });
    match notifier {
        Ok(notifier) => Some(notifier),
        Err(e) => {
            report_failure(
                &mut lock_regime_latch(&GATHER_DOORBELL_FAILURES),
                "gather_doorbell",
                &e.to_string(),
            );
            None
        }
    }
}

/// Gather one snapshot from every other live writer on `node`'s namespace.
/// See the module docs for the verdict.
pub(crate) fn gather_from_node(
    node: &Node<CerService>,
    own_writer: Option<u128>,
    window: RmwGraphGatherWindow,
) -> TransportResult<RmwGraphGather> {
    let settled_empty = || RmwGraphGather {
        topics: BTreeMap::new(),
        completeness: GatherCompleteness::Settled,
    };
    let factory = open_registry_service(node)?;
    let listed = listed_writers(&factory);
    if required_writers(&listed, &BTreeSet::new(), own_writer).is_empty() {
        return Ok(settled_empty());
    }
    let dead = dead_nodes(node.config());
    let mut required = required_writers(&listed, &dead, own_writer);
    if required.is_empty() {
        return Ok(settled_empty());
    }
    let subscriber =
        factory
            .subscriber_builder()
            .create()
            .map_err(|e| TransportError::Internal {
                reason: format!(
                    "rmw graph registry: could not create the gather subscriber: {e:?}"
                ),
            })?;
    let bell = open_gather_notifier(node);
    let mut fold = RmwGraphGatherFold::new();
    let mut malformed = 0usize;
    let started = Instant::now();
    let mut ring = true;
    let mut rung_at = started;
    let mut progress_at: Option<Instant> = None;
    loop {
        if let (true, Some(bell)) = (ring, &bell) {
            rung_at = Instant::now();
            match bell.notify() {
                Ok(_) => report_recovery(
                    &mut lock_regime_latch(&GATHER_DOORBELL_FAILURES),
                    "gather_doorbell",
                ),
                Err(e) => report_failure(
                    &mut lock_regime_latch(&GATHER_DOORBELL_FAILURES),
                    "gather_doorbell",
                    &format!("{e:?}"),
                ),
            }
        }
        let drained = drain_into(&subscriber, &mut fold);
        malformed += drained.malformed;
        required = required_writers(&listed_writers(&factory), &dead, own_writer);
        let now = Instant::now();
        if drained.progress {
            progress_at = Some(now);
        }
        let time_left = window.time_left(now - started, progress_at.map(|at| now - at));
        if fold.is_settled(&required) || time_left.is_zero() {
            break;
        }
        let (ring_next, pause) = next_pass(
            drained.progress,
            now - rung_at,
            progress_at.map(|at| now - at),
        );
        ring = ring_next;
        std::thread::sleep(pause.min(time_left));
    }
    let gather = fold.finish(&required);
    if gather.completeness.is_settled() && malformed == 0 {
        report_recovery(&mut lock_regime_latch(&MALFORMED_FAILURES), "frames");
    }
    Ok(gather)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid_header_with(patch: impl FnOnce(&mut [u8])) -> Vec<u8> {
        let mut bytes = vec![0u8; RMW_GRAPH_HEADER_LEN];
        bytes[0..2].copy_from_slice(&RMW_GRAPH_MAGIC);
        bytes[OFF_VERSION] = RMW_GRAPH_VERSION;
        bytes[OFF_WRITER_ID..OFF_WRITER_ID + 16].copy_from_slice(&1u128.to_le_bytes());
        bytes[OFF_GENERATION..OFF_GENERATION + 4].copy_from_slice(&1u32.to_le_bytes());
        bytes[OFF_PART_COUNT..OFF_PART_COUNT + 2].copy_from_slice(&1u16.to_le_bytes());
        patch(&mut bytes);
        bytes
    }

    fn one_entry_wire(topic: &[u8], type_name: &[u8]) -> Vec<u8> {
        let mut buf = valid_header_with(|b| {
            b[OFF_ENTRY_COUNT..OFF_ENTRY_COUNT + 2].copy_from_slice(&1u16.to_le_bytes());
        });
        buf.extend_from_slice(&(topic.len() as u16).to_le_bytes());
        buf.extend_from_slice(&(type_name.len() as u16).to_le_bytes());
        buf.extend_from_slice(topic);
        buf.extend_from_slice(type_name);
        buf
    }

    fn make_frame(
        writer_id: u128,
        generation: u32,
        part_index: u16,
        part_count: u16,
        entries: &[(&str, &str)],
    ) -> RmwGraphFrame {
        RmwGraphFrame {
            writer_id,
            generation,
            part_index,
            part_count,
            entries: entries
                .iter()
                .map(|&(topic, type_name)| RmwGraphEntry {
                    topic: topic.to_string(),
                    type_name: type_name.to_string(),
                })
                .collect(),
        }
    }

    fn range_vec(a: usize, b: usize) -> Vec<usize> {
        (a..b).collect()
    }

    fn topic_map(rows: &[(&str, &[&str])]) -> BTreeMap<String, BTreeSet<String>> {
        rows.iter()
            .map(|&(t, tys)| (t.to_string(), tys.iter().map(|&s| s.to_string()).collect()))
            .collect()
    }

    #[test]
    fn service_names_carry_no_data_suffix() {
        assert!(!RMW_GRAPH_REGISTRY_SERVICE_NAME.ends_with("/data"));
        assert!(!RMW_GRAPH_DOORBELL_SERVICE_NAME.ends_with("/data"));
        assert!(!RMW_GRAPH_CHANGE_SERVICE_NAME.ends_with("/data"));
        assert_ne!(
            RMW_GRAPH_REGISTRY_SERVICE_NAME,
            RMW_GRAPH_DOORBELL_SERVICE_NAME
        );
        assert_ne!(
            RMW_GRAPH_REGISTRY_SERVICE_NAME,
            RMW_GRAPH_CHANGE_SERVICE_NAME
        );
        assert_ne!(
            RMW_GRAPH_DOORBELL_SERVICE_NAME,
            RMW_GRAPH_CHANGE_SERVICE_NAME
        );
    }

    #[test]
    fn should_notify_remote_watchers_skips_when_no_foreign_listener_exists() {
        // (total_listeners, local_watchers) -> should_notify
        let rows = [
            ((0, 0), false),
            ((1, 1), false),
            ((0, 1), false),
            ((1, 0), true),
            ((2, 1), true),
            ((5, 1), true),
        ];
        for ((total, local), expected) in rows {
            assert_eq!(
                should_notify_remote_watchers(total, local),
                expected,
                "total={total} local={local}"
            );
        }
    }

    #[test]
    fn parse_publisher_marker_id_accepts_canonical_hex_and_rejects_malformed() {
        let id = 0x0123_4567_89ab_cdef_fedc_ba98_7654_3210u128;
        assert_eq!(
            parse_publisher_marker_id(&format!("{PUBLISHER_MARKER_PREFIX}{id:032x}")),
            Some(id)
        );
        assert_eq!(
            parse_publisher_marker_id(&format!("{PUBLISHER_MARKER_PREFIX}{id:032X}")),
            None,
            "uppercase hex is not canonical"
        );
        assert_eq!(
            parse_publisher_marker_id(&format!("{PUBLISHER_MARKER_PREFIX}0123")),
            None,
            "short hex rejected"
        );
        assert_eq!(
            parse_publisher_marker_id("/other/0123456789abcdeffedcba9876543210"),
            None,
            "wrong prefix rejected"
        );
        assert_eq!(
            parse_publisher_marker_id(&format!(
                "{PUBLISHER_MARKER_PREFIX}zzzzzzzzzzzzzzzzzzzzzzzzzzzzzzzz"
            )),
            None,
            "non-hex rejected"
        );
    }

    #[test]
    fn change_notify_and_watch_drain_error_arms_latch_and_recover() {
        let mut notify_latch = FailureRegimeLatch::new();
        let sent = AtomicU64::new(0);
        apply_change_notify_result(
            Err("injected notify error".into()),
            &mut notify_latch,
            &sent,
        );
        apply_change_notify_result(
            Err("injected notify error".into()),
            &mut notify_latch,
            &sent,
        );
        assert_eq!(sent.load(Ordering::Relaxed), 0);
        assert_eq!(notify_latch.total_failures(), 2);
        assert!(notify_latch.is_failing());

        apply_change_notify_result(Ok(()), &mut notify_latch, &sent);
        assert_eq!(sent.load(Ordering::Relaxed), 1);
        assert!(!notify_latch.is_failing());
        assert_eq!(notify_latch.total_failures(), 2);

        let mut drain_latch = FailureRegimeLatch::new();
        let wakes = AtomicU64::new(0);
        let callbacks = AtomicU64::new(0);
        let cb = || {
            callbacks.fetch_add(1, Ordering::Relaxed);
        };
        assert!(
            apply_watch_drain_result(
                Err("injected drain error".into()),
                &mut drain_latch,
                &wakes,
                &cb
            ),
            "drain error must request backoff"
        );
        assert_eq!(wakes.load(Ordering::Relaxed), 0);
        assert_eq!(callbacks.load(Ordering::Relaxed), 0);
        assert!(drain_latch.is_failing());
        assert_eq!(drain_latch.total_failures(), 1);

        assert!(
            !apply_watch_drain_result(Ok(0), &mut drain_latch, &wakes, &cb),
            "zero-event drain recovers without invoking callback"
        );
        assert!(!drain_latch.is_failing());
        assert_eq!(wakes.load(Ordering::Relaxed), 0);
        assert_eq!(callbacks.load(Ordering::Relaxed), 0);

        assert!(
            !apply_watch_drain_result(Ok(5), &mut drain_latch, &wakes, &cb),
            "batched events coalesce to one wake and one callback"
        );
        assert_eq!(wakes.load(Ordering::Relaxed), 1);
        assert_eq!(callbacks.load(Ordering::Relaxed), 1);
    }

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    #[test]
    fn process_exit_monitor_handles_esrch_invalid_pid_and_pruning() {
        let mut mon = ProcessExitMonitor::new().expect("create ProcessExitMonitor");

        // 1. Spawn and reap a short-lived child so its PID is guaranteed dead (ESRCH).
        let mut child = std::process::Command::new("true")
            .spawn()
            .expect("spawn true");
        let dead_pid = child.id() as libc::pid_t;
        assert!(child.wait().expect("reap true").success());

        let dead_map = BTreeMap::from([(1001u128, dead_pid)]);
        #[cfg(target_os = "macos")]
        let already_exited = mon.sync(&dead_map);
        #[cfg(target_os = "linux")]
        let (_, already_exited) = mon.sync(&dead_map);
        assert!(
            already_exited,
            "sync must report already_exited on ESRCH for a dead PID"
        );
        assert!(mon.dead_fired.contains(&1001));

        // Second sync for the same dead node_id must NOT re-fire.
        #[cfg(target_os = "macos")]
        let second_exited = mon.sync(&dead_map);
        #[cfg(target_os = "linux")]
        let (_, second_exited) = mon.sync(&dead_map);
        assert!(
            !second_exited,
            "dead_fired must suppress duplicate ESRCH wakes for the same node_id"
        );

        // 2. Invalid PID (-1 -> EINVAL / non-ESRCH): degrades cleanly without
        //    reporting an exit or polluting watched/dead_fired.
        let invalid_map = BTreeMap::from([(2002u128, -1 as libc::pid_t)]);
        #[cfg(target_os = "macos")]
        let invalid_exited = mon.sync(&invalid_map);
        #[cfg(target_os = "linux")]
        let (_, invalid_exited) = mon.sync(&invalid_map);
        assert!(!invalid_exited);
        assert!(!mon.dead_fired.contains(&2002));

        // 3. Live PID registration and pruning when the writer leaves:
        //    removing a previously-watched writer reports an exit once and
        //    does not re-fire on subsequent empty syncs.
        let live_pid = std::process::id() as libc::pid_t;
        let live_map = BTreeMap::from([(3003u128, live_pid)]);
        #[cfg(target_os = "macos")]
        {
            assert!(!mon.sync(&live_map));
            assert_eq!(mon.watched.len(), 1);
            assert_eq!(mon.drain_exits(), 0);
            assert!(mon.sync(&BTreeMap::new()));
            assert!(mon.watched.is_empty());
            assert!(!mon.sync(&BTreeMap::new()));
        }
        #[cfg(target_os = "linux")]
        {
            let (changed, exited) = mon.sync(&live_map);
            assert!(changed && !exited);
            assert_eq!(mon.watched.len(), 1);
            let (pruned, exited_after_prune) = mon.sync(&BTreeMap::new());
            assert!(pruned && exited_after_prune);
            assert!(mon.watched.is_empty());
            let (changed_again, exited_again) = mon.sync(&BTreeMap::new());
            assert!(!changed_again && !exited_again);
        }
    }

    #[test]
    fn encode_matches_hand_written_wire_oracle_for_two_entries() {
        let writer_id: u128 = 0x0102_0304_0506_0708_090A_0B0C_0D0E_0F10;
        let frames = encode_snapshot(
            writer_id,
            0x1122_3344,
            [
                ("/joint_states", "sensor_msgs/msg/JointState"),
                ("/clock", "rosgraph_msgs/msg/Clock"),
            ],
        )
        .expect("valid snapshot encodes");

        // Sorted order places /clock before /joint_states.
        let mut expected = vec![
            0xCE, 0x52, 0x01, 0x00, // magic, version=1, reserved=0
            0x10, 0x0F, 0x0E, 0x0D, 0x0C, 0x0B, 0x0A, 0x09, // writer_id LE low
            0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, // writer_id LE high
            0x44, 0x33, 0x22, 0x11, // generation LE
            0x00, 0x00, 0x01, 0x00, 0x02, 0x00, // part 0/1, 2 entries
            0x06, 0x00, 0x17, 0x00, // "/clock" (6), "rosgraph_msgs/msg/Clock" (23)
        ];
        expected.extend_from_slice(b"/clockrosgraph_msgs/msg/Clock");
        expected.extend_from_slice(&[0x0D, 0x00, 0x1A, 0x00]); // 13, 26
        expected.extend_from_slice(b"/joint_statessensor_msgs/msg/JointState");

        assert_eq!(frames, vec![expected]);
    }

    #[test]
    fn encode_empty_snapshot_matches_hand_written_zero_entry_part() {
        let writer_id: u128 = 0xAA00_0000_0000_0000_0000_0000_0000_00BB;
        let frames =
            encode_snapshot(writer_id, 7, std::iter::empty()).expect("empty snapshot encodes");

        let expected = vec![
            0xCE, 0x52, 0x01, 0x00, // magic, version, reserved
            0xBB, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // writer_id LE low
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xAA, // writer_id LE high
            0x07, 0x00, 0x00, 0x00, // generation = 7
            0x00, 0x00, 0x01, 0x00, 0x00, 0x00, // part 0/1, 0 entries
        ];
        assert_eq!(frames, vec![expected]);
    }

    #[test]
    fn decode_hand_written_wire_oracle_and_zero_entry_part() {
        let mut raw = vec![
            0xCE, 0x52, 0x01, 0x00, // magic, version, reserved
            0x2A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // writer_id = 42
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // writer_id high
            0x03, 0x00, 0x00, 0x00, // generation = 3
            0x01, 0x00, 0x02, 0x00, 0x01, 0x00, // part 1/2, 1 entry
            0x07, 0x00, 0x16, 0x00, // topic_len = 7, type_len = 22
        ];
        raw.extend_from_slice(b"/rosoutrcl_interfaces/msg/Log");

        assert_eq!(
            decode_frame(&raw),
            Ok(make_frame(
                42,
                3,
                1,
                2,
                &[("/rosout", "rcl_interfaces/msg/Log")]
            ))
        );

        let empty = valid_header_with(|b| {
            b[OFF_WRITER_ID..OFF_WRITER_ID + 16].copy_from_slice(&99u128.to_le_bytes());
        });
        assert_eq!(decode_frame(&empty), Ok(make_frame(99, 1, 0, 1, &[])));
    }

    #[test]
    fn encode_splits_large_snapshot_across_bounded_parts() {
        // Each entry is 4 + 20 + 26 = 50 bytes. 50 entries = 2500 > 2048 - 30 = 2018,
        // so encoding splits into 40 entries in part 0 and 10 entries in part 1.
        let pairs: Vec<(String, String)> = (0..50)
            .map(|i| {
                (
                    format!("/robot/topic_num_{i:03}"),
                    "sensor_msgs/msg/JointState".to_string(),
                )
            })
            .collect();
        let refs: Vec<(&str, &str)> = pairs
            .iter()
            .map(|(t, ty)| (t.as_str(), ty.as_str()))
            .collect();

        let frames = encode_snapshot(1234, 9, refs).expect("multi-part snapshot encodes");
        assert_eq!(frames.len(), 2);
        assert!(frames.iter().all(|f| f.len() <= RMW_GRAPH_FRAME_LEN));

        let part0 = decode_frame(&frames[0]).expect("part 0 decodes");
        let part1 = decode_frame(&frames[1]).expect("part 1 decodes");
        assert_eq!(
            (part0.part_index, part0.part_count, part0.entries.len()),
            (0, 2, 40)
        );
        assert_eq!(
            (part1.part_index, part1.part_count, part1.entries.len()),
            (1, 2, 10)
        );
        assert_eq!(part0.entries[0].topic, "/robot/topic_num_000");
        assert_eq!(part1.entries[9].topic, "/robot/topic_num_049");
    }

    #[test]
    fn encode_is_deterministic_across_opposite_input_orders_and_duplicates() {
        let a = encode_snapshot(
            55,
            2,
            [
                ("/z", "pkg/msg/Z"),
                ("/a", "pkg/msg/A"),
                ("/m", "pkg/msg/M"),
                ("/a", "pkg/msg/A"),
            ],
        )
        .expect("order A encodes");
        let b = encode_snapshot(
            55,
            2,
            [
                ("/a", "pkg/msg/A"),
                ("/m", "pkg/msg/M"),
                ("/z", "pkg/msg/Z"),
            ],
        )
        .expect("order B encodes");
        assert_eq!(a, b);
    }

    #[test]
    fn encode_refuses_empty_and_oversized_names() {
        let long_topic = format!("/{}", "a".repeat(MAX_RMW_GRAPH_TOPIC_LEN));
        let long_type = "t".repeat(MAX_RMW_GRAPH_TYPE_LEN + 1);

        assert_eq!(
            encode_snapshot(1, 1, [("/ok", "pkg/msg/Ok"), ("", "std_msgs/msg/String")]),
            Err(RmwGraphFrameError::EmptyTopic)
        );
        assert_eq!(
            encode_snapshot(1, 1, [("/a", "")]),
            Err(RmwGraphFrameError::EmptyType)
        );
        assert_eq!(
            encode_snapshot(1, 1, [(long_topic.as_str(), "std_msgs/msg/String")]),
            Err(RmwGraphFrameError::TopicTooLong {
                len: MAX_RMW_GRAPH_TOPIC_LEN + 1
            })
        );
        assert_eq!(
            encode_snapshot(1, 1, [("/a", long_type.as_str())]),
            Err(RmwGraphFrameError::TypeTooLong {
                len: MAX_RMW_GRAPH_TYPE_LEN + 1
            })
        );
    }

    #[test]
    fn decode_refuses_every_malformed_wire_shape() {
        let mut trunc_body = valid_header_with(|b| {
            b[OFF_ENTRY_COUNT..OFF_ENTRY_COUNT + 2].copy_from_slice(&1u16.to_le_bytes());
        });
        trunc_body.extend_from_slice(&[4, 0, 4, 0, b'/', b'a', b'b', b'c']);

        let mut over_topic = valid_header_with(|b| {
            b[OFF_ENTRY_COUNT..OFF_ENTRY_COUNT + 2].copy_from_slice(&1u16.to_le_bytes());
        });
        over_topic.extend_from_slice(&((MAX_RMW_GRAPH_TOPIC_LEN + 1) as u16).to_le_bytes());
        over_topic.extend_from_slice(&1u16.to_le_bytes());

        let mut over_type = valid_header_with(|b| {
            b[OFF_ENTRY_COUNT..OFF_ENTRY_COUNT + 2].copy_from_slice(&1u16.to_le_bytes());
        });
        over_type.extend_from_slice(&2u16.to_le_bytes());
        over_type.extend_from_slice(&((MAX_RMW_GRAPH_TYPE_LEN + 1) as u16).to_le_bytes());

        let mut trailing = valid_header_with(|_| {});
        trailing.extend_from_slice(&[0xDE, 0xAD]);

        let cases: Vec<(Vec<u8>, RmwGraphFrameError)> = vec![
            (
                vec![0xCE, 0x52, 0x01],
                RmwGraphFrameError::TruncatedHeader { len: 3 },
            ),
            (
                vec![0u8; RMW_GRAPH_FRAME_LEN + 1],
                RmwGraphFrameError::FrameTooLarge {
                    len: RMW_GRAPH_FRAME_LEN + 1,
                },
            ),
            (
                valid_header_with(|b| b[0..2].copy_from_slice(&[0xCE, 0x37])),
                RmwGraphFrameError::BadMagic,
            ),
            (
                valid_header_with(|b| b[0..2].copy_from_slice(&[0xCE, 0x81])),
                RmwGraphFrameError::BadMagic,
            ),
            (
                valid_header_with(|b| b[OFF_VERSION] = 2),
                RmwGraphFrameError::BadVersion { found: 2 },
            ),
            (
                valid_header_with(|b| b[OFF_RESERVED] = 0xFF),
                RmwGraphFrameError::BadReserved { found: 0xFF },
            ),
            (
                valid_header_with(|b| {
                    b[OFF_PART_COUNT..OFF_PART_COUNT + 2].copy_from_slice(&0u16.to_le_bytes());
                }),
                RmwGraphFrameError::InvalidPartBounds {
                    part_index: 0,
                    part_count: 0,
                },
            ),
            (
                valid_header_with(|b| {
                    b[OFF_PART_INDEX..OFF_PART_INDEX + 2].copy_from_slice(&2u16.to_le_bytes());
                    b[OFF_PART_COUNT..OFF_PART_COUNT + 2].copy_from_slice(&2u16.to_le_bytes());
                }),
                RmwGraphFrameError::InvalidPartBounds {
                    part_index: 2,
                    part_count: 2,
                },
            ),
            // Hostile entry_count = u16::MAX with no entry bytes must fail before allocating.
            (
                valid_header_with(|b| {
                    b[OFF_ENTRY_COUNT..OFF_ENTRY_COUNT + 2]
                        .copy_from_slice(&u16::MAX.to_le_bytes());
                }),
                RmwGraphFrameError::TruncatedEntry { entry_index: 0 },
            ),
            (
                trunc_body,
                RmwGraphFrameError::TruncatedEntry { entry_index: 0 },
            ),
            (
                one_entry_wire(b"", b"std_msgs/msg/String"),
                RmwGraphFrameError::EmptyTopic,
            ),
            (one_entry_wire(b"/a", b""), RmwGraphFrameError::EmptyType),
            (
                over_topic,
                RmwGraphFrameError::TopicTooLong {
                    len: MAX_RMW_GRAPH_TOPIC_LEN + 1,
                },
            ),
            (
                over_type,
                RmwGraphFrameError::TypeTooLong {
                    len: MAX_RMW_GRAPH_TYPE_LEN + 1,
                },
            ),
            (
                one_entry_wire(&[0xFF, 0xFE], b"pkg/msg/T"),
                RmwGraphFrameError::InvalidUtf8,
            ),
            (
                one_entry_wire(b"/ok", &[0x80, 0x81]),
                RmwGraphFrameError::InvalidUtf8,
            ),
            (trailing, RmwGraphFrameError::TrailingBytes { trailing: 2 }),
        ];

        for (raw, expected) in cases {
            assert_eq!(decode_frame(&raw), Err(expected));
        }
    }

    #[test]
    fn encode_and_decode_accept_exact_field_and_frame_boundaries() {
        let max_topic = format!("/{}", "a".repeat(MAX_RMW_GRAPH_TOPIC_LEN - 1));
        let max_type = "b".repeat(MAX_RMW_GRAPH_TYPE_LEN);
        let frames = encode_snapshot(77, 1, [(max_topic.as_str(), max_type.as_str())])
            .expect("exact max field lengths encode");
        assert_eq!(frames.len(), 1);
        assert_eq!(
            decode_frame(&frames[0])
                .expect("exact max lengths decode")
                .entries,
            vec![RmwGraphEntry {
                topic: max_topic,
                type_name: max_type,
            }]
        );

        // Exact RMW_GRAPH_FRAME_LEN (2048): 30 + 3*(4+250+250) + (4+251+251) = 2048.
        let t0 = format!("/0{}", "x".repeat(248));
        let t1 = format!("/1{}", "x".repeat(248));
        let t2 = format!("/2{}", "x".repeat(248));
        let t3 = format!("/3{}", "x".repeat(249));
        let ty250 = "y".repeat(250);
        let ty251 = "y".repeat(251);
        let exact_frames = encode_snapshot(
            88,
            2,
            [
                (t0.as_str(), ty250.as_str()),
                (t1.as_str(), ty250.as_str()),
                (t2.as_str(), ty250.as_str()),
                (t3.as_str(), ty251.as_str()),
            ],
        )
        .expect("exact 2048-byte frame encodes");
        assert_eq!(exact_frames.len(), 1);
        assert_eq!(exact_frames[0].len(), RMW_GRAPH_FRAME_LEN);
        assert_eq!(
            decode_frame(&exact_frames[0])
                .expect("2048B decodes")
                .entries
                .len(),
            4
        );
    }

    #[test]
    fn encode_refuses_a_snapshot_that_needs_more_parts_than_u16() {
        // A 256-byte topic and a 256-byte type make a 516-byte entry, so a
        // 2048-byte frame holds three (30 + 3 * 516 = 1578; four would be
        // 2094). 65535 parts hold 196605 entries; one more needs part 65536.
        const ENTRIES: usize = 196_606;
        let type_name = "t".repeat(MAX_RMW_GRAPH_TYPE_LEN);
        let mut topics = String::with_capacity(ENTRIES * MAX_RMW_GRAPH_TOPIC_LEN);
        for i in 0..ENTRIES {
            let head = format!("/{i:06}");
            topics.push_str(&head);
            topics.push_str(&"x".repeat(MAX_RMW_GRAPH_TOPIC_LEN - head.len()));
        }
        let entries = (0..ENTRIES).map(|i| {
            let start = i * MAX_RMW_GRAPH_TOPIC_LEN;
            (
                &topics[start..start + MAX_RMW_GRAPH_TOPIC_LEN],
                type_name.as_str(),
            )
        });

        assert_eq!(
            encode_snapshot(1, 1, entries),
            Err(RmwGraphFrameError::TooManyParts { count: 65_536 })
        );
    }

    #[test]
    fn next_pass_rings_on_progress_and_once_per_poll_without_them() {
        let ms = Duration::from_millis;
        // (progress, since_ring, since_progress) -> (ring, pause)
        let rows = [
            ((true, ms(0), Some(ms(0))), (true, ms(1))),
            ((true, ms(25), Some(ms(0))), (true, ms(1))),
            ((false, ms(1), Some(ms(1))), (false, ms(1))),
            ((false, ms(19), Some(ms(19))), (false, ms(1))),
            ((false, ms(20), Some(ms(19))), (true, ms(1))),
            ((false, ms(19), Some(ms(20))), (false, ms(20))),
            ((false, ms(20), Some(ms(20))), (true, ms(20))),
            ((false, ms(0), None), (false, ms(20))),
            ((false, ms(20), None), (true, ms(20))),
            ((false, ms(500), None), (true, ms(20))),
        ];
        for ((progress, since_ring, since_progress), expected) in rows {
            assert_eq!(
                next_pass(progress, since_ring, since_progress),
                expected,
                "progress={progress} since_ring={since_ring:?} since_progress={since_progress:?}"
            );
        }
    }

    #[test]
    fn a_gather_window_ends_on_idle_since_the_last_new_part_or_at_its_limit() {
        let ms = Duration::from_millis;
        let window = RmwGraphGatherWindow {
            idle: ms(600),
            limit: ms(3000),
        };
        // (elapsed, since_progress) -> time left
        let rows = [
            ((ms(0), None), ms(600)),
            ((ms(599), None), ms(1)),
            ((ms(600), None), ms(0)),
            ((ms(900), None), ms(0)),
            ((ms(900), Some(ms(0))), ms(600)),
            ((ms(900), Some(ms(450))), ms(150)),
            ((ms(900), Some(ms(600))), ms(0)),
            ((ms(2700), Some(ms(0))), ms(300)),
            ((ms(2999), Some(ms(1))), ms(1)),
            ((ms(3000), Some(ms(0))), ms(0)),
            ((ms(4000), Some(ms(0))), ms(0)),
        ];
        for ((elapsed, since_progress), expected) in rows {
            assert_eq!(
                window.time_left(elapsed, since_progress),
                expected,
                "elapsed={elapsed:?} since_progress={since_progress:?}"
            );
        }
        let fixed = RmwGraphGatherWindow::fixed(ms(300));
        assert_eq!(fixed.time_left(ms(100), Some(ms(0))), ms(200));
        assert_eq!(fixed.time_left(ms(300), Some(ms(0))), ms(0));
        assert_eq!(fixed.time_left(ms(0), None), ms(300));
    }

    #[test]
    fn ingest_reports_only_parts_the_fold_did_not_hold() {
        let mut fold = RmwGraphGatherFold::new();
        let rows: [(RmwGraphFrame, bool, &str); 9] = [
            (
                make_frame(7, 1, 0, 2, &[("/a", "pkg/msg/A")]),
                true,
                "first part",
            ),
            (
                make_frame(7, 1, 0, 2, &[("/a", "pkg/msg/A")]),
                false,
                "repeat",
            ),
            (make_frame(7, 1, 0, 3, &[]), false, "part count disagrees"),
            (
                make_frame(7, 1, 1, 2, &[("/b", "pkg/msg/B")]),
                false,
                "inconsistent generation",
            ),
            (make_frame(7, 2, 2, 2, &[]), false, "index past the count"),
            (make_frame(7, 2, 0, 0, &[]), false, "zero part count"),
            (
                make_frame(7, 3, 0, 1, &[("/c", "pkg/msg/C")]),
                true,
                "completes generation 3",
            ),
            (
                make_frame(7, 3, 0, 1, &[("/c", "pkg/msg/C")]),
                false,
                "complete generation",
            ),
            (
                make_frame(7, 2, 0, 1, &[("/old", "pkg/msg/Old")]),
                false,
                "older generation",
            ),
        ];
        for (frame, stored, case) in rows {
            assert_eq!(fold.ingest(frame), stored, "{case}");
        }
        assert!(fold.is_writer_complete(7));
    }

    #[test]
    fn send_budget_shares_half_a_queue_among_listed_writers() {
        assert_eq!(send_budget(0), 64);
        assert_eq!(send_budget(1), 64);
        assert_eq!(send_budget(2), 32);
        assert_eq!(send_budget(3), 21);
        assert_eq!(send_budget(20), 3);
        assert_eq!(send_budget(64), 1);
        assert_eq!(send_budget(65), 1);
        assert_eq!(send_budget(usize::MAX / 4), 1);
    }

    #[test]
    fn send_window_walks_a_snapshot_larger_than_the_queue_and_wraps() {
        // 129 parts, 64 a send: three sends cover every part.
        assert_eq!(send_window(129, 0, 64), (range_vec(0, 64), 64));
        assert_eq!(send_window(129, 64, 64), (range_vec(64, 128), 128));
        let mut third = vec![128];
        third.extend(range_vec(0, 63));
        assert_eq!(send_window(129, 128, 64), (third, 63));
        // A snapshot within the budget goes whole, from the cursor on.
        assert_eq!(send_window(3, 0, 64), (vec![0, 1, 2], 0));
        assert_eq!(send_window(3, 2, 64), (vec![2, 0, 1], 2));
        // A stale cursor past the end and a zero budget stay in bounds.
        assert_eq!(send_window(3, 7, 1), (vec![1], 2));
        assert_eq!(send_window(3, 0, 0), (vec![0], 1));
        assert_eq!(send_window(0, 5, 64), (vec![], 0));
    }

    #[test]
    fn send_window_is_the_same_for_the_same_inputs() {
        assert_eq!(send_window(129, 100, 21), send_window(129, 100, 21));
        let (parts, next) = send_window(129, 100, 21);
        assert_eq!(parts, range_vec(100, 121));
        assert_eq!(next, 121);
    }

    #[test]
    fn required_writers_filters_dead_and_own_and_keeps_absent_owners() {
        let listed = [
            (10u128, 100u64), // alive owner
            (20, 200),        // dead owner
            (30, 300),        // absent or inaccessible owner: stays required
            (40, 400),        // own writer
            (50, 200),        // second publisher on dead owner
        ];
        let dead = BTreeSet::from([200u64, 999]);

        assert_eq!(
            required_writers(&listed, &dead, Some(40)),
            BTreeSet::from([10, 30])
        );
        assert_eq!(
            required_writers(&listed, &dead, None),
            BTreeSet::from([10, 30, 40])
        );
        assert_eq!(
            required_writers(&[(40u128, 400u64)], &BTreeSet::new(), Some(40)),
            BTreeSet::new()
        );
    }

    #[test]
    fn fold_two_part_generation_settles_only_when_both_parts_arrive() {
        let required = BTreeSet::from([10u128]);
        let mut fold = RmwGraphGatherFold::new();

        fold.ingest(make_frame(
            10,
            1,
            1,
            2,
            &[("/joint_states", "sensor_msgs/msg/JointState")],
        ));
        assert!(!fold.is_writer_complete(10));
        assert!(!fold.is_settled(&required));
        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: topic_map(&[("/joint_states", &["sensor_msgs/msg/JointState"])]),
                completeness: GatherCompleteness::Incomplete {
                    live_writers: 1,
                    writers_heard: 0,
                },
            }
        );

        fold.ingest(make_frame(
            10,
            1,
            0,
            2,
            &[("/clock", "rosgraph_msgs/msg/Clock")],
        ));
        assert!(fold.is_writer_complete(10));
        assert!(fold.is_settled(&required));
        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: topic_map(&[
                    ("/clock", &["rosgraph_msgs/msg/Clock"]),
                    ("/joint_states", &["sensor_msgs/msg/JointState"]),
                ]),
                completeness: GatherCompleteness::Settled,
            }
        );
    }

    #[test]
    fn fold_lost_part_reports_incomplete_and_keeps_heard_entries() {
        let required = BTreeSet::from([10u128, 20]);
        let mut fold = RmwGraphGatherFold::new();

        fold.ingest(make_frame(10, 1, 0, 1, &[("/a", "pkg/msg/A")]));
        fold.ingest(make_frame(20, 1, 0, 2, &[("/stale", "pkg/msg/Stale")]));
        fold.ingest(make_frame(20, 2, 0, 2, &[("/b", "pkg/msg/B")]));

        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: topic_map(&[("/a", &["pkg/msg/A"]), ("/b", &["pkg/msg/B"])]),
                completeness: GatherCompleteness::Incomplete {
                    live_writers: 2,
                    writers_heard: 1,
                },
            }
        );
    }

    #[test]
    fn fold_uses_newest_complete_generation_and_handles_withdrawal() {
        let required = BTreeSet::from([10u128]);
        let mut fold = RmwGraphGatherFold::new();

        // Incomplete gen 1 is superseded once gen 2 completes.
        fold.ingest(make_frame(10, 1, 0, 2, &[("/partial1", "pkg/msg/P1")]));
        fold.ingest(make_frame(10, 2, 0, 1, &[("/old", "pkg/msg/Old")]));
        // Gen 3 starts (part 0 of 2) but does not complete: gen 2 stays authoritative.
        fold.ingest(make_frame(10, 3, 0, 2, &[("/mid", "pkg/msg/Mid")]));
        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: topic_map(&[("/old", &["pkg/msg/Old"])]),
                completeness: GatherCompleteness::Settled,
            }
        );

        // Gen 3 completes and supersedes gen 2; delayed stale gen 2 is ignored.
        fold.ingest(make_frame(10, 3, 1, 2, &[("/new", "pkg/msg/New")]));
        fold.ingest(make_frame(10, 2, 0, 1, &[("/old", "pkg/msg/Old")]));
        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: topic_map(&[("/mid", &["pkg/msg/Mid"]), ("/new", &["pkg/msg/New"])]),
                completeness: GatherCompleteness::Settled,
            }
        );

        // Gen 4 is an empty snapshot (writer removed its last endpoint).
        fold.ingest(make_frame(10, 4, 0, 1, &[]));
        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: BTreeMap::new(),
                completeness: GatherCompleteness::Settled,
            }
        );
    }

    #[test]
    fn fold_rejects_conflicting_part_counts_and_invalid_bounds() {
        let required = BTreeSet::from([10u128]);
        let mut fold = RmwGraphGatherFold::new();

        fold.ingest(make_frame(10, 1, 0, 0, &[("/bad", "pkg/msg/Bad")]));
        fold.ingest(make_frame(10, 1, 1, 1, &[("/bad", "pkg/msg/Bad")]));
        assert!(!fold.is_writer_complete(10));

        // Conflicting part_count for the same generation must not settle.
        fold.ingest(make_frame(10, 2, 0, 2, &[("/ok", "pkg/msg/Ok")]));
        fold.ingest(make_frame(10, 2, 0, 1, &[("/spoof", "pkg/msg/Spoof")]));
        fold.ingest(make_frame(10, 2, 1, 2, &[("/late", "pkg/msg/Late")]));
        assert!(!fold.is_writer_complete(10));
        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: topic_map(&[("/ok", &["pkg/msg/Ok"])]),
                completeness: GatherCompleteness::Incomplete {
                    live_writers: 1,
                    writers_heard: 0,
                },
            }
        );
    }

    #[test]
    fn fold_empty_required_set_settles_and_excludes_unrequired_writers() {
        let mut fold = RmwGraphGatherFold::new();
        fold.ingest(make_frame(99, 1, 0, 1, &[("/dead", "pkg/msg/Dead")]));

        assert!(fold.is_settled(&BTreeSet::new()));
        assert_eq!(
            fold.finish(&BTreeSet::new()),
            RmwGraphGather {
                topics: BTreeMap::new(),
                completeness: GatherCompleteness::Settled,
            }
        );

        let required = BTreeSet::from([10u128]);
        assert!(!fold.is_settled(&required));
        assert_eq!(
            fold.finish(&required),
            RmwGraphGather {
                topics: BTreeMap::new(),
                completeness: GatherCompleteness::Incomplete {
                    live_writers: 1,
                    writers_heard: 0,
                },
            }
        );
    }

    #[test]
    fn fold_multi_writer_multi_type_is_deterministic_across_arrival_orders() {
        let required = BTreeSet::from([10u128, 20]);
        let frames = vec![
            make_frame(10, 1, 0, 2, &[("/shared", "pkg/msg/ZType")]),
            make_frame(10, 1, 1, 2, &[("/only_one", "pkg/msg/One")]),
            make_frame(
                20,
                4,
                0,
                1,
                &[("/shared", "pkg/msg/AType"), ("/only_two", "pkg/msg/Two")],
            ),
            make_frame(10, 1, 0, 2, &[("/shared", "pkg/msg/ZType")]),
        ];

        let mut forward = RmwGraphGatherFold::new();
        for f in frames.iter().cloned() {
            forward.ingest(f);
        }
        let mut reverse = RmwGraphGatherFold::new();
        for f in frames.into_iter().rev() {
            reverse.ingest(f);
        }

        let expected = RmwGraphGather {
            topics: topic_map(&[
                ("/only_one", &["pkg/msg/One"]),
                ("/only_two", &["pkg/msg/Two"]),
                ("/shared", &["pkg/msg/AType", "pkg/msg/ZType"]),
            ]),
            completeness: GatherCompleteness::Settled,
        };
        assert_eq!(forward.finish(&required), expected);
        assert_eq!(reverse.finish(&required), expected);
    }

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    fn sync_already_exited(
        mon: &mut ProcessExitMonitor,
        live: &BTreeMap<u128, libc::pid_t>,
    ) -> bool {
        #[cfg(target_os = "macos")]
        {
            mon.sync(live)
        }
        #[cfg(target_os = "linux")]
        {
            mon.sync(live).1
        }
    }

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    fn spawn_exited_pid() -> libc::pid_t {
        let mut child = std::process::Command::new("/bin/sh")
            .args(["-c", "exit 0"])
            .spawn()
            .expect("spawn short-lived child");
        let pid = child.id() as libc::pid_t;
        let _ = child.wait();
        pid
    }

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    #[test]
    fn process_exit_monitor_prunes_dead_fired_when_writers_leave_registry() {
        let dead_pid_a = spawn_exited_pid();
        let dead_pid_b = spawn_exited_pid();
        let mut mon = ProcessExitMonitor::new().expect("create ProcessExitMonitor");

        let both = BTreeMap::from([(1u128, dead_pid_a), (2u128, dead_pid_b)]);
        assert!(sync_already_exited(&mut mon, &both));
        assert_eq!(mon.dead_fired, BTreeSet::from([1u128, 2u128]));

        // While both dead writers remain listed, neither wakes again and both stay tracked.
        assert!(!sync_already_exited(&mut mon, &both));
        assert_eq!(mon.dead_fired, BTreeSet::from([1u128, 2u128]));

        // Once writer 1 leaves the registry, only writer 2 remains in dead_fired and still
        // suppresses duplicate wakes.
        let only_b = BTreeMap::from([(2u128, dead_pid_b)]);
        assert!(!sync_already_exited(&mut mon, &only_b));
        assert_eq!(mon.dead_fired, BTreeSet::from([2u128]));

        // Once writer 2 leaves as well, dead_fired is completely empty.
        assert!(!sync_already_exited(&mut mon, &BTreeMap::new()));
        assert!(mon.dead_fired.is_empty());
    }

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    #[test]
    fn process_exit_monitor_prunes_dead_fired_after_watched_exit() {
        let mut child = std::process::Command::new("/bin/sh")
            .args(["-c", "read line"])
            .stdin(std::process::Stdio::piped())
            .spawn()
            .expect("spawn blocked child");
        let child_pid = child.id() as libc::pid_t;
        let mut mon = ProcessExitMonitor::new().expect("create ProcessExitMonitor");

        let listed = BTreeMap::from([(42u128, child_pid)]);
        assert!(!sync_already_exited(&mut mon, &listed));
        assert_eq!(mon.watched.len(), 1);
        assert!(mon.dead_fired.is_empty());

        let _ = child.kill();
        let _ = child.wait();

        #[cfg(target_os = "macos")]
        {
            let mut wake_set = crate::wake::FdWakeSet::new();
            for fd in mon.poll_fds() {
                wake_set.watch(fd);
            }
            assert_eq!(
                wake_set.wait(Duration::from_secs(2)),
                crate::wake::FdWake::Fired
            );
            assert_eq!(mon.drain_exits(), 1);
        }

        #[cfg(target_os = "linux")]
        {
            let mut wake_set = crate::wake::FdWakeSet::new();
            // Reserve indices 0 and 1 (listener + shutdown) to match watch_loop's layout.
            let fd = mon.fds().next().expect("watched pidfd");
            wake_set.watch(fd);
            assert_eq!(
                wake_set.wait(Duration::from_secs(2)),
                crate::wake::FdWake::Fired
            );
            assert_eq!(mon.consume_fired(&[2]), 1);
        }

        assert!(mon.watched.is_empty());
        assert_eq!(mon.dead_fired, BTreeSet::from([42u128]));

        // Still listed in registry: kept in dead_fired, no duplicate wake.
        assert!(!sync_already_exited(&mut mon, &listed));
        assert_eq!(mon.dead_fired, BTreeSet::from([42u128]));

        // Removed from registry: pruned from dead_fired.
        assert!(!sync_already_exited(&mut mon, &BTreeMap::new()));
        assert!(mon.dead_fired.is_empty());
    }

    #[cfg(any(target_os = "linux", target_os = "macos"))]
    #[test]
    fn startup_sync_forwards_already_exited_writer_without_double_firing() {
        let dead_pid = spawn_exited_pid();
        let mut mon = ProcessExitMonitor::new().expect("create ProcessExitMonitor");
        let mut wake_set = crate::wake::FdWakeSet::new();
        let exit = AtomicBool::new(false);
        let wakes = AtomicU64::new(0);
        let callbacks = AtomicU64::new(0);
        let cb = || {
            callbacks.fetch_add(1, Ordering::Relaxed);
        };

        // Writer listed in the initial snapshot has already exited (ESRCH):
        // startup sync must forward one wake before entering the wait loop.
        let dead_live = BTreeMap::from([(77u128, dead_pid)]);
        startup_sync_exit_monitor(&mut mon, &mut wake_set, &dead_live, &exit, &wakes, &cb);
        assert_eq!(wakes.load(Ordering::Relaxed), 1);
        assert_eq!(callbacks.load(Ordering::Relaxed), 1);
        assert_eq!(mon.dead_fired, BTreeSet::from([77u128]));

        // Subsequent sync while still listed does not double-fire, and once the
        // writer leaves the registry it is pruned cleanly without firing again.
        assert!(!sync_already_exited(&mut mon, &dead_live));
        assert_eq!(mon.dead_fired, BTreeSet::from([77u128]));
        assert!(!sync_already_exited(&mut mon, &BTreeMap::new()));
        assert!(mon.dead_fired.is_empty());

        // A live writer on startup does not fire a spurious wake.
        let mut live_mon = ProcessExitMonitor::new().expect("create ProcessExitMonitor");
        let mut live_wake_set = crate::wake::FdWakeSet::new();
        let live_wakes = AtomicU64::new(0);
        let live_callbacks = AtomicU64::new(0);
        let live_cb = || {
            live_callbacks.fetch_add(1, Ordering::Relaxed);
        };
        let live_map = BTreeMap::from([(88u128, std::process::id() as libc::pid_t)]);
        startup_sync_exit_monitor(
            &mut live_mon,
            &mut live_wake_set,
            &live_map,
            &exit,
            &live_wakes,
            &live_cb,
        );
        assert_eq!(live_wakes.load(Ordering::Relaxed), 0);
        assert_eq!(live_callbacks.load(Ordering::Relaxed), 0);
        assert_eq!(live_mon.watched.len(), 1);

        // If shutdown was already signaled, startup sync suppresses on_change.
        let exited = AtomicBool::new(true);
        let mut stop_mon = ProcessExitMonitor::new().expect("create ProcessExitMonitor");
        let mut stop_wake_set = crate::wake::FdWakeSet::new();
        let stop_wakes = AtomicU64::new(0);
        let stop_callbacks = AtomicU64::new(0);
        let stop_cb = || {
            stop_callbacks.fetch_add(1, Ordering::Relaxed);
        };
        startup_sync_exit_monitor(
            &mut stop_mon,
            &mut stop_wake_set,
            &dead_live,
            &exited,
            &stop_wakes,
            &stop_cb,
        );
        assert_eq!(stop_wakes.load(Ordering::Relaxed), 0);
        assert_eq!(stop_callbacks.load(Ordering::Relaxed), 0);
    }
}
