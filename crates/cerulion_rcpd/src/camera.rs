// SPDX-License-Identifier: AGPL-3.0-only
//! Camera frame store and MCP image content builder for `sensor_msgs/CompressedImage`
//! topics.
//!
//! # Topic contract for driver authors
//!
//! Each configured camera maps a logical name (for example `"front"` or `"wrist"`)
//! to one absolute `sensor_msgs/CompressedImage` topic (for example
//! `"/so101/cameras/front"`). The daemon subscribes to each topic on a dedicated
//! `rcp-camera` thread (transport ports stay on the thread that created them)
//! and never creates camera topics itself: if the daemon starts before the graph,
//! it retries opening each missing topic every [`OPEN_RETRY`] until the graph
//! creates it at its own depth.
//!
//! Every incoming frame must satisfy all of the following rules, or it is kept
//! out, counted in [`CameraStats`], and logged through a per-camera
//! flood-suppressed [`FailureRegimeLatch`] (loud first failure, debug repeats,
//! decade re-announcements, and recovery on the next accepted frame):
//!
//! - **Schema**: wire `schema_hash` must match `sensor_msgs/CompressedImage`.
//! - **Byte cap**: `CompressedImage.data` must be at most [`MAX_FRAME_BYTES`]
//!   (4 MiB). Larger frames are refused and never truncated.
//! - **Format**: `CompressedImage.format` must declare PNG or JPEG, accepting
//!   `"png"`, `"image/png"`, `"jpeg"`, `"jpg"`, `"image/jpeg"` (ASCII
//!   case-insensitive), or the ROS 2 `compressed_image_transport` form
//!   `"<encoding>; png compressed..."` / `"<encoding>; jpeg compressed..."`.
//! - **Image bytes and dimensions**: image width and height are parsed directly
//!   from the encoded bytes. Supported formats are:
//!   - **PNG**: 8-byte PNG signature followed by a 13-byte `IHDR` chunk with a
//!     valid IEEE CRC-32, nonzero width and height (`<= 2^31 - 1`), and valid
//!     color type, bit depth, compression, filter, and interlace fields.
//!   - **JPEG**: `SOI` followed by valid markers leading to baseline DCT
//!     (`SOF0`, `0xFF 0xC0`, 8-bit precision) or progressive DCT (`SOF2`,
//!     `0xFF 0xC2`, 8-bit or 12-bit precision) with nonzero width and height and
//!     a valid component table. Other `SOF` markers are refused.
//! - **Agreement**: the declared `format` field must agree with the format
//!   detected from the bytes (for example, `"png"` carrying JPEG bytes is
//!   refused).
//! - **Newest-only retention**: only the newest valid frame per camera is kept.
//!   Rejected frames leave any previously stored valid frame intact.
//! - **Metadata**:
//!   - `seq` is the transport `WireHeader::sequence` widened to `u64`.
//!   - `observed_at_ns` is the ROS `header.stamp` in nanoseconds when present
//!     and non-zero (`sec >= 0`, `nanosec < 1_000_000_000`), otherwise the
//!     transport wire `timestamp_ns`.
//!   - `sha256` is the lowercase hex SHA-256 of the exact encoded bytes.
//!
//! # MCP content
//!
//! [`frame_to_mcp_content`] converts a [`Frame`] into two MCP
//! [`ContentBlock`] items:
//!
//! 1. A text block containing deterministic JSON with exact keys
//!    `{"camera", "seq", "observed_at_ns", "mime_type", "width", "height", "sha256"}`.
//! 2. An image block containing standard Base64 of the exact encoded bytes and
//!    the verified MIME type (`"image/png"` or `"image/jpeg"`).
//!
//! [`CameraFeed::lookup`] distinguishes [`CameraLookupError::UnknownCamera`]
//! (for `invalid_args`) from [`CameraLookupError::NoFrameYet`] (for
//! `source_stale`).

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use base64::Engine as _;
use cerulion_core::message::ShmMessage;
use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use cerulion_core::{CerulionSubscriber, TransportManager};
use native_ros2_messages::sensor_msgs::CompressedImage;
use rmcp::model::ContentBlock;
use serde::{Deserialize, Serialize};

use crate::RcpdError;

/// Maximum encoded image size accepted per camera frame, in bytes (4 MiB).
///
/// Any `sensor_msgs/CompressedImage` whose `data` payload exceeds this bound is
/// refused, counted in [`CameraStats::rejected_oversize`], and never truncated.
pub const MAX_FRAME_BYTES: usize = 4 * 1024 * 1024;

/// How often the camera thread retries opening a configured camera topic that
/// the graph has not created yet.
pub const OPEN_RETRY: Duration = Duration::from_millis(10);

/// How long the camera polling loop sleeps when no subscriber yielded a frame.
const IDLE: Duration = Duration::from_millis(1);

/// Smallest `sensor_msgs/CompressedImage` wire payload that
/// `CompressedImage::build_reader` accepts: fixed section plus one 8-byte
/// offset-table entry per variable field.
const MIN_COMPRESSED_IMAGE_PAYLOAD: usize =
    CompressedImage::WIRE_FIXED_SIZE + 8 * CompressedImage::VARIABLE_FIELD_COUNT;

/// Eight-byte PNG file signature (ISO/IEC 15948).
const PNG_SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', 0x0D, 0x0A, 0x1A, 0x0A];

/// Minimum bytes for a PNG signature plus a complete 13-byte `IHDR` chunk and
/// its 4-byte CRC-32: `8 + 4 + 4 + 13 + 4`.
const PNG_IHDR_MIN_LEN: usize = 33;

/// Nanoseconds per second for `builtin_interfaces/Time`.
const NANOS_PER_SECOND: u64 = 1_000_000_000;

/// Supported encoded image formats for camera frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageFormat {
    /// PNG (`image/png`).
    Png,
    /// Baseline (`SOF0`) or progressive (`SOF2`) JPEG (`image/jpeg`).
    Jpeg,
}

impl ImageFormat {
    /// The MIME type reported in MCP metadata and image content blocks.
    pub const fn mime_type(self) -> &'static str {
        match self {
            Self::Png => "image/png",
            Self::Jpeg => "image/jpeg",
        }
    }
}

/// Image format and pixel dimensions parsed directly from encoded bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImageInfo {
    /// Image format detected from the bytes.
    pub format: ImageFormat,
    /// Image width in pixels (always at least 1).
    pub width: u32,
    /// Image height in pixels (always at least 1).
    pub height: u32,
}

/// Why an encoded camera frame was rejected and not stored.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum FrameRejection {
    /// The encoded image exceeded [`MAX_FRAME_BYTES`].
    #[error("frame is {bytes} bytes, over the {max_bytes}-byte limit")]
    Oversize {
        /// Actual encoded byte length.
        bytes: usize,
        /// Configured byte cap ([`MAX_FRAME_BYTES`]).
        max_bytes: usize,
    },
    /// The encoded bytes are not a valid PNG (`IHDR` + CRC) or baseline/progressive
    /// JPEG (`SOF0`/`SOF2`).
    #[error("unsupported or corrupt image bytes: {reason}")]
    InvalidImage {
        /// Why the bytes could not be parsed.
        reason: &'static str,
    },
    /// The `CompressedImage.format` field did not declare a supported PNG or
    /// JPEG format.
    #[error("unsupported declared format {declared:?}")]
    UnsupportedDeclaredFormat {
        /// Raw `format` field from the message.
        declared: String,
    },
    /// The `CompressedImage.format` field disagreed with the format detected
    /// from the encoded image bytes.
    #[error(
        "declared format {declared:?} ({declared_kind:?}) disagrees with image bytes ({detected:?})"
    )]
    FormatMismatch {
        /// Raw `format` field from the message.
        declared: String,
        /// Format parsed from `declared`.
        declared_kind: ImageFormat,
        /// Format parsed from the image bytes.
        detected: ImageFormat,
    },
}

/// Why [`CameraFeed::lookup`] or [`CameraFeed::look`] returned no frame.
///
/// The two variants stay distinct so a `look` tool handler can refuse an
/// unknown camera with `invalid_args` and an empty camera with `source_stale`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum CameraLookupError {
    /// No camera with that name is configured in this feed (`invalid_args`).
    #[error("unknown camera")]
    UnknownCamera,
    /// The camera is configured, but no valid frame has arrived yet (`source_stale`).
    #[error("camera has no frame yet")]
    NoFrameYet,
}

/// Observable per-camera frame counters (monotone, never reset by recovery).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct CameraStats {
    /// Valid frames accepted and stored.
    pub accepted: u64,
    /// Frames refused because `CompressedImage.data` exceeded [`MAX_FRAME_BYTES`].
    pub rejected_oversize: u64,
    /// Frames refused because the declared format or image bytes were
    /// unsupported, corrupt, or disagreed with each other.
    pub rejected_format: u64,
    /// Frames refused because their wire schema hash did not match
    /// `sensor_msgs/CompressedImage`.
    pub rejected_schema: u64,
    /// Frames refused because their wire payload was truncated, misaligned, or
    /// unreadable.
    pub rejected_malformed: u64,
}

/// JSON metadata serialized into the first (text) MCP content block of a `look`
/// result.
///
/// Field declaration order matches the wire JSON key order:
/// `camera`, `seq`, `observed_at_ns`, `mime_type`, `width`, `height`, `sha256`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FrameMetadata {
    /// Logical camera name.
    pub camera: String,
    /// Frame sequence number.
    pub seq: u64,
    /// Observation timestamp in nanoseconds.
    pub observed_at_ns: u64,
    /// Verified MIME type (`"image/png"` or `"image/jpeg"`).
    pub mime_type: String,
    /// Image width in pixels.
    pub width: u32,
    /// Image height in pixels.
    pub height: u32,
    /// Lowercase hex SHA-256 of the exact encoded image bytes.
    pub sha256: String,
}

/// One validated camera frame ready for inspection or MCP formatting.
///
/// Cloning a `Frame` is cheap: the encoded image bytes are shared behind an
/// `Arc<[u8]>`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    camera: String,
    seq: u64,
    observed_at_ns: u64,
    header_stamp_ns: Option<u64>,
    format: String,
    image_format: ImageFormat,
    width: u32,
    height: u32,
    sha256: String,
    data: Arc<[u8]>,
}

impl Frame {
    /// Validate `format` and `bytes` and build a `Frame`, computing dimensions
    /// and the SHA-256 digest from `bytes`. Sets both `observed_at_ns` and
    /// `header_stamp_ns` to `observed_at_ns`.
    ///
    /// # Errors
    ///
    /// [`FrameRejection`] when `bytes` exceeds [`MAX_FRAME_BYTES`], `format` is
    /// not a supported PNG or JPEG declaration, `bytes` does not parse as PNG
    /// (`IHDR` + CRC) or baseline/progressive JPEG (`SOF0`/`SOF2`), or `format`
    /// disagrees with `bytes`.
    pub fn from_encoded(
        camera: impl Into<String>,
        seq: u64,
        observed_at_ns: u64,
        format: impl Into<String>,
        bytes: impl Into<Vec<u8>>,
    ) -> Result<Self, FrameRejection> {
        let format = format.into();
        let bytes = bytes.into();
        let info = validate_frame(&format, &bytes)?;
        Ok(Self::from_validated(
            camera.into(),
            seq,
            observed_at_ns,
            Some(observed_at_ns),
            format,
            info,
            bytes,
        ))
    }

    fn from_validated(
        camera: String,
        seq: u64,
        observed_at_ns: u64,
        header_stamp_ns: Option<u64>,
        format: String,
        info: ImageInfo,
        bytes: Vec<u8>,
    ) -> Self {
        let sha256 = cerud::hash::sha256_hex(&bytes);
        Self {
            camera,
            seq,
            observed_at_ns,
            header_stamp_ns,
            format,
            image_format: info.format,
            width: info.width,
            height: info.height,
            sha256,
            data: Arc::from(bytes),
        }
    }

    /// Logical camera name.
    pub fn camera(&self) -> &str {
        &self.camera
    }

    /// Frame sequence number (`WireHeader::sequence` widened to `u64`).
    pub const fn seq(&self) -> u64 {
        self.seq
    }

    /// Observation timestamp in nanoseconds: `header.stamp` when present and
    /// non-zero, otherwise the transport wire `timestamp_ns`.
    pub const fn observed_at_ns(&self) -> u64 {
        self.observed_at_ns
    }

    /// The ROS `header.stamp` in nanoseconds when the message carried a valid
    /// non-zero header stamp, or `None` when `observed_at_ns` came from the
    /// transport wire timestamp.
    pub const fn header_stamp_ns(&self) -> Option<u64> {
        self.header_stamp_ns
    }

    /// Declared `CompressedImage.format` string as received.
    pub fn format(&self) -> &str {
        &self.format
    }

    /// Verified image format detected from the encoded bytes.
    pub const fn image_format(&self) -> ImageFormat {
        self.image_format
    }

    /// Verified MIME type (`"image/png"` or `"image/jpeg"`).
    pub const fn mime_type(&self) -> &'static str {
        self.image_format.mime_type()
    }

    /// Image width in pixels, parsed from the encoded bytes.
    pub const fn width(&self) -> u32 {
        self.width
    }

    /// Image height in pixels, parsed from the encoded bytes.
    pub const fn height(&self) -> u32 {
        self.height
    }

    /// Lowercase hex SHA-256 digest of the exact encoded bytes.
    pub fn sha256(&self) -> &str {
        &self.sha256
    }

    /// Exact encoded image bytes, never truncated.
    pub fn bytes(&self) -> &[u8] {
        &self.data
    }

    /// Structured metadata for the MCP text content block.
    pub fn metadata(&self) -> FrameMetadata {
        FrameMetadata {
            camera: self.camera.clone(),
            seq: self.seq,
            observed_at_ns: self.observed_at_ns,
            mime_type: self.mime_type().to_owned(),
            width: self.width,
            height: self.height,
            sha256: self.sha256.clone(),
        }
    }
}

/// Convert a validated [`Frame`] into the two MCP [`ContentBlock`] items for a
/// `look` response:
///
/// 1. A text block with JSON `{"camera", "seq", "observed_at_ns", "mime_type",
///    "width", "height", "sha256"}`.
/// 2. An image block with standard Base64 of the exact encoded bytes and the
///    frame's verified MIME type (`"image/png"` or `"image/jpeg"`).
///
/// Pure and deterministic: two calls on the same frame produce byte-identical
/// output.
pub fn frame_to_mcp_content(frame: &Frame) -> Vec<ContentBlock> {
    let metadata = frame.metadata();
    let json = serde_json::to_string(&metadata).unwrap_or_else(|e| {
        // FrameMetadata contains only strings and unsigned integers.
        tracing::error!(error = %e, "camera metadata did not serialize");
        String::from("{}")
    });
    let encoded = base64::engine::general_purpose::STANDARD.encode(frame.bytes());
    vec![
        ContentBlock::text(json),
        ContentBlock::image(encoded, frame.mime_type()),
    ]
}

/// Parse a `CompressedImage.format` declaration into a supported [`ImageFormat`].
///
/// Accepts:
/// - `"png"` or `"image/png"` (ASCII case-insensitive, trimmed),
/// - `"jpeg"`, `"jpg"`, or `"image/jpeg"` (ASCII case-insensitive, trimmed),
/// - the ROS 2 `compressed_image_transport` form
///   `"<orig_encoding>; png compressed..."` or
///   `"<orig_encoding>; jpeg compressed..."` (with optional `"jpg"` alias).
///
/// Returns `None` for empty or unsupported declarations.
pub fn parse_declared_format(format: &str) -> Option<ImageFormat> {
    let trimmed = format.trim();
    if trimmed.is_empty() {
        return None;
    }
    if trimmed.eq_ignore_ascii_case("png") || trimmed.eq_ignore_ascii_case("image/png") {
        return Some(ImageFormat::Png);
    }
    if trimmed.eq_ignore_ascii_case("jpeg")
        || trimmed.eq_ignore_ascii_case("jpg")
        || trimmed.eq_ignore_ascii_case("image/jpeg")
    {
        return Some(ImageFormat::Jpeg);
    }
    let mut parts = trimmed.split(';');
    let orig = parts.next()?.trim();
    let codec_part = parts.next()?.trim();
    if orig.is_empty() || parts.next().is_some() {
        return None;
    }
    let mut tokens = codec_part.split_ascii_whitespace();
    let codec = tokens.next()?;
    let second = tokens.next()?;
    if !second.eq_ignore_ascii_case("compressed") {
        return None;
    }
    if codec.eq_ignore_ascii_case("png") {
        Some(ImageFormat::Png)
    } else if codec.eq_ignore_ascii_case("jpeg") || codec.eq_ignore_ascii_case("jpg") {
        Some(ImageFormat::Jpeg)
    } else {
        None
    }
}

/// Parse image format and pixel dimensions directly from encoded bytes.
///
/// Supports PNG (`IHDR` chunk with verified IEEE CRC-32) and baseline/progressive
/// JPEG (`SOF0` / `SOF2`).
///
/// # Errors
///
/// [`FrameRejection::InvalidImage`] when the bytes are neither a valid PNG
/// header nor a baseline/progressive JPEG header.
pub fn parse_image_info(bytes: &[u8]) -> Result<ImageInfo, FrameRejection> {
    if bytes.starts_with(&PNG_SIGNATURE) {
        parse_png_ihdr(bytes)
    } else if bytes.len() >= 2 && bytes[0] == 0xFF && bytes[1] == 0xD8 {
        parse_jpeg_sof(bytes)
    } else {
        Err(FrameRejection::InvalidImage {
            reason: "bytes are neither PNG nor JPEG",
        })
    }
}

/// Enforce the byte cap, declared format, image header, and format-vs-bytes
/// agreement in one pure check.
///
/// # Errors
///
/// The first [`FrameRejection`] that applies, checking [`MAX_FRAME_BYTES`]
/// before inspecting image bytes.
pub fn validate_frame(declared_format: &str, bytes: &[u8]) -> Result<ImageInfo, FrameRejection> {
    if bytes.len() > MAX_FRAME_BYTES {
        return Err(FrameRejection::Oversize {
            bytes: bytes.len(),
            max_bytes: MAX_FRAME_BYTES,
        });
    }
    let Some(declared_kind) = parse_declared_format(declared_format) else {
        return Err(FrameRejection::UnsupportedDeclaredFormat {
            declared: declared_format.to_owned(),
        });
    };
    let info = parse_image_info(bytes)?;
    if info.format != declared_kind {
        return Err(FrameRejection::FormatMismatch {
            declared: declared_format.to_owned(),
            declared_kind,
            detected: info.format,
        });
    }
    Ok(info)
}

/// Decode `std_msgs/Header.stamp` (`int32 sec` LE at `0..4`, `uint32 nanosec`
/// LE at `4..8`) into nanoseconds.
///
/// Returns `Ok(None)` when `header_bytes` is shorter than 8 bytes or carries
/// the unset ROS default `(0, 0)`. Returns `Err` when `sec < 0` or
/// `nanosec >= 1_000_000_000`.
///
/// # Errors
///
/// A static reason string when `sec` is negative or `nanosec` is one second or
/// more.
pub fn parse_header_stamp_ns(header_bytes: &[u8]) -> Result<Option<u64>, &'static str> {
    let Some(stamp) = header_bytes.get(0..8) else {
        return Ok(None);
    };
    let sec = i32::from_le_bytes([stamp[0], stamp[1], stamp[2], stamp[3]]);
    let nanosec = u32::from_le_bytes([stamp[4], stamp[5], stamp[6], stamp[7]]);
    if sec == 0 && nanosec == 0 {
        return Ok(None);
    }
    if sec < 0 {
        return Err("header.stamp.sec is negative");
    }
    if u64::from(nanosec) >= NANOS_PER_SECOND {
        return Err("header.stamp.nanosec is one second or more");
    }
    Ok(Some((sec as u64) * NANOS_PER_SECOND + u64::from(nanosec)))
}

/// IEEE 802.3 / PNG CRC-32 (reflected polynomial `0xEDB88320`).
fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= u32::from(byte);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn parse_png_ihdr(bytes: &[u8]) -> Result<ImageInfo, FrameRejection> {
    let invalid = |reason: &'static str| FrameRejection::InvalidImage { reason };
    if bytes.len() < PNG_IHDR_MIN_LEN {
        return Err(invalid("truncated PNG IHDR"));
    }
    let chunk_len = u32::from_be_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]);
    if chunk_len != 13 {
        return Err(invalid("PNG IHDR chunk length is not 13"));
    }
    if &bytes[12..16] != b"IHDR" {
        return Err(invalid("PNG first chunk is not IHDR"));
    }
    let expected_crc = u32::from_be_bytes([bytes[29], bytes[30], bytes[31], bytes[32]]);
    if crc32_ieee(&bytes[12..29]) != expected_crc {
        return Err(invalid("PNG IHDR CRC mismatch"));
    }
    let width = u32::from_be_bytes([bytes[16], bytes[17], bytes[18], bytes[19]]);
    let height = u32::from_be_bytes([bytes[20], bytes[21], bytes[22], bytes[23]]);
    if width == 0 || height == 0 || width > 0x7FFF_FFFF || height > 0x7FFF_FFFF {
        return Err(invalid("PNG IHDR dimensions out of range"));
    }
    let bit_depth = bytes[24];
    let color_type = bytes[25];
    let compression = bytes[26];
    let filter = bytes[27];
    let interlace = bytes[28];
    if compression != 0 || filter != 0 || interlace > 1 {
        return Err(invalid("invalid PNG IHDR method fields"));
    }
    let valid_depth = matches!(
        (color_type, bit_depth),
        (0, 1 | 2 | 4 | 8 | 16) | (2 | 4 | 6, 8 | 16) | (3, 1 | 2 | 4 | 8)
    );
    if !valid_depth {
        return Err(invalid("invalid PNG IHDR color type or bit depth"));
    }
    Ok(ImageInfo {
        format: ImageFormat::Png,
        width,
        height,
    })
}

fn parse_jpeg_sof(bytes: &[u8]) -> Result<ImageInfo, FrameRejection> {
    let invalid = |reason: &'static str| FrameRejection::InvalidImage { reason };
    let mut i = 2usize;
    loop {
        if bytes.get(i) != Some(&0xFF) {
            return Err(invalid("expected JPEG marker prefix 0xFF"));
        }
        // ITU-T T.81 allows arbitrary 0xFF fill bytes before a marker.
        while bytes.get(i + 1) == Some(&0xFF) {
            i += 1;
        }
        let Some(&marker) = bytes.get(i + 1) else {
            return Err(invalid("truncated JPEG marker"));
        };
        i += 2;
        match marker {
            // Byte-stuffed zero or nested SOI is not valid before SOF.
            0x00 | 0xD8 => return Err(invalid("unexpected JPEG marker before SOF")),
            // Standalone markers carry no length field.
            0x01 | 0xD0..=0xD7 => continue,
            // EOI or SOS before any SOF0/SOF2 frame header.
            0xD9 | 0xDA => {
                return Err(invalid("JPEG ended or started scan before SOF0/SOF2"));
            }
            _ => {}
        }
        let Some(len_bytes) = bytes.get(i..i + 2) else {
            return Err(invalid("truncated JPEG segment length"));
        };
        let len = usize::from(u16::from_be_bytes([len_bytes[0], len_bytes[1]]));
        if len < 2 {
            return Err(invalid("JPEG segment length below 2"));
        }
        let Some(seg_end) = i.checked_add(len) else {
            return Err(invalid("JPEG segment length overflow"));
        };
        let Some(segment) = bytes.get(i + 2..seg_end) else {
            return Err(invalid("truncated JPEG segment body"));
        };
        match marker {
            // Baseline DCT (SOF0) and progressive DCT (SOF2).
            0xC0 | 0xC2 => {
                if segment.len() < 6 {
                    return Err(invalid("truncated JPEG SOF segment"));
                }
                let precision = segment[0];
                let valid_precision = match marker {
                    0xC0 => precision == 8,
                    0xC2 => matches!(precision, 8 | 12),
                    _ => false,
                };
                if !valid_precision {
                    return Err(invalid("unsupported JPEG SOF sample precision"));
                }
                let height = u32::from(u16::from_be_bytes([segment[1], segment[2]]));
                let width = u32::from(u16::from_be_bytes([segment[3], segment[4]]));
                let components = usize::from(segment[5]);
                if width == 0 || height == 0 {
                    return Err(invalid("JPEG SOF dimensions are zero"));
                }
                if components == 0 || segment.len() != 6 + 3 * components {
                    return Err(invalid("malformed JPEG SOF component table"));
                }
                return Ok(ImageInfo {
                    format: ImageFormat::Jpeg,
                    width,
                    height,
                });
            }
            // Other SOF markers (excluding DHT 0xC4, JPG 0xC8, DAC 0xCC).
            0xC1 | 0xC3 | 0xC5..=0xC7 | 0xC9..=0xCB | 0xCD..=0xCF => {
                return Err(invalid("unsupported JPEG SOF marker"));
            }
            _ => {
                i = seg_end;
            }
        }
    }
}

#[derive(Debug, Default, Clone)]
struct CameraSlot {
    latest: Option<Frame>,
    stats: CameraStats,
}

type SharedStore = Arc<Mutex<BTreeMap<String, CameraSlot>>>;

/// A cheap-to-clone read handle on the newest validated frame of each
/// configured camera.
///
/// Readers never touch transport ports directly; the [`CameraHost`] thread
/// populates the backing store.
#[derive(Clone)]
pub struct CameraFeed {
    store: SharedStore,
}

impl std::fmt::Debug for CameraFeed {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let cameras = self.cameras();
        formatter
            .debug_struct("CameraFeed")
            .field("cameras", &cameras)
            .finish()
    }
}

impl Default for CameraFeed {
    fn default() -> Self {
        Self::empty()
    }
}

impl CameraFeed {
    /// A feed with no configured cameras.
    pub fn empty() -> Self {
        Self {
            store: Arc::new(Mutex::new(BTreeMap::new())),
        }
    }

    /// Look up the newest validated frame for `name`, distinguishing an unknown
    /// camera name from a configured camera that has not received a valid frame
    /// yet.
    ///
    /// # Errors
    ///
    /// - [`CameraLookupError::UnknownCamera`] when `name` is not configured.
    /// - [`CameraLookupError::NoFrameYet`] when `name` is configured but no
    ///   valid frame has arrived yet.
    pub fn lookup(&self, name: &str) -> Result<Frame, CameraLookupError> {
        let store = self.store.lock().unwrap_or_else(PoisonError::into_inner);
        match store.get(name) {
            None => Err(CameraLookupError::UnknownCamera),
            Some(slot) => slot.latest.clone().ok_or(CameraLookupError::NoFrameYet),
        }
    }

    /// The newest validated frame for `name`, or `None` if `name` is unknown or
    /// has not received a valid frame yet.
    ///
    /// Tool handlers that need distinct `invalid_args` and `source_stale`
    /// refusals should call [`Self::lookup`] or [`Self::look`].
    pub fn latest(&self, name: &str) -> Option<Frame> {
        self.lookup(name).ok()
    }

    /// Look up the newest validated frame for `name` and build its two MCP
    /// content blocks via [`frame_to_mcp_content`].
    ///
    /// # Errors
    ///
    /// As [`Self::lookup`].
    pub fn look(&self, name: &str) -> Result<Vec<ContentBlock>, CameraLookupError> {
        self.lookup(name).map(|frame| frame_to_mcp_content(&frame))
    }

    /// Configured camera names in deterministic sorted order.
    pub fn cameras(&self) -> Vec<String> {
        self.store
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .keys()
            .cloned()
            .collect()
    }

    /// Observable counters for camera `name`, or `None` if `name` is not
    /// configured.
    pub fn stats(&self, name: &str) -> Option<CameraStats> {
        self.store
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .get(name)
            .map(|slot| slot.stats)
    }
}

/// Owns the dedicated `rcp-camera` polling thread. Dropping it stops and joins
/// the thread cleanly.
#[derive(Debug)]
pub struct CameraHost {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    feed: CameraFeed,
}

impl Drop for CameraHost {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if let Some(thread) = self.thread.take() {
            if thread.join().is_err() {
                tracing::error!("camera polling thread panicked");
            }
        }
    }
}

impl CameraHost {
    /// Start the `rcp-camera` thread for `cameras` (mapping logical camera name
    /// to absolute `sensor_msgs/CompressedImage` topic).
    ///
    /// Topics that already exist on `manager` are opened before this returns;
    /// topics not yet created by the graph are opened once they appear,
    /// retrying every [`OPEN_RETRY`]. An empty `cameras` map spawns no thread
    /// and returns an empty [`CameraFeed`].
    ///
    /// # Errors
    ///
    /// - [`RcpdError::Session`] when a camera name is empty, a topic is not
    ///   absolute, or the camera thread exits before completing initial opens.
    /// - [`RcpdError::Transport`] when a topic name is invalid or an existing
    ///   topic cannot be opened.
    /// - [`RcpdError::ObserverSpawn`] when the thread cannot be started.
    pub fn spawn(
        manager: Arc<TransportManager>,
        cameras: BTreeMap<String, String>,
    ) -> Result<Self, RcpdError> {
        for (name, topic) in &cameras {
            if name.is_empty() {
                return Err(RcpdError::Session {
                    reason: String::from("camera name must not be empty"),
                });
            }
            if !topic.starts_with('/') {
                return Err(RcpdError::Session {
                    reason: format!("camera {name:?} topic {topic:?} must be absolute"),
                });
            }
        }
        let store: SharedStore = Arc::new(Mutex::new(
            cameras
                .keys()
                .map(|name| (name.clone(), CameraSlot::default()))
                .collect(),
        ));
        let feed = CameraFeed {
            store: Arc::clone(&store),
        };
        let stop = Arc::new(AtomicBool::new(false));
        if cameras.is_empty() {
            return Ok(Self {
                stop,
                thread: None,
                feed,
            });
        }
        let thread_stop = Arc::clone(&stop);
        let (ready_tx, ready_rx) = mpsc::sync_channel(1);
        let thread = std::thread::Builder::new()
            .name(String::from("rcp-camera"))
            .spawn(move || {
                let mut runner = match CameraLoop::open(manager, cameras, store) {
                    Ok(runner) => {
                        let _ = ready_tx.send(Ok(()));
                        runner
                    }
                    Err(e) => {
                        let _ = ready_tx.send(Err(e));
                        return;
                    }
                };
                runner.run(&thread_stop);
            })
            .map_err(RcpdError::ObserverSpawn)?;
        match ready_rx.recv() {
            Ok(Ok(())) => Ok(Self {
                stop,
                thread: Some(thread),
                feed,
            }),
            Ok(Err(e)) => {
                let _ = thread.join();
                Err(e)
            }
            Err(_) => {
                let _ = thread.join();
                Err(RcpdError::Session {
                    reason: String::from("the camera thread exited before opening its ports"),
                })
            }
        }
    }

    /// A cheap-to-clone read handle on this host's camera frames.
    pub fn feed(&self) -> CameraFeed {
        self.feed.clone()
    }
}

/// Open an existing graph topic without creating it: `Ok(None)` while the topic
/// does not exist yet.
fn open_graph_topic(
    manager: &TransportManager,
    topic: &str,
) -> Result<Option<CerulionSubscriber>, RcpdError> {
    match manager.create_subscriber_open_only(topic) {
        Ok(subscriber) => Ok(Some(subscriber)),
        Err(_) if manager.data_service_missing(topic) => Ok(None),
        // Topic appeared after the first try, or a real error the second try reports.
        Err(_) => Ok(Some(manager.create_subscriber_open_only(topic)?)),
    }
}

struct CameraLatches {
    schema_mismatch: FailureRegimeLatch,
    malformed_wire: FailureRegimeLatch,
    oversize: FailureRegimeLatch,
    invalid_format: FailureRegimeLatch,
    bad_stamp: FailureRegimeLatch,
    open_failures: FailureRegimeLatch,
    receive_failures: FailureRegimeLatch,
}

impl CameraLatches {
    fn new() -> Self {
        Self {
            schema_mismatch: FailureRegimeLatch::new(),
            malformed_wire: FailureRegimeLatch::new(),
            oversize: FailureRegimeLatch::new(),
            invalid_format: FailureRegimeLatch::new(),
            bad_stamp: FailureRegimeLatch::new(),
            open_failures: FailureRegimeLatch::new(),
            receive_failures: FailureRegimeLatch::new(),
        }
    }

    fn recover_frame_latches(&mut self, camera: &str, topic: &str) {
        for (latch, what) in [
            (&mut self.schema_mismatch, "schema_mismatch"),
            (&mut self.malformed_wire, "malformed_wire"),
            (&mut self.oversize, "oversize"),
            (&mut self.invalid_format, "invalid_format"),
        ] {
            if let Some(suppressed) = latch.on_success() {
                tracing::info!(
                    camera,
                    topic,
                    failure = what,
                    suppressed,
                    "camera frames accepted again"
                );
            }
        }
    }
}

struct CameraPort {
    name: String,
    topic: String,
    subscriber: Option<CerulionSubscriber>,
    latches: CameraLatches,
}

impl CameraPort {
    fn new(name: String, topic: String, subscriber: Option<CerulionSubscriber>) -> Self {
        Self {
            name,
            topic,
            subscriber,
            latches: CameraLatches::new(),
        }
    }
}

struct StagedFrame {
    seq: u64,
    observed_at_ns: u64,
    header_stamp_ns: Option<u64>,
    format: String,
    info: ImageInfo,
    bytes: Vec<u8>,
}

enum DecodedPayload {
    Valid {
        format: String,
        info: ImageInfo,
        header_stamp: Result<Option<u64>, &'static str>,
        bytes: Vec<u8>,
    },
    Rejected(FrameRejection),
    Malformed(String),
}

fn log_regime(
    latch: &mut FailureRegimeLatch,
    camera: &str,
    topic: &str,
    what: &'static str,
    detail: &str,
) {
    match latch.on_failure() {
        RegimeDecision::Loud => {
            tracing::warn!(
                camera,
                topic,
                failure = what,
                error = detail,
                "camera frame rejected"
            );
        }
        RegimeDecision::StillFailing { total, suppressed } => {
            tracing::warn!(
                camera,
                topic,
                failure = what,
                error = detail,
                total_failures = total,
                suppressed,
                "camera frame rejected"
            );
        }
        RegimeDecision::Suppressed { suppressed } => {
            tracing::debug!(
                camera,
                topic,
                failure = what,
                error = detail,
                suppressed,
                "camera frame rejected"
            );
        }
    }
}

/// Read and validate one `CompressedImage` wire payload without panicking.
fn decode_compressed_image(payload: &[u8]) -> DecodedPayload {
    if payload.len() < MIN_COMPRESSED_IMAGE_PAYLOAD {
        return DecodedPayload::Malformed(format!(
            "payload of {} bytes is shorter than the {MIN_COMPRESSED_IMAGE_PAYLOAD} a CompressedImage needs",
            payload.len()
        ));
    }
    if payload.as_ptr().align_offset(8) != 0 {
        return DecodedPayload::Malformed(String::from("payload is not 8-byte aligned"));
    }
    for idx in 0..CompressedImage::VARIABLE_FIELD_COUNT {
        let entry = CompressedImage::WIRE_FIXED_SIZE + idx * 8;
        let off = u32::from_le_bytes([
            payload[entry],
            payload[entry + 1],
            payload[entry + 2],
            payload[entry + 3],
        ]) as usize;
        let len = u32::from_le_bytes([
            payload[entry + 4],
            payload[entry + 5],
            payload[entry + 6],
            payload[entry + 7],
        ]) as usize;
        if off.checked_add(len).is_none_or(|end| end > payload.len())
            || (len > 0 && off < MIN_COMPRESSED_IMAGE_PAYLOAD)
        {
            return DecodedPayload::Malformed(String::from(
                "CompressedImage offset table entry points outside payload data region",
            ));
        }
    }
    let read = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let reader = CompressedImage::build_reader(payload);
        let format = match reader.format() {
            Ok(format) => format,
            Err(e) => return DecodedPayload::Malformed(e.to_string()),
        };
        let data = reader.data();
        match validate_frame(format, data) {
            Ok(info) => {
                let header_stamp = parse_header_stamp_ns(reader.header_bytes());
                DecodedPayload::Valid {
                    format: format.to_owned(),
                    info,
                    header_stamp,
                    bytes: data.to_vec(),
                }
            }
            Err(rejection) => DecodedPayload::Rejected(rejection),
        }
    }));
    read.unwrap_or_else(|_| {
        DecodedPayload::Malformed(String::from(
            "the CompressedImage reader refused the payload",
        ))
    })
}

struct CameraLoop {
    manager: Arc<TransportManager>,
    ports: Vec<CameraPort>,
    store: SharedStore,
    retry_at: Instant,
}

impl CameraLoop {
    fn open(
        manager: Arc<TransportManager>,
        cameras: BTreeMap<String, String>,
        store: SharedStore,
    ) -> Result<Self, RcpdError> {
        let mut ports = Vec::with_capacity(cameras.len());
        for (name, topic) in cameras {
            let subscriber = open_graph_topic(&manager, &topic)?;
            if subscriber.is_none() {
                tracing::info!(
                    camera = %name,
                    topic = %topic,
                    "camera topic not yet created; waiting for the graph"
                );
            }
            ports.push(CameraPort::new(name, topic, subscriber));
        }
        Ok(Self {
            manager,
            ports,
            store,
            retry_at: Instant::now() + OPEN_RETRY,
        })
    }

    fn run(&mut self, stop: &AtomicBool) {
        while !stop.load(Ordering::SeqCst) {
            self.open_missing_topics(Instant::now());
            let mut busy = false;
            for i in 0..self.ports.len() {
                busy |= self.poll_port(i);
            }
            if !busy {
                std::thread::sleep(IDLE);
            }
        }
    }

    fn open_missing_topics(&mut self, now: Instant) {
        if now < self.retry_at || self.ports.iter().all(|port| port.subscriber.is_some()) {
            return;
        }
        self.retry_at = now + OPEN_RETRY;
        for port in &mut self.ports {
            if port.subscriber.is_some() {
                continue;
            }
            match open_graph_topic(&self.manager, &port.topic) {
                Ok(Some(subscriber)) => {
                    if let Some(suppressed) = port.latches.open_failures.on_success() {
                        tracing::info!(
                            camera = %port.name,
                            topic = %port.topic,
                            suppressed,
                            "camera topic opened after retries"
                        );
                    }
                    tracing::info!(
                        camera = %port.name,
                        topic = %port.topic,
                        "opened camera topic"
                    );
                    port.subscriber = Some(subscriber);
                }
                Ok(None) => {}
                Err(e) => {
                    log_regime(
                        &mut port.latches.open_failures,
                        &port.name,
                        &port.topic,
                        "open_topic",
                        &e.to_string(),
                    );
                }
            }
        }
    }

    fn poll_port(&mut self, index: usize) -> bool {
        let port = &mut self.ports[index];
        let Some(subscriber) = port.subscriber.as_ref() else {
            return false;
        };
        let camera_name = port.name.as_str();
        let topic_name = port.topic.as_str();
        let latches = &mut port.latches;
        let mut any = false;
        let mut delta = CameraStats::default();
        let mut newest: Option<StagedFrame> = None;

        let read = subscriber.try_receive(|message| {
            any = true;
            let header = message.header();
            if header.schema_hash != CompressedImage::SCHEMA_HASH {
                delta.rejected_schema += 1;
                log_regime(
                    &mut latches.schema_mismatch,
                    camera_name,
                    topic_name,
                    "schema_mismatch",
                    "not sensor_msgs/CompressedImage",
                );
                return;
            }
            match decode_compressed_image(message.payload()) {
                DecodedPayload::Valid {
                    format,
                    info,
                    header_stamp,
                    bytes,
                } => {
                    let header_stamp_ns = match header_stamp {
                        Ok(stamp) => {
                            if let Some(suppressed) = latches.bad_stamp.on_success() {
                                tracing::info!(
                                    camera = camera_name,
                                    topic = topic_name,
                                    suppressed,
                                    "camera header stamps valid again"
                                );
                            }
                            stamp
                        }
                        Err(reason) => {
                            log_regime(
                                &mut latches.bad_stamp,
                                camera_name,
                                topic_name,
                                "invalid_header_stamp",
                                reason,
                            );
                            None
                        }
                    };
                    let observed_at_ns = header_stamp_ns.unwrap_or(header.timestamp_ns);
                    latches.recover_frame_latches(camera_name, topic_name);
                    delta.accepted += 1;
                    newest = Some(StagedFrame {
                        seq: u64::from(header.sequence),
                        observed_at_ns,
                        header_stamp_ns,
                        format,
                        info,
                        bytes,
                    });
                }
                DecodedPayload::Rejected(rejection) => {
                    let detail = rejection.to_string();
                    match rejection {
                        FrameRejection::Oversize { .. } => {
                            delta.rejected_oversize += 1;
                            log_regime(
                                &mut latches.oversize,
                                camera_name,
                                topic_name,
                                "oversize",
                                &detail,
                            );
                        }
                        FrameRejection::InvalidImage { .. }
                        | FrameRejection::UnsupportedDeclaredFormat { .. }
                        | FrameRejection::FormatMismatch { .. } => {
                            delta.rejected_format += 1;
                            log_regime(
                                &mut latches.invalid_format,
                                camera_name,
                                topic_name,
                                "invalid_format",
                                &detail,
                            );
                        }
                    }
                }
                DecodedPayload::Malformed(reason) => {
                    delta.rejected_malformed += 1;
                    log_regime(
                        &mut latches.malformed_wire,
                        camera_name,
                        topic_name,
                        "malformed_wire",
                        &reason,
                    );
                }
            }
        });

        match read {
            Ok(_) => {
                if let Some(suppressed) = latches.receive_failures.on_success() {
                    tracing::info!(
                        camera = camera_name,
                        topic = topic_name,
                        suppressed,
                        "camera receive recovered"
                    );
                }
            }
            Err(e) => {
                log_regime(
                    &mut latches.receive_failures,
                    camera_name,
                    topic_name,
                    "receive",
                    &e.to_string(),
                );
            }
        }

        if any {
            let finalized = newest.map(|staged| {
                Frame::from_validated(
                    camera_name.to_owned(),
                    staged.seq,
                    staged.observed_at_ns,
                    staged.header_stamp_ns,
                    staged.format,
                    staged.info,
                    staged.bytes,
                )
            });
            let mut store = self.store.lock().unwrap_or_else(PoisonError::into_inner);
            if let Some(slot) = store.get_mut(camera_name) {
                slot.stats.accepted += delta.accepted;
                slot.stats.rejected_oversize += delta.rejected_oversize;
                slot.stats.rejected_format += delta.rejected_format;
                slot.stats.rejected_schema += delta.rejected_schema;
                slot.stats.rejected_malformed += delta.rejected_malformed;
                if let Some(frame) = finalized {
                    slot.latest = Some(frame);
                }
            }
        }

        any
    }
}

#[cfg(test)]
mod tests {
    use super::{
        crc32_ieee, decode_compressed_image, parse_declared_format, parse_header_stamp_ns,
        DecodedPayload, ImageFormat, MIN_COMPRESSED_IMAGE_PAYLOAD,
    };

    #[test]
    fn crc32_matches_standard_ieee_check_values() {
        assert_eq!(crc32_ieee(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32_ieee(b"IEND"), 0xAE42_6082);
    }

    #[test]
    fn declared_format_accepts_png_jpeg_and_ros_compressed_forms_only() {
        for png in [
            "png",
            "PNG",
            " image/png ",
            "rgb8; png compressed",
            "rgba8; PNG compressed rgb8",
        ] {
            assert_eq!(parse_declared_format(png), Some(ImageFormat::Png), "{png}");
        }
        for jpeg in [
            "jpeg",
            "JPEG",
            "jpg",
            "JPG",
            "image/jpeg",
            "rgb8; jpeg compressed bgr8",
            "mono8; jpg compressed",
        ] {
            assert_eq!(
                parse_declared_format(jpeg),
                Some(ImageFormat::Jpeg),
                "{jpeg}"
            );
        }
        for bad in [
            "",
            "   ",
            "webp",
            "bmp",
            "rgb8",
            "image/jpg",
            "; png compressed",
            "rgb8; png",
            "rgb8; png compressed; extra",
            "rgb8; webp compressed",
        ] {
            assert_eq!(parse_declared_format(bad), None, "{bad:?}");
        }
    }

    #[test]
    fn header_stamp_parses_valid_unset_and_invalid_values() {
        assert_eq!(parse_header_stamp_ns(&[]), Ok(None));
        assert_eq!(parse_header_stamp_ns(&[0u8; 7]), Ok(None));
        assert_eq!(parse_header_stamp_ns(&[0u8; 8]), Ok(None));

        let mut valid = [0u8; 8];
        valid[0..4].copy_from_slice(&12i32.to_le_bytes());
        valid[4..8].copy_from_slice(&345_678_901u32.to_le_bytes());
        assert_eq!(parse_header_stamp_ns(&valid), Ok(Some(12_345_678_901)));

        let mut subsec = [0u8; 8];
        subsec[4..8].copy_from_slice(&1u32.to_le_bytes());
        assert_eq!(parse_header_stamp_ns(&subsec), Ok(Some(1)));

        let mut max_valid = [0u8; 8];
        max_valid[0..4].copy_from_slice(&i32::MAX.to_le_bytes());
        max_valid[4..8].copy_from_slice(&999_999_999u32.to_le_bytes());
        assert_eq!(
            parse_header_stamp_ns(&max_valid),
            Ok(Some(2_147_483_647_999_999_999))
        );

        let mut neg = [0u8; 8];
        neg[0..4].copy_from_slice(&(-1i32).to_le_bytes());
        assert!(parse_header_stamp_ns(&neg).is_err());

        let mut bad_ns = [0u8; 8];
        bad_ns[4..8].copy_from_slice(&1_000_000_000u32.to_le_bytes());
        assert!(parse_header_stamp_ns(&bad_ns).is_err());
    }

    #[test]
    fn short_and_misaligned_wire_payloads_are_rejected_without_panicking() {
        assert!(matches!(
            decode_compressed_image(&[]),
            DecodedPayload::Malformed(_)
        ));
        let mut buf = [0u8; MIN_COMPRESSED_IMAGE_PAYLOAD + 16];
        let aligned = buf.as_ptr().align_offset(8);
        let short = &buf[aligned..aligned + MIN_COMPRESSED_IMAGE_PAYLOAD - 1];
        assert!(matches!(
            decode_compressed_image(short),
            DecodedPayload::Malformed(_)
        ));
        let misaligned = &buf[aligned + 1..aligned + 1 + MIN_COMPRESSED_IMAGE_PAYLOAD];
        assert!(matches!(
            decode_compressed_image(misaligned),
            DecodedPayload::Malformed(_)
        ));
        // Offset table entry pointing past payload end (header entry, index 0).
        let corrupt = &mut buf[aligned..aligned + MIN_COMPRESSED_IMAGE_PAYLOAD];
        let entry0 = <super::CompressedImage as super::ShmMessage>::WIRE_FIXED_SIZE;
        corrupt[entry0..entry0 + 4].copy_from_slice(&999_999u32.to_le_bytes());
        corrupt[entry0 + 4..entry0 + 8].copy_from_slice(&128u32.to_le_bytes());
        assert!(matches!(
            decode_compressed_image(corrupt),
            DecodedPayload::Malformed(_)
        ));
        // Offset table entry overlapping the offset table itself (format entry, index 1).
        corrupt.fill(0);
        let entry1 = entry0 + 8;
        corrupt[entry1..entry1 + 4].copy_from_slice(&0u32.to_le_bytes());
        corrupt[entry1 + 4..entry1 + 8].copy_from_slice(&4u32.to_le_bytes());
        assert!(matches!(
            decode_compressed_image(corrupt),
            DecodedPayload::Malformed(_)
        ));
    }
}
