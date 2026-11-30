// SPDX-License-Identifier: AGPL-3.0-only
//! Newest-frame camera store and MCP image content builder.

use crate::{manifest::DriverConfig, BodyView, RcpdError};
use base64::Engine as _;
use cerulion_core::transport::{
    failure_regime_latch::{FailureRegimeLatch, RegimeDecision},
    TeardownWait,
};
use cerulion_core::{message::ShmMessage, CerulionSubscriber, ReceivedMessage, TransportManager};
use native_ros2_messages::{sensor_msgs::CompressedImage, std_msgs::Header};
use rmcp::model::ContentBlock;
use serde::Serialize;
use std::collections::BTreeMap;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    mpsc, Arc, Mutex, PoisonError,
};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

/// Maximum encoded image size accepted per camera frame, in bytes (4 MiB).
pub const MAX_FRAME_BYTES: usize = 4 * 1024 * 1024;
const OPEN_RETRY: Duration = Duration::from_millis(10);
/// The longest camera topic the transport can name: its service names hold
/// 255 characters, less the `/event` suffix.
pub(crate) const MAX_TOPIC_BYTES: usize = 249;
/// The most frames one colour or depth queue gives up per pass of the camera thread,
/// so a camera that publishes faster than the thread reads cannot hold up
/// the store, the other cameras or a stop.
const DRAIN_BATCH: usize = 8;
const NANOS_PER_SECOND: u64 = 1_000_000_000;

/// Why [`CameraFeed::lookup`] returned no frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum CameraLookupError {
    #[error("unknown camera")]
    UnknownCamera,
    #[error("camera has no frame yet")]
    NoFrameYet,
}

/// One validated camera frame ready for `look` (serializes metadata in wire JSON order).
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Frame {
    pub camera: String,
    pub seq: u64,
    pub observed_at_ns: u64,
    pub mime_type: &'static str,
    pub width: u32,
    pub height: u32,
    pub sha256: String,
    /// A registered depth stream covers the pixels of this colour image.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub depth: bool,
    #[serde(skip)]
    pub bytes: Arc<[u8]>,
}

/// Convert `frame` into the `look` MCP blocks: JSON metadata text, then Base64 image.
pub fn frame_to_mcp_content(frame: &Frame) -> Vec<ContentBlock> {
    let json = serde_json::to_string(frame).unwrap_or_else(|e| {
        tracing::error!(error = %e, "camera metadata did not serialize");
        String::from("{}")
    });
    let b64 = base64::engine::general_purpose::STANDARD.encode(&frame.bytes);
    vec![
        ContentBlock::text(json),
        ContentBlock::image(b64, frame.mime_type),
    ]
}

/// One camera's topic and its newest validated frame, with whether its
/// producer admitted remote access when it was captured.
#[derive(Debug, Default)]
struct Slot {
    topic: String,
    newest: Option<CapturedFrame>,
}

#[derive(Debug, Clone)]
pub(crate) struct CapturedFrame {
    pub(crate) frame: Frame,
    pub(crate) remotely_visible: bool,
    pub(crate) source_stamp_ns: Option<u64>,
    pub(crate) arrived: Instant,
}

type SharedStore = Arc<Mutex<BTreeMap<String, Slot>>>;

/// Cheap-to-clone read handle on the newest validated frame per camera.
#[derive(Debug, Clone, Default)]
pub struct CameraFeed {
    colour: SharedStore,
    depth: SharedStore,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Band {
    Colour,
    Depth,
}

struct Input {
    name: String,
    topic: String,
    band: Band,
    dimensions: Option<[u32; 2]>,
}

impl CameraFeed {
    fn store(&self, band: Band) -> &SharedStore {
        match band {
            Band::Colour => &self.colour,
            Band::Depth => &self.depth,
        }
    }

    /// Return the newest validated frame for `name`.
    pub fn lookup(&self, name: &str) -> Result<Frame, CameraLookupError> {
        self.capture(name, Band::Colour)
            .map(|capture| capture.frame)
    }

    pub(crate) fn capture(
        &self,
        name: &str,
        band: Band,
    ) -> Result<CapturedFrame, CameraLookupError> {
        let store = self
            .store(band)
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        let slot = store.get(name).ok_or(CameraLookupError::UnknownCamera)?;
        slot.newest.clone().ok_or(CameraLookupError::NoFrameYet)
    }

    /// The topic of camera `name`, if it is configured.
    pub(crate) fn topic(&self, name: &str, band: Band) -> Option<String> {
        let store = self
            .store(band)
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        store.get(name).map(|slot| slot.topic.clone())
    }
}

/// Owns the `rcp-camera` subscriber thread; dropping it stops and joins cleanly.
#[derive(Debug)]
pub struct CameraHost {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
    feed: CameraFeed,
}

impl Drop for CameraHost {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::SeqCst);
        if self.thread.take().is_some_and(|t| t.join().is_err()) {
            tracing::error!("camera polling thread panicked");
        }
    }
}

impl CameraHost {
    /// Start the `rcp-camera` thread for `cameras` (name to absolute topic).
    ///
    /// Returns once every camera has had its first subscribe. Only an invalid
    /// name or topic is an error. A camera is never load-bearing for start: a
    /// topic that cannot be subscribed leaves that camera empty, is logged and
    /// is retried, and a thread that cannot start leaves every camera empty.
    ///
    /// # Errors
    ///
    /// [`RcpdError::Session`] for an empty camera name, or a topic that is not
    /// absolute or is longer than the transport can name.
    pub fn spawn(
        manager: Arc<TransportManager>,
        cameras: BTreeMap<String, String>,
    ) -> Result<Self, RcpdError> {
        Self::start(
            manager,
            cameras
                .into_iter()
                .map(|(name, topic)| Input {
                    name,
                    topic,
                    band: Band::Colour,
                    dimensions: None,
                })
                .collect(),
        )
    }

    /// Subscribe to the colour and registered depth topics of a validated arm driver.
    ///
    /// # Errors
    ///
    /// Refuses an invalid topic or a depth camera without Body calibration.
    pub fn for_driver(
        manager: Arc<TransportManager>,
        driver: &DriverConfig,
        body: &BodyView,
    ) -> Result<Self, RcpdError> {
        let mut inputs = Vec::new();
        for (name, topic) in &driver.cameras {
            let mut dimensions = None;
            if let Some(depth) = driver.depth.get(name) {
                let (i, _) = body
                    .camera_calibration(name)
                    .ok_or_else(|| RcpdError::Session {
                        reason: format!("depth camera {name:?} needs calibration"),
                    })?;
                dimensions = Some([i.width, i.height]);
                inputs.push(Input {
                    name: name.clone(),
                    topic: depth.clone(),
                    band: Band::Depth,
                    dimensions,
                });
            }
            inputs.push(Input {
                name: name.clone(),
                topic: topic.clone(),
                band: Band::Colour,
                dimensions,
            });
        }
        Self::start(manager, inputs)
    }

    fn start(manager: Arc<TransportManager>, inputs: Vec<Input>) -> Result<Self, RcpdError> {
        let feed = CameraFeed::default();
        for i in &inputs {
            if i.name.is_empty() || !i.topic.starts_with('/') || i.topic.len() > MAX_TOPIC_BYTES {
                return Err(RcpdError::Session {
                    reason: "invalid camera or topic".into(),
                });
            }
            feed.store(i.band)
                .lock()
                .unwrap_or_else(PoisonError::into_inner)
                .insert(
                    i.name.clone(),
                    Slot {
                        topic: i.topic.clone(),
                        newest: None,
                    },
                );
        }
        let stop = Arc::new(AtomicBool::new(false));
        let thread = if inputs.is_empty() {
            None
        } else {
            let t_stop = Arc::clone(&stop);
            let store = feed.clone();
            let (ready_tx, ready_rx) = mpsc::sync_channel(1);
            match std::thread::Builder::new()
                .name("rcp-camera".into())
                .spawn(move || run_camera(manager, inputs, store, t_stop, ready_tx))
            {
                Ok(t) => {
                    // A frame published once this returns is read.
                    if ready_rx.recv().is_err() {
                        tracing::error!(
                            "the camera thread stopped before its first pass; every camera \
                             stays empty"
                        );
                    }
                    Some(t)
                }
                Err(e) => {
                    tracing::error!(
                        error = %e,
                        "the camera thread did not start; every camera stays empty"
                    );
                    None
                }
            }
        };
        Ok(Self { stop, thread, feed })
    }

    /// Return a cheap-to-clone read handle on this host's camera frames.
    pub fn feed(&self) -> CameraFeed {
        self.feed.clone()
    }
}

struct Port {
    input: Input,
    sub: Option<CerulionSubscriber>,
    failures: FailureRegimeLatch,
}

fn open_topic(m: &TransportManager, t: &str) -> Result<Option<CerulionSubscriber>, RcpdError> {
    match m.create_subscriber_open_only(t) {
        Ok(sub) => Ok(Some(sub)),
        Err(_) if m.data_service_missing(t) => Ok(None),
        Err(_) => Ok(Some(m.create_subscriber_open_only(t)?)),
    }
}

fn log_failure(latch: &mut FailureRegimeLatch, camera: &str, topic: &str, error: &str) {
    match latch.on_failure() {
        RegimeDecision::Loud => tracing::warn!(camera, topic, error, "camera failure"),
        RegimeDecision::StillFailing { total, suppressed } => tracing::warn!(
            camera,
            topic,
            error,
            total_failures = total,
            suppressed,
            "camera failure"
        ),
        RegimeDecision::Suppressed { suppressed } => {
            tracing::debug!(camera, topic, error, suppressed, "camera failure");
        }
    }
}

/// Read at most `max` frames with `take_one`, which says whether it read
/// one; stop early at an empty queue or an error, which is returned.
fn drain_batch<E>(max: usize, mut take_one: impl FnMut() -> Result<bool, E>) -> Result<(), E> {
    for _ in 0..max {
        if !take_one()? {
            break;
        }
    }
    Ok(())
}

fn run_camera(
    mgr: Arc<TransportManager>,
    inputs: Vec<Input>,
    store: CameraFeed,
    stop: Arc<AtomicBool>,
    ready: mpsc::SyncSender<()>,
) {
    let mut ports = Vec::with_capacity(inputs.len());
    for input in inputs {
        let mut failures = FailureRegimeLatch::new();
        // A camera that cannot subscribe now stays empty and is retried
        // below; it never stops the daemon from serving.
        let sub = open_topic(&mgr, &input.topic).unwrap_or_else(|e| {
            log_failure(&mut failures, &input.name, &input.topic, &e.to_string());
            None
        });
        ports.push(Port {
            input,
            sub,
            failures,
        });
    }
    let _ = ready.send(());
    let mut retry_at = Instant::now() + OPEN_RETRY;
    while !stop.load(Ordering::SeqCst) {
        let now = Instant::now();
        if now >= retry_at {
            retry_at = now + OPEN_RETRY;
            for p in ports.iter_mut().filter(|p| p.sub.is_none()) {
                match open_topic(&mgr, &p.input.topic) {
                    Ok(Some(sub)) => {
                        if let Some(suppressed) = p.failures.on_success() {
                            tracing::info!(camera = %p.input.name, topic = %p.input.topic, suppressed, "camera recovered");
                        }
                        p.sub = Some(sub);
                    }
                    Ok(None) => {}
                    Err(e) => log_failure(
                        &mut p.failures,
                        &p.input.name,
                        &p.input.topic,
                        &e.to_string(),
                    ),
                }
            }
        }
        let mut busy = false;
        for p in &mut ports {
            if stop.load(Ordering::SeqCst) {
                return;
            }
            let Some(sub) = p.sub.as_ref() else { continue };
            let (cam, topic, failures) = (
                p.input.name.as_str(),
                p.input.topic.as_str(),
                &mut p.failures,
            );
            let mut newest = None;
            let read = drain_batch(DRAIN_BATCH, || {
                sub.try_receive_one(|msg| {
                    busy = true;
                    match parse_message(&p.input, &msg) {
                        Ok((frame, source_stamp_ns)) => {
                            if let Some(suppressed) = failures.on_success() {
                                tracing::info!(camera = cam, topic, suppressed, "camera recovered");
                            }
                            // Remember the producer's scope at capture; later teardown
                            // cannot make an excluded image public.
                            let scope = mgr.retain_local_topic_scope(topic, TeardownWait::Never);
                            let visible =
                                mgr.topic_publisher_nodes(topic).is_ok_and(|publishers| {
                                    crate::journal::captured_state_visible(
                                        matches!(&scope, Ok(None)),
                                        msg.origin(),
                                        &publishers,
                                    )
                                });
                            newest = Some(CapturedFrame {
                                frame,
                                remotely_visible: visible,
                                source_stamp_ns,
                                arrived: Instant::now(),
                            });
                        }
                        Err(reason) => log_failure(failures, cam, topic, reason),
                    }
                })
            });
            if let Err(e) = read {
                log_failure(failures, cam, topic, &e.to_string());
            }
            if let Some(frame) = newest {
                let mut g = store
                    .store(p.input.band)
                    .lock()
                    .unwrap_or_else(PoisonError::into_inner);
                if let Some(slot) = g.get_mut(&p.input.name) {
                    slot.newest = Some(frame);
                }
            }
        }
        if !busy {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

impl Input {
    fn validate(
        &self,
        format: &str,
        data: &[u8],
    ) -> Result<(&'static str, u32, u32), &'static str> {
        let (mime_type, width, height) = validate_frame(format, data)?;
        if self.dimensions.is_some_and(|size| size != [width, height]) {
            return Err("image dimensions differ from the camera calibration");
        }
        if self.band == Band::Depth
            && (format != "16UC1; png compressed"
                || mime_type != "image/png"
                || data[24..26] != [16, 0])
        {
            return Err("expected a registered 16-bit greyscale depth PNG");
        }
        Ok((mime_type, width, height))
    }
}

fn parse_message(
    input: &Input,
    msg: &ReceivedMessage<'_>,
) -> Result<(Frame, Option<u64>), &'static str> {
    let (hdr, payload) = (msg.header(), msg.payload());
    let min = CompressedImage::WIRE_FIXED_SIZE + 8 * CompressedImage::VARIABLE_FIELD_COUNT;
    if hdr.schema_hash != CompressedImage::SCHEMA_HASH || payload.len() < min {
        return Err("not a valid sensor_msgs/CompressedImage");
    }
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let r = CompressedImage::build_reader(payload);
        let data = r.data();
        let format = r.format().map_err(|_| "invalid format field")?;
        let (mime_type, width, height) = input.validate(format, data)?;
        let source_stamp_ns = source_stamp_ns(r.header_bytes());
        Ok((
            Frame {
                camera: input.name.clone(),
                seq: u64::from(hdr.sequence),
                observed_at_ns: source_stamp_ns.unwrap_or(hdr.timestamp_ns),
                mime_type,
                width,
                height,
                sha256: cerud::hash::sha256_hex(data),
                depth: input.band == Band::Colour && input.dimensions.is_some(),
                bytes: Arc::from(data),
            },
            source_stamp_ns,
        ))
    }))
    .unwrap_or(Err("the reader refused the payload"))
}

fn declared_mime(format: &str) -> Option<&'static str> {
    let (eq, s) = (str::eq_ignore_ascii_case, format.trim());
    let (c, raw) = match s.split_once(';') {
        None => (s, true),
        Some((o, r)) if !o.trim().is_empty() && !r.contains(';') => {
            let mut t = r.split_ascii_whitespace();
            let (c, k) = (t.next()?, t.next()?);
            (eq(k, "compressed").then_some(c)?, false)
        }
        Some(_) => return None,
    };
    if eq(c, "png") || (raw && eq(c, "image/png")) {
        return Some("image/png");
    }
    (eq(c, "jpeg") || eq(c, "jpg") || (raw && eq(c, "image/jpeg"))).then_some("image/jpeg")
}

fn parse_png_ihdr(b: &[u8]) -> Result<(u32, u32), &'static str> {
    let be32 = |o: usize| u32::from_be_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
    if b.len() < 33 || be32(8) != 13 || &b[12..16] != b"IHDR" {
        return Err("invalid PNG IHDR");
    }
    let (w, h, dim) = (be32(16), be32(20), 1..=0x7FFF_FFFF);
    let ok_d = matches!(
        (b[25], b[24]),
        (0, 1 | 2 | 4 | 8 | 16) | (2 | 4 | 6, 8 | 16) | (3, 1 | 2 | 4 | 8)
    );
    let ok = ok_d && dim.contains(&w) && dim.contains(&h) && b[26..28] == [0, 0] && b[28] <= 1;
    ok.then_some((w, h)).ok_or("invalid PNG IHDR")
}

fn parse_jpeg_sof(b: &[u8]) -> Result<(u32, u32), &'static str> {
    let be16 = |s: &[u8]| u32::from(u16::from_be_bytes([s[0], s[1]]));
    let mut i = 2;
    while b.get(i) == Some(&0xFF) {
        while b.get(i + 1) == Some(&0xFF) {
            i += 1;
        }
        let &m = b.get(i + 1).ok_or("truncated JPEG")?;
        i += 2;
        match m {
            0x01 | 0xD0..=0xD7 => continue,
            0x00 | 0xD8 | 0xD9 | 0xDA => return Err("no SOF0/SOF2"),
            _ => {}
        }
        let len = be16(b.get(i..i + 2).ok_or("truncated JPEG")?) as usize;
        let end = i.checked_add(len).filter(|_| len >= 2).ok_or("bad JPEG")?;
        let seg = b.get(i + 2..end).ok_or("truncated JPEG")?;
        match m {
            0xC0 | 0xC2 => {
                if seg.len() < 6 || !(seg[0] == 8 || (m == 0xC2 && seg[0] == 12)) {
                    return Err("invalid JPEG SOF");
                }
                let (h, w, c) = (be16(&seg[1..]), be16(&seg[3..]), usize::from(seg[5]));
                let ok = w > 0 && h > 0 && c > 0 && seg.len() == 6 + 3 * c;
                return ok.then_some((w, h)).ok_or("invalid JPEG SOF");
            }
            0xC1 | 0xC3 | 0xC5..=0xC7 | 0xC9..=0xCB | 0xCD..=0xCF => return Err("unsupported SOF"),
            _ => i = end,
        }
    }
    Err("expected JPEG marker")
}

fn validate_frame(format: &str, bytes: &[u8]) -> Result<(&'static str, u32, u32), &'static str> {
    if bytes.len() > MAX_FRAME_BYTES {
        return Err("frame exceeds MAX_FRAME_BYTES");
    }
    let want = declared_mime(format).ok_or("unsupported declared format")?;
    let (got, (w, h)) = if bytes.starts_with(b"\x89PNG\r\n\x1a\n") {
        ("image/png", parse_png_ihdr(bytes)?)
    } else if bytes.starts_with(&[0xFF, 0xD8]) {
        ("image/jpeg", parse_jpeg_sof(bytes)?)
    } else {
        return Err("bytes are neither PNG nor JPEG");
    };
    (got == want)
        .then_some((got, w, h))
        .ok_or("format mismatch")
}

fn source_stamp_ns(header_bytes: &[u8]) -> Option<u64> {
    if header_bytes.len() < Header::WIRE_FIXED_SIZE {
        return None;
    }
    let s = Header::build_reader(header_bytes).stamp;
    match u64::try_from(s.sec) {
        Ok(sec) if u64::from(s.nanosec) < NANOS_PER_SECOND && (sec > 0 || s.nanosec > 0) => {
            Some(sec * NANOS_PER_SECOND + u64::from(s.nanosec))
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const INVALID_IHDR: Result<(u32, u32), &str> = Err("invalid PNG IHDR");

    #[test]
    fn one_pass_reads_at_most_a_batch_from_a_camera() {
        // docs/rcp.md, Camera images: each colour or depth topic is read at
        // most eight frames per pass.
        for (queued, error_at, reads, result) in [
            // A camera that never runs dry gives up one batch, no more.
            (usize::MAX, None, DRAIN_BATCH, Ok(())),
            (3, None, 4, Ok(())),
            (0, None, 1, Ok(())),
            (DRAIN_BATCH, None, DRAIN_BATCH, Ok(())),
            (usize::MAX, Some(2), 3, Err("receive failed")),
        ] {
            for _ in 0..2 {
                let mut calls = 0;
                let read = drain_batch(DRAIN_BATCH, || {
                    calls += 1;
                    if error_at == Some(calls - 1) {
                        return Err("receive failed");
                    }
                    Ok(calls <= queued)
                });
                assert_eq!((calls, read), (reads, result), "{queued} {error_at:?}");
            }
        }
        assert_eq!(DRAIN_BATCH, 8);
    }

    /// A PNG signature and IHDR chunk (W3C PNG, 11.2.2 IHDR) with a zero
    /// CRC, which the header check does not read.
    fn ihdr(width: u32, height: u32, depth: u8, colour: u8, method: [u8; 3]) -> Vec<u8> {
        let mut png = b"\x89PNG\r\n\x1a\n\0\0\0\x0dIHDR".to_vec();
        png.extend(width.to_be_bytes());
        png.extend(height.to_be_bytes());
        png.extend([depth, colour]);
        png.extend(method);
        png.extend([0; 4]);
        png
    }

    #[test]
    fn registered_colour_and_depth_share_geometry_but_not_encoding() {
        // docs/rcp.md, Camera images: registered depth has the calibrated size
        // and exact greyscale sample type. Colour keeps its normal encoding.
        let mut input = Input {
            name: "front".into(),
            topic: "/d".into(),
            band: Band::Depth,
            dimensions: Some([3, 2]),
        };
        let fmt = "16UC1; png compressed";
        let depth = ihdr(3, 2, 16, 0, [0; 3]);
        let rgb = ihdr(3, 2, 8, 2, [0; 3]);
        for _ in 0..2 {
            assert_eq!(input.validate(fmt, &depth), Ok(("image/png", 3, 2)));
            for (declared, data) in [
                (fmt, rgb.as_slice()),
                ("png", &depth),
                (fmt, &ihdr(2, 3, 16, 0, [0; 3])),
                (fmt, &ihdr(3, 2, 16, 2, [0; 3])),
            ] {
                assert!(input.validate(declared, data).is_err());
            }
        }
        input.band = Band::Colour;
        assert_eq!(input.validate("png", &rgb), Ok(("image/png", 3, 2)));
        assert!(input.validate("png", &ihdr(3, 3, 8, 2, [0; 3])).is_err());
    }

    #[test]
    fn a_png_header_follows_the_ihdr_rules() {
        // W3C PNG 11.2.2: allowed bit depths per colour type, dimensions in
        // 1..=2^31-1, compression and filter method 0, interlace 0 or 1.
        let plain = [0, 0, 0];
        for (depth, colour, ok) in [
            (1, 0, true),
            (8, 0, true),
            (16, 0, true),
            (3, 0, false),
            (8, 1, false),
            (8, 2, true),
            (16, 2, true),
            (4, 2, false),
            (1, 3, true),
            (8, 3, true),
            (16, 3, false),
            (8, 4, true),
            (2, 4, false),
            (8, 5, false),
            (16, 6, true),
            (1, 6, false),
            (8, 7, false),
        ] {
            let expected = if ok { Ok((3, 2)) } else { INVALID_IHDR };
            assert_eq!(
                parse_png_ihdr(&ihdr(3, 2, depth, colour, plain)),
                expected,
                "{depth} {colour}"
            );
        }
        for (width, height, method, expected) in [
            (0x7FFF_FFFF, 1, plain, Ok((0x7FFF_FFFF, 1))),
            (0x8000_0000, 1, plain, INVALID_IHDR),
            (1, 0x8000_0000, plain, INVALID_IHDR),
            (0, 2, plain, INVALID_IHDR),
            (3, 0, plain, INVALID_IHDR),
            (3, 2, [1, 0, 0], INVALID_IHDR),
            (3, 2, [0, 1, 0], INVALID_IHDR),
            (3, 2, [0, 0, 1], Ok((3, 2))),
            (3, 2, [0, 0, 2], INVALID_IHDR),
        ] {
            assert_eq!(parse_png_ihdr(&ihdr(width, height, 8, 0, method)), expected);
        }
        let valid = ihdr(3, 2, 8, 0, plain);
        let mut short_length = valid.clone();
        short_length[11] = 12;
        let mut other_chunk = valid.clone();
        other_chunk[15] = b'X';
        for bytes in [&valid[..32], &short_length, &other_chunk] {
            assert_eq!(parse_png_ihdr(bytes), INVALID_IHDR);
        }
    }

    #[test]
    fn a_jpeg_header_needs_a_baseline_or_progressive_frame() {
        // ITU-T T.81 B.1.1 (markers, fill bytes, standalone markers) and B.2.2
        // (frame header: Lf = 8 + 3 Nf; P = 8 for SOF0, 8 or 12 for SOF2).
        let sof0 = b"\xff\xd8\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0\xff\xd9";
        let sof2_12 = b"\xff\xd8\xff\xc2\0\x0b\x0c\0\x09\0\x10\x01\x01\x11\0";
        let three = b"\xff\xd8\xff\xc0\0\x11\x08\0\x09\0\x10\x03\x01\x22\0\x02\x11\x01\x03\x11\x01";
        let app0 = b"\xff\xd8\xff\xe0\0\x06JFIF\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0";
        let fill = b"\xff\xd8\xff\xff\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0";
        let standalone = b"\xff\xd8\xff\x01\xff\xd0\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0";
        let tables = b"\xff\xd8\xff\xc4\0\x02\xff\xc8\0\x02\xff\xcc\0\x02\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0";
        for bytes in [&sof0[..], sof2_12, three, app0, fill, standalone, tables] {
            assert_eq!(parse_jpeg_sof(bytes), Ok((16, 9)), "{bytes:x?}");
        }
        let invalid = Err("invalid JPEG SOF");
        for (bytes, expected) in [
            (
                &b"\xff\xd8\xff\xc0\0\x0b\x0c\0\x09\0\x10\x01\x01\x11\0"[..],
                invalid,
            ),
            (b"\xff\xd8\xff\xc0\0\x08\x08\0\x09\0\x10\x00", invalid),
            (
                b"\xff\xd8\xff\xc0\0\x0e\x08\0\x09\0\x10\x01\x01\x11\0\0\0\0",
                invalid,
            ),
            (
                b"\xff\xd8\xff\xc0\0\x0b\x08\0\0\0\x10\x01\x01\x11\0",
                invalid,
            ),
            (
                b"\xff\xd8\xff\xc0\0\x0b\x08\0\x09\0\0\x01\x01\x11\0",
                invalid,
            ),
            (b"\xff\xd8\xff\xc0\0\x07\x08\0\x09\0\x10", invalid),
            (b"\xff\xd8\xff\xda\0\x02", Err("no SOF0/SOF2")),
            (b"\xff\xd8\xff\xd9", Err("no SOF0/SOF2")),
            (b"\xff\xd8\xff\xd8", Err("no SOF0/SOF2")),
            (b"\xff\xd8\xff\x00", Err("no SOF0/SOF2")),
            (b"\xff\xd8\xff", Err("truncated JPEG")),
            (b"\xff\xd8\xff\xc0", Err("truncated JPEG")),
            (b"\xff\xd8\xff\xc0\0\x0b\x08\0", Err("truncated JPEG")),
            (b"\xff\xd8\xff\xe0\0\x01", Err("bad JPEG")),
            (b"\xff\xd8", Err("expected JPEG marker")),
            (b"\xff\xd8\x00", Err("expected JPEG marker")),
        ] {
            assert_eq!(parse_jpeg_sof(bytes), expected, "{bytes:x?}");
        }
        for marker in [
            0xC1, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF,
        ] {
            let mut other = sof0.to_vec();
            other[3] = marker;
            assert_eq!(parse_jpeg_sof(&other), Err("unsupported SOF"), "{marker:x}");
        }
    }

    #[test]
    fn the_declared_format_names_png_or_jpeg() {
        // sensor_msgs/CompressedImage: `format` is `jpeg`, `png`, or
        // `<pixel format>; <codec> compressed [<pixel format>]`.
        let (png, jpeg) = (Some("image/png"), Some("image/jpeg"));
        for (format, expected) in [
            ("png", png),
            (" PNG ", png),
            ("image/png", png),
            ("jpeg", jpeg),
            ("JPG", jpeg),
            ("image/jpeg", jpeg),
            ("rgb8; png compressed", png),
            ("bgr8; jpeg compressed bgr8", jpeg),
            ("rgb8; jpg compressed", jpeg),
            ("rgb8; png", None),
            ("rgb8; png raw", None),
            ("; png compressed", None),
            ("rgb8; png compressed; x", None),
            ("rgb8; image/png compressed", None),
            ("rgb8;", None),
            ("webp", None),
            ("", None),
        ] {
            assert_eq!(declared_mime(format), expected, "{format:?}");
        }
    }

    #[test]
    fn a_frame_must_match_its_declared_format_within_the_size_cap() {
        // docs/rcp.md, Camera images: PNG or JPEG bytes as declared, up to
        // MAX_FRAME_BYTES.
        let png = ihdr(3, 2, 8, 0, [0, 0, 0]);
        let jpeg = b"\xff\xd8\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0\xff\xd9";
        let mut capped = png.clone();
        capped.resize(MAX_FRAME_BYTES, 0);
        let mut over = capped.clone();
        over.push(0);
        for (format, bytes, expected) in [
            ("png", &png[..], Ok(("image/png", 3, 2))),
            (
                "rgb8; jpeg compressed",
                &jpeg[..],
                Ok(("image/jpeg", 16, 9)),
            ),
            ("png", &capped, Ok(("image/png", 3, 2))),
            ("png", &over, Err("frame exceeds MAX_FRAME_BYTES")),
            ("jpeg", &png, Err("format mismatch")),
            ("png", &jpeg[..], Err("format mismatch")),
            ("webp", &png, Err("unsupported declared format")),
            (
                "png",
                b"RIFF....WEBP",
                Err("bytes are neither PNG nor JPEG"),
            ),
            ("png", &png[..20], Err("invalid PNG IHDR")),
        ] {
            assert_eq!(validate_frame(format, bytes), expected, "{format}");
        }
    }

    #[test]
    fn only_a_valid_nonzero_header_stamp_identifies_the_source_capture_time() {
        let mk = |sec: i32, ns: u32| [sec.to_le_bytes(), ns.to_le_bytes()].concat();
        assert_eq!(source_stamp_ns(&mk(12, 345)), Some(12_000_000_345));
        assert_eq!(source_stamp_ns(&mk(0, 1)), Some(1));
        for raw in [
            &[][..],
            &mk(0, 0),
            &mk(-1, 0),
            &mk(1, NANOS_PER_SECOND as u32),
        ] {
            assert_eq!(source_stamp_ns(raw), None);
        }
    }
}
