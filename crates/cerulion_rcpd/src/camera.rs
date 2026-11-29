// SPDX-License-Identifier: AGPL-3.0-only
//! Newest-frame camera store and MCP image content builder.

use crate::RcpdError;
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
const NS_PER_SEC: u64 = 1_000_000_000;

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

type SharedStore = Arc<Mutex<BTreeMap<String, Option<(Frame, bool)>>>>;

/// Cheap-to-clone read handle on the newest validated frame per camera.
#[derive(Debug, Clone, Default)]
pub struct CameraFeed(SharedStore);

impl CameraFeed {
    /// Return the newest validated frame for `name`.
    pub fn lookup(&self, name: &str) -> Result<Frame, CameraLookupError> {
        self.lookup_with_visibility(name).map(|(frame, _)| frame)
    }

    pub(crate) fn lookup_with_visibility(
        &self,
        name: &str,
    ) -> Result<(Frame, bool), CameraLookupError> {
        let store = self.0.lock().unwrap_or_else(PoisonError::into_inner);
        let slot = store.get(name).ok_or(CameraLookupError::UnknownCamera)?;
        slot.clone().ok_or(CameraLookupError::NoFrameYet)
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
    pub fn spawn(
        manager: Arc<TransportManager>,
        cameras: BTreeMap<String, String>,
    ) -> Result<Self, RcpdError> {
        for (n, t) in &cameras {
            if n.is_empty() || !t.starts_with('/') {
                return Err(RcpdError::Session {
                    reason: "invalid camera or topic".into(),
                });
            }
        }
        let store: SharedStore = Arc::new(Mutex::new(
            cameras.keys().map(|n| (n.clone(), None)).collect(),
        ));
        let feed = CameraFeed(Arc::clone(&store));
        let stop = Arc::new(AtomicBool::new(false));
        let thread = if cameras.is_empty() {
            None
        } else {
            let (tx, rx) = mpsc::sync_channel(1);
            let t_stop = Arc::clone(&stop);
            let t = std::thread::Builder::new()
                .name("rcp-camera".into())
                .spawn(move || run_camera(manager, cameras, store, t_stop, tx))
                .map_err(RcpdError::ObserverSpawn)?;
            let init = rx.recv().unwrap_or(Err(RcpdError::Session {
                reason: "camera thread exited before opening ports".into(),
            }));
            if let Err(e) = init {
                let _ = t.join();
                return Err(e);
            }
            Some(t)
        };
        Ok(Self { stop, thread, feed })
    }

    /// Return a cheap-to-clone read handle on this host's camera frames.
    pub fn feed(&self) -> CameraFeed {
        self.feed.clone()
    }
}

struct Port {
    name: String,
    topic: String,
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

fn run_camera(
    mgr: Arc<TransportManager>,
    cameras: BTreeMap<String, String>,
    store: SharedStore,
    stop: Arc<AtomicBool>,
    ready: mpsc::SyncSender<Result<(), RcpdError>>,
) {
    let mut ports = Vec::with_capacity(cameras.len());
    for (name, topic) in cameras {
        let failures = FailureRegimeLatch::new();
        let Ok(sub) = open_topic(&mgr, &topic).map_err(|e| _ = ready.send(Err(e))) else {
            return;
        };
        ports.push(Port {
            name,
            topic,
            sub,
            failures,
        });
    }
    let _ = ready.send(Ok(()));
    let mut retry_at = Instant::now() + OPEN_RETRY;
    while !stop.load(Ordering::SeqCst) {
        let now = Instant::now();
        if now >= retry_at {
            retry_at = now + OPEN_RETRY;
            for p in ports.iter_mut().filter(|p| p.sub.is_none()) {
                match open_topic(&mgr, &p.topic) {
                    Ok(Some(sub)) => {
                        if let Some(suppressed) = p.failures.on_success() {
                            tracing::info!(camera = %p.name, topic = %p.topic, suppressed, "camera recovered");
                        }
                        p.sub = Some(sub);
                    }
                    Ok(None) => {}
                    Err(e) => log_failure(&mut p.failures, &p.name, &p.topic, &e.to_string()),
                }
            }
        }
        let mut busy = false;
        for p in &mut ports {
            let Some(sub) = p.sub.as_ref() else { continue };
            let (cam, topic, failures) = (p.name.as_str(), p.topic.as_str(), &mut p.failures);
            let mut newest = None;
            if let Err(e) = sub.try_receive(|msg| {
                busy = true;
                match parse_message(cam, &msg) {
                    Ok(frame) => {
                        if let Some(suppressed) = failures.on_success() {
                            tracing::info!(camera = cam, topic, suppressed, "camera recovered");
                        }
                        // Remember the producer's scope at capture; later teardown
                        // cannot make an excluded image public.
                        let scope = mgr.retain_local_topic_scope(topic, TeardownWait::Never);
                        let visible = mgr.topic_publisher_nodes(topic).is_ok_and(|publishers| {
                            crate::journal::captured_state_visible(
                                matches!(&scope, Ok(None)),
                                msg.origin(),
                                &publishers,
                            )
                        });
                        newest = Some((frame, visible));
                    }
                    Err(reason) => log_failure(failures, cam, topic, reason),
                }
            }) {
                log_failure(failures, cam, topic, &e.to_string());
            }
            if let Some(frame) = newest {
                let mut g = store.lock().unwrap_or_else(PoisonError::into_inner);
                g.insert(p.name.clone(), Some(frame));
            }
        }
        if !busy {
            std::thread::sleep(Duration::from_millis(1));
        }
    }
}

fn parse_message(camera: &str, msg: &ReceivedMessage<'_>) -> Result<Frame, &'static str> {
    let (hdr, payload) = (msg.header(), msg.payload());
    let min = CompressedImage::WIRE_FIXED_SIZE + 8 * CompressedImage::VARIABLE_FIELD_COUNT;
    if hdr.schema_hash != CompressedImage::SCHEMA_HASH || payload.len() < min {
        return Err("not a valid sensor_msgs/CompressedImage");
    }
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let r = CompressedImage::build_reader(payload);
        let data = r.data();
        let (mime_type, width, height) =
            validate_frame(r.format().map_err(|_| "invalid format field")?, data)?;
        Ok(Frame {
            camera: camera.to_owned(),
            seq: u64::from(hdr.sequence),
            observed_at_ns: observed_at_ns(r.header_bytes(), hdr.timestamp_ns),
            mime_type,
            width,
            height,
            sha256: cerud::hash::sha256_hex(data),
            bytes: Arc::from(data),
        })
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

fn observed_at_ns(header_bytes: &[u8], wire_ns: u64) -> u64 {
    if header_bytes.len() < Header::WIRE_FIXED_SIZE {
        return wire_ns;
    }
    let s = Header::build_reader(header_bytes).stamp;
    match u64::try_from(s.sec) {
        Ok(sec) if u64::from(s.nanosec) < NS_PER_SEC && (sec > 0 || s.nanosec > 0) => {
            sec * NS_PER_SEC + u64::from(s.nanosec)
        }
        _ => wire_ns,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn validator_and_stamp_match_vectors_and_reject_bad_inputs() {
        let png = b"\x89PNG\r\n\x1a\n\0\0\0\rIHDR\0\0\0\x03\0\0\0\x02\x08\0\0\0\0\xb8\x1f9\xc6";
        let jpg0 = b"\xff\xd8\xff\xc0\0\x0b\x08\0\x09\0\x10\x01\x01\x11\0\xff\xd9";
        let jpg2 = b"\xff\xd8\xff\xe0\0\x06JFIF\xff\xff\xc2\0\x0b\x0c\x01\xe0\x02\x80\x01\x01\x11\0\xff\xd9";
        for (f, b, want) in [
            ("png", &png[..], ("image/png", 3, 2)),
            ("rgb8; PNG compressed", &png[..], ("image/png", 3, 2)),
            ("jpeg", &jpg0[..], ("image/jpeg", 16, 9)),
            (
                "rgb8; jpg compressed bgr8",
                &jpg2[..],
                ("image/jpeg", 640, 480),
            ),
        ] {
            assert_eq!(validate_frame(f, b), Ok(want), "{f}");
        }
        let mut cap = png.to_vec();
        cap.resize(MAX_FRAME_BYTES, 0);
        assert_eq!(validate_frame("image/png", &cap), Ok(("image/png", 3, 2)));
        cap.push(0);
        assert!(validate_frame("image/png", &cap).is_err());
        let (mut zero_w, mut sof3) = (png.to_vec(), jpg0.to_vec());
        (zero_w[19], sof3[3]) = (0, 0xC3);
        for f in ["jpeg", "webp", ""] {
            assert!(validate_frame(f, png).is_err());
        }
        for b in [&png[..32], &zero_w, &jpg0[..], b"RIFF....WEBP"] {
            assert!(validate_frame("png", b).is_err());
        }
        for b in [&sof3[..], b"\xff\xd8", b"\xff\xd8\xff\xda\0\x02"] {
            assert!(validate_frame("jpeg", b).is_err());
        }
        let mk = |sec: i32, ns: u32| [sec.to_le_bytes(), ns.to_le_bytes()].concat();
        assert_eq!(observed_at_ns(&mk(12, 345), 99), 12_000_000_345);
        for raw in [&[][..], &mk(0, 0), &mk(-1, 0), &mk(1, NS_PER_SEC as u32)] {
            assert_eq!(observed_at_ns(raw, 99), 99);
        }
    }
}
