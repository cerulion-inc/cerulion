//! The byte protocol between this node and its MuJoCo worker, and the rule
//! that turns `joint_target` frames into setpoints. The worker's side is
//! `worker/wire.py`, which carries a copy of these numbers.
//!
//! Every frame, in both directions, is `u32 len` (the bytes after the length
//! field), `u8 kind`, then the body. Little-endian; floats are IEEE 754 `f64`.
//!
//! | kind | body |
//! |---|---|
//! | `H` hello, worker to node, first and once | `u16 version`, `u8 count`, then per joint name `u8 len` + UTF-8 |
//! | `J` joint state, worker to node | `u64 sim_time_ns`, `u8 count`, then per joint `f64` position, velocity, effort, in hello order |
//! | `I` camera pair, worker to node | `u64 sim_time_ns`, `u8 camera` (index in [`CAMERAS`]), `u32 rgb_len`, then the RGB and depth PNGs |
//! | `T` object truth, worker to node | the `/world/truth` JSON, UTF-8 |
//! | `B` bye, worker to node: the viewer window was closed | empty |
//! | `S` setpoints, node to worker | `u8 count`, then per joint `u8 joint` (hello index), `f64 position` |

use std::fmt;
use std::ops::Range;

/// The protocol version both sides speak. A hello with another one is refused.
pub const PROTOCOL_VERSION: u16 = 2;
/// The largest `len` either side accepts; a larger one means a broken stream.
pub const MAX_FRAME_LEN: usize = 8 * 1024 * 1024;
/// The most joints a hello may name.
pub const MAX_JOINTS: usize = 32;
/// The largest setpoint frame: prefix, count and one entry per joint.
pub const SETPOINT_FRAME_MAX: usize = 6 + MAX_JOINTS * 9;
/// Camera frame IDs, in the order of an image frame's camera byte.
pub const CAMERAS: [&str; 2] = ["front", "wrist"];

const PNG_SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1a, b'\n'];
const JOINT_SAMPLE_LEN: usize = 24;
const CAMERA_HEADER_LEN: usize = 13;

/// A byte stream that breaks the protocol: the worker and the node disagree,
/// so the node stops rather than guess.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ProtoError {
    /// A length field of zero or above [`MAX_FRAME_LEN`].
    FrameLen(usize),
    /// A kind byte this side does not know.
    UnknownKind(u8),
    /// A frame of this kind whose body is not as long as its fields say.
    BadLength(char),
    /// A hello for another protocol version.
    BadVersion(u16),
    /// A hello joint name that is empty, not UTF-8 or repeated.
    BadName,
    /// An image frame for a camera index past [`CAMERAS`].
    UnknownCamera(u8),
    /// An image frame that does not hold a PNG file.
    NotPng,
    /// A truth frame that is not UTF-8.
    NotUtf8,
    /// A frame out of order: before the hello, a second hello, or after the bye.
    Order(&'static str),
}

/// Split the first whole frame off `buf` as `(kind, body)`; `None` until all
/// of its bytes are there.
pub fn next_frame(buf: &[u8]) -> Result<Option<(u8, &[u8])>, ProtoError> {
    let Some(len) = buf.get(..4) else {
        return Ok(None);
    };
    let len = u32::from_le_bytes([len[0], len[1], len[2], len[3]]) as usize;
    if len == 0 || len > MAX_FRAME_LEN {
        return Err(ProtoError::FrameLen(len));
    }
    Ok(buf.get(4..4 + len).map(|f| (f[0], &f[1..])))
}

/// PNG ranges in the same snapshot, so discarding an older pair cannot
/// separate a colour frame from its depth frame.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CameraFrame {
    pub sim_time_ns: u64,
    pub rgb: Range<usize>,
    pub depth: Range<usize>,
}

/// What one scan of the bytes read so far found. Ranges index those bytes;
/// only the newest frame of each kind is kept.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Scan {
    /// Bytes of whole frames at the front; the rest is a frame still arriving.
    pub consumed: usize,
    /// The hello arrived in this scan.
    pub hello: bool,
    /// The newest joint state: its sim time and its samples.
    pub joints: Option<(u64, Range<usize>)>,
    /// The newest camera pair per [`CAMERAS`] index.
    pub images: [Option<CameraFrame>; 2],
    /// The newest truth JSON.
    pub truth: Option<Range<usize>>,
    /// The worker said goodbye.
    pub bye: bool,
    /// Frames a newer frame of the same kind replaced in this scan.
    pub superseded: u64,
}

/// The hello's joint names, once it arrived.
#[derive(Debug, Default)]
pub struct Stream {
    joints: Option<Vec<String>>,
}

impl Stream {
    /// The World's joints, in worker order, after the hello.
    pub fn joints(&self) -> Option<&[String]> {
        self.joints.as_deref()
    }

    /// Read every whole frame at the front of `buf`.
    pub fn scan(&mut self, buf: &[u8]) -> Result<Scan, ProtoError> {
        let mut scan = Scan::default();
        while let Some((kind, body)) = next_frame(&buf[scan.consumed..])? {
            let start = scan.consumed + 5;
            scan.consumed = start + body.len();
            let tail = |skip: usize| start + skip..scan.consumed;
            if scan.bye {
                return Err(ProtoError::Order("a frame after the bye"));
            }
            let Some(joints) = &self.joints else {
                if kind != b'H' {
                    return Err(ProtoError::Order("a frame before the hello"));
                }
                self.joints = Some(parse_hello(body)?);
                scan.hello = true;
                continue;
            };
            let newer = match kind {
                b'H' => return Err(ProtoError::Order("a second hello")),
                b'J' => {
                    let n = joints.len();
                    if body.len() != 9 + n * JOINT_SAMPLE_LEN || usize::from(body[8]) != n {
                        return Err(ProtoError::BadLength('J'));
                    }
                    scan.joints.replace((u64_at(body), tail(9))).is_some()
                }
                b'I' => {
                    let rgb_len = u32_at(body, 9).ok_or(ProtoError::BadLength('I'))? as usize;
                    let slot = scan
                        .images
                        .get_mut(usize::from(body[8]))
                        .ok_or(ProtoError::UnknownCamera(body[8]))?;
                    let (rgb, depth) = body[CAMERA_HEADER_LEN..]
                        .split_at_checked(rgb_len)
                        .ok_or(ProtoError::BadLength('I'))?;
                    if !rgb.starts_with(&PNG_SIGNATURE) || !depth.starts_with(&PNG_SIGNATURE) {
                        return Err(ProtoError::NotPng);
                    }
                    let split = CAMERA_HEADER_LEN + rgb_len;
                    slot.replace(CameraFrame {
                        sim_time_ns: u64_at(body),
                        rgb: start + CAMERA_HEADER_LEN..start + split,
                        depth: tail(split),
                    })
                    .is_some()
                }
                b'T' => {
                    std::str::from_utf8(body).map_err(|_| ProtoError::NotUtf8)?;
                    scan.truth.replace(tail(0)).is_some()
                }
                b'B' if body.is_empty() => {
                    scan.bye = true;
                    false
                }
                b'B' => return Err(ProtoError::BadLength('B')),
                k => return Err(ProtoError::UnknownKind(k)),
            };
            scan.superseded += u64::from(newer);
        }
        Ok(scan)
    }
}

fn parse_hello(body: &[u8]) -> Result<Vec<String>, ProtoError> {
    let bad = ProtoError::BadLength('H');
    let [v0, v1, count, ref names @ ..] = *body else {
        return Err(bad);
    };
    let version = u16::from_le_bytes([v0, v1]);
    if version != PROTOCOL_VERSION {
        return Err(ProtoError::BadVersion(version));
    }
    if usize::from(count) > MAX_JOINTS {
        return Err(bad);
    }
    let mut out: Vec<String> = Vec::with_capacity(usize::from(count));
    let mut at = 0;
    for _ in 0..count {
        let n = usize::from(*names.get(at).ok_or(bad.clone())?);
        let raw = names.get(at + 1..at + 1 + n).ok_or(bad.clone())?;
        at += 1 + n;
        let name = std::str::from_utf8(raw).map_err(|_| ProtoError::BadName)?;
        if name.is_empty() || out.iter().any(|j| j == name) {
            return Err(ProtoError::BadName);
        }
        out.push(name.to_owned());
    }
    if at != names.len() {
        return Err(bad);
    }
    Ok(out)
}

/// Position, velocity and effort of joint `i` in a joint state's samples.
pub fn joint_sample(samples: &[u8], i: usize) -> [f64; 3] {
    let s = &samples[i * JOINT_SAMPLE_LEN..];
    [0, 8, 16].map(|at| f64::from_bits(u64_at(&s[at..])))
}

/// Encode one setpoint frame of the `Some` entries of `pending` (indexed by
/// hello joint) into `out`; return its length.
pub fn encode_setpoints(pending: &[Option<f64>], out: &mut [u8; SETPOINT_FRAME_MAX]) -> usize {
    let mut at = 6;
    for (joint, position) in pending.iter().enumerate().take(MAX_JOINTS) {
        if let Some(position) = position {
            out[at] = joint as u8;
            out[at + 1..at + 9].copy_from_slice(&position.to_le_bytes());
            at += 9;
        }
    }
    out[..4].copy_from_slice(&((at - 4) as u32).to_le_bytes());
    out[4] = b'S';
    out[5] = ((at - 6) / 9) as u8;
    at
}

/// `names` in the `string[]` layout of a JointState `name` field: `u32
/// count`, then per name `u32 len` and the UTF-8 bytes.
pub fn encode_names(names: &[String]) -> Vec<u8> {
    let mut out = (names.len() as u32).to_le_bytes().to_vec();
    for name in names {
        out.extend_from_slice(&(name.len() as u32).to_le_bytes());
        out.extend_from_slice(name.as_bytes());
    }
    out
}

/// Why a `joint_target` frame was refused. A refused frame changes no setpoint.
#[derive(Debug, Clone, PartialEq)]
pub enum Refusal {
    /// The World has not said hello yet.
    NotReady,
    /// The `name` field is not a well-formed `string[]`.
    BadNames,
    /// `name` and `position` have different lengths.
    LengthMismatch,
    /// A name the World's robot does not have.
    UnknownJoint(String),
    /// One joint named twice.
    DuplicateJoint(String),
    /// A position that is NaN or infinite.
    NonFinite(String),
}

impl fmt::Display for Refusal {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NotReady => write!(f, "the MuJoCo World is not ready yet"),
            Self::BadNames => write!(f, "its name field is not a well-formed string array"),
            Self::LengthMismatch => write!(f, "it needs one position per name"),
            Self::UnknownJoint(j) => write!(f, "the robot has no joint named '{j}'"),
            Self::DuplicateJoint(j) => write!(f, "it names joint '{j}' twice"),
            Self::NonFinite(j) => write!(f, "the position for joint '{j}' is not finite"),
        }
    }
}

/// Apply one `joint_target` frame (its raw `name` field and its positions) to
/// `pending`, all or nothing: `pending[i]` is the newest unsent setpoint of
/// `joints[i]`.
pub fn apply_target(
    joints: &[String],
    names: &[u8],
    positions: &[f64],
    pending: &mut [Option<f64>],
) -> Result<(), Refusal> {
    let mut picked = [0usize; MAX_JOINTS];
    let mut at = 4;
    let count = u32_at(names, 0).ok_or(Refusal::BadNames)? as usize;
    for k in 0..count {
        let len = u32_at(names, at).ok_or(Refusal::BadNames)? as usize;
        let raw = names.get(at + 4..at + 4 + len).ok_or(Refusal::BadNames)?;
        at += 4 + len;
        let name = std::str::from_utf8(raw).map_err(|_| Refusal::BadNames)?;
        let joint = joints
            .iter()
            .position(|j| j == name)
            .ok_or_else(|| Refusal::UnknownJoint(name.to_owned()))?;
        if picked[..k].contains(&joint) {
            return Err(Refusal::DuplicateJoint(name.to_owned()));
        }
        picked[k] = joint;
    }
    if at != names.len() {
        return Err(Refusal::BadNames);
    }
    if count != positions.len() {
        return Err(Refusal::LengthMismatch);
    }
    if let Some(k) = positions.iter().position(|p| !p.is_finite()) {
        return Err(Refusal::NonFinite(joints[picked[k]].clone()));
    }
    for (&joint, &position) in picked.iter().zip(positions) {
        pending[joint] = Some(position);
    }
    Ok(())
}

fn u32_at(b: &[u8], at: usize) -> Option<u32> {
    b.get(at..at + 4)
        .map(|s| u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
}

fn u64_at(b: &[u8]) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[..8]);
    u64::from_le_bytes(a)
}
