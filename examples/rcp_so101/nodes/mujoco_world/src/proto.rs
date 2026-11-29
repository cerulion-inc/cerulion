//! The byte protocol between this node and its MuJoCo worker. The worker's
//! side is `worker/wire.py`, which carries a copy of these numbers.
//!
//! Every frame, in both directions, is `u32 len` (the number of bytes that
//! follow the length field), then `u8 kind`, then the body. Numbers are
//! little-endian, floats are IEEE 754 `f64`.
//!
//! Worker to node:
//!
//! | kind | body |
//! |---|---|
//! | `H` hello, sent once and first | `u16 version`, `u64 timestep_ns`, then three name lists (joints, cameras, objects), each `u8 count` and per name `u8 len` + UTF-8 |
//! | `J` joint state | `u64 sim_time_ns`, `u8 count`, then per joint `f64 position`, `f64 velocity`, `f64 effort`, in hello order |
//! | `I` camera image | `u64 sim_time_ns`, `u8 camera` (hello index), `u32 width`, `u32 height`, then the PNG file to the end of the frame |
//! | `T` object truth | `u64 sim_time_ns`, `u8 count`, then per object `f64` x, y, z, qw, qx, qy, qz, in hello order |
//! | `B` bye | `u8 reason` (`1`: the viewer window was closed) |
//!
//! Node to worker:
//!
//! | kind | body |
//! |---|---|
//! | `S` setpoints | `u8 count`, then per joint `u8 joint` (hello index), `f64 position` |

use std::fmt;

/// The protocol version both sides speak. A hello with another one is refused.
pub const PROTOCOL_VERSION: u16 = 1;

/// The largest `len` either side accepts. A PNG of the largest camera image the
/// worker renders stays well below it; a larger length means a broken stream.
pub const MAX_FRAME_LEN: usize = 8 * 1024 * 1024;

/// The most joints, cameras or objects one hello may name.
pub const MAX_NAMES: usize = 32;

/// The bytes before a frame's body: the `u32` length and the kind byte.
pub const FRAME_PREFIX_LEN: usize = 5;

/// The largest setpoint frame: the prefix, the count and one entry per joint.
pub const SETPOINT_FRAME_MAX: usize = FRAME_PREFIX_LEN + 1 + MAX_NAMES * 9;

const KIND_HELLO: u8 = b'H';
const KIND_JOINTS: u8 = b'J';
const KIND_IMAGE: u8 = b'I';
const KIND_TRUTH: u8 = b'T';
const KIND_BYE: u8 = b'B';
const KIND_SETPOINTS: u8 = b'S';

const JOINT_SAMPLE_LEN: usize = 24;
const POSE_SAMPLE_LEN: usize = 56;
const PNG_SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1a, b'\n'];

/// Why the worker said goodbye.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ByeReason {
    /// The user closed the viewer window.
    ViewerClosed,
}

/// The first frame: what the worker's scene holds, in the order every later
/// frame uses.
#[derive(Debug, Clone, PartialEq)]
pub struct Hello {
    /// The model's physics timestep.
    pub timestep_ns: u64,
    /// The actuated joints, named as in the robot's URDF.
    pub joints: Vec<String>,
    /// The cameras the worker renders, named as this node's outputs.
    pub cameras: Vec<String>,
    /// The free bodies whose poses the truth frames carry.
    pub objects: Vec<String>,
}

/// One joint's measured state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointSample {
    /// Position in rad.
    pub position: f64,
    /// Velocity in rad/s.
    pub velocity: f64,
    /// Actuator effort in N*m.
    pub effort: f64,
}

/// A joint state frame, read in place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct JointsFrame<'a> {
    /// Simulation time of the sample.
    pub sim_time_ns: u64,
    samples: &'a [u8],
}

impl JointsFrame<'_> {
    /// How many joints the frame carries.
    pub fn len(&self) -> usize {
        self.samples.len() / JOINT_SAMPLE_LEN
    }

    /// True when the frame carries no joint.
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// The joint at hello index `i`. Panics when `i >= len()`.
    pub fn joint(&self, i: usize) -> JointSample {
        let s = &self.samples[i * JOINT_SAMPLE_LEN..(i + 1) * JOINT_SAMPLE_LEN];
        JointSample {
            position: f64_at(s, 0),
            velocity: f64_at(s, 8),
            effort: f64_at(s, 16),
        }
    }
}

/// A camera frame, read in place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImageFrame<'a> {
    /// Simulation time of the state the image shows.
    pub sim_time_ns: u64,
    /// Hello index of the camera.
    pub camera: u8,
    /// Image width in pixels.
    pub width: u32,
    /// Image height in pixels.
    pub height: u32,
    /// The whole PNG file.
    pub png: &'a [u8],
}

/// One object's pose in the world frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    /// Position in m.
    pub pos: [f64; 3],
    /// Orientation as a unit quaternion, `[w, x, y, z]`.
    pub quat: [f64; 4],
}

/// An object truth frame, read in place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TruthFrame<'a> {
    /// Simulation time of the poses.
    pub sim_time_ns: u64,
    samples: &'a [u8],
}

impl TruthFrame<'_> {
    /// How many objects the frame carries.
    pub fn len(&self) -> usize {
        self.samples.len() / POSE_SAMPLE_LEN
    }

    /// True when the frame carries no object.
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// The pose of the object at hello index `i`. Panics when `i >= len()`.
    pub fn pose(&self, i: usize) -> Pose {
        let s = &self.samples[i * POSE_SAMPLE_LEN..(i + 1) * POSE_SAMPLE_LEN];
        Pose {
            pos: [f64_at(s, 0), f64_at(s, 8), f64_at(s, 16)],
            quat: [f64_at(s, 24), f64_at(s, 32), f64_at(s, 40), f64_at(s, 48)],
        }
    }
}

/// One decoded worker frame.
#[derive(Debug, Clone, PartialEq)]
pub enum Frame<'a> {
    /// See [`Hello`].
    Hello(Hello),
    /// See [`JointsFrame`].
    Joints(JointsFrame<'a>),
    /// See [`ImageFrame`].
    Image(ImageFrame<'a>),
    /// See [`TruthFrame`].
    Truth(TruthFrame<'a>),
    /// The worker is about to exit on purpose.
    Bye(ByeReason),
}

/// A byte stream that breaks the protocol. Every case means the worker and the
/// node disagree, so the node stops rather than guess.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ProtoError {
    /// A length field of zero: a frame has at least its kind byte.
    EmptyFrame,
    /// A length field above [`MAX_FRAME_LEN`].
    FrameTooLarge {
        /// The length the field gave.
        len: usize,
    },
    /// A kind byte this side does not know.
    UnknownKind(u8),
    /// A body shorter or longer than its fields say.
    BadLength {
        /// The frame kind.
        kind: char,
        /// The body length the fields require.
        expected: usize,
        /// The body length the frame has.
        got: usize,
    },
    /// A hello for another protocol version.
    BadVersion(u16),
    /// A name that is not UTF-8, or is empty.
    BadName,
    /// More names in one hello list than [`MAX_NAMES`].
    TooManyNames(usize),
    /// An image frame whose bytes do not start with the PNG signature.
    NotPng,
    /// A bye reason this side does not know.
    UnknownBye(u8),
    /// A frame other than the hello came first.
    MissingHello,
    /// A second hello.
    SecondHello,
    /// A frame after the bye.
    AfterBye,
    /// One name twice in a hello list.
    DuplicateName {
        /// Which list: `joint`, `camera` or `object`.
        what: &'static str,
        /// The repeated name.
        name: String,
    },
    /// A hello camera that is not one of this node's camera outputs.
    UnknownCamera(String),
    /// An image frame for a camera index the hello did not list.
    CameraIndex(u8),
    /// A joint state or truth frame whose count differs from the hello's list.
    CountMismatch {
        /// The frame kind.
        kind: char,
        /// The count the hello gave.
        expected: usize,
        /// The count the frame has.
        got: usize,
    },
}

impl fmt::Display for ProtoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyFrame => write!(f, "a worker frame has length 0"),
            Self::FrameTooLarge { len } => write!(
                f,
                "a worker frame claims {len} bytes, above the {MAX_FRAME_LEN} byte limit"
            ),
            Self::UnknownKind(k) => write!(f, "unknown worker frame kind 0x{k:02x}"),
            Self::BadLength {
                kind,
                expected,
                got,
            } => write!(
                f,
                "worker frame '{kind}' has a {got} byte body, its fields need {expected}"
            ),
            Self::BadVersion(v) => write!(
                f,
                "the worker speaks protocol version {v}, this node speaks {PROTOCOL_VERSION}"
            ),
            Self::BadName => write!(f, "a name in the worker hello is empty or not UTF-8"),
            Self::TooManyNames(n) => {
                write!(
                    f,
                    "the worker hello lists {n} names, the limit is {MAX_NAMES}"
                )
            }
            Self::NotPng => write!(f, "a worker image frame does not hold a PNG file"),
            Self::UnknownBye(r) => write!(f, "unknown worker bye reason {r}"),
            Self::MissingHello => write!(f, "the worker sent a frame before its hello"),
            Self::SecondHello => write!(f, "the worker sent a second hello"),
            Self::AfterBye => write!(f, "the worker sent a frame after its bye"),
            Self::DuplicateName { what, name } => {
                write!(f, "the worker hello names {what} '{name}' twice")
            }
            Self::UnknownCamera(name) => write!(
                f,
                "the worker hello names camera '{name}', this node publishes only front and wrist"
            ),
            Self::CameraIndex(i) => {
                write!(
                    f,
                    "a worker image frame names camera {i}, which its hello did not list"
                )
            }
            Self::CountMismatch {
                kind,
                expected,
                got,
            } => write!(
                f,
                "worker frame '{kind}' carries {got} entries, its hello listed {expected}"
            ),
        }
    }
}

impl std::error::Error for ProtoError {}

/// Decode the first frame in `buf`.
///
/// `Ok(None)` when `buf` does not yet hold a whole frame (read more and call
/// again). `Ok(Some((frame, used)))` hands back the frame and the number of
/// bytes it took from the front of `buf`.
pub fn next_frame(buf: &[u8]) -> Result<Option<(Frame<'_>, usize)>, ProtoError> {
    if buf.len() < 4 {
        return Ok(None);
    }
    let len = u32_at(buf, 0) as usize;
    if len == 0 {
        return Err(ProtoError::EmptyFrame);
    }
    if len > MAX_FRAME_LEN {
        return Err(ProtoError::FrameTooLarge { len });
    }
    let used = 4 + len;
    if buf.len() < used {
        return Ok(None);
    }
    let kind = buf[4];
    let body = &buf[FRAME_PREFIX_LEN..used];
    let frame = match kind {
        KIND_HELLO => Frame::Hello(parse_hello(body)?),
        KIND_JOINTS => {
            let (sim_time_ns, samples) = counted(body, 'J', JOINT_SAMPLE_LEN)?;
            Frame::Joints(JointsFrame {
                sim_time_ns,
                samples,
            })
        }
        KIND_IMAGE => Frame::Image(parse_image(body)?),
        KIND_TRUTH => {
            let (sim_time_ns, samples) = counted(body, 'T', POSE_SAMPLE_LEN)?;
            Frame::Truth(TruthFrame {
                sim_time_ns,
                samples,
            })
        }
        KIND_BYE => {
            exact(body, 'B', 1)?;
            match body[0] {
                1 => Frame::Bye(ByeReason::ViewerClosed),
                r => return Err(ProtoError::UnknownBye(r)),
            }
        }
        k => return Err(ProtoError::UnknownKind(k)),
    };
    Ok(Some((frame, used)))
}

/// Encode one setpoint frame into `out` and return its length.
///
/// `pending[i]` is the newest setpoint for the joint at hello index `i`, or
/// `None` to leave that joint alone. Only the `Some` entries are written, in
/// index order.
pub fn encode_setpoints(pending: &[Option<f64>], out: &mut [u8; SETPOINT_FRAME_MAX]) -> usize {
    assert!(
        pending.len() <= MAX_NAMES,
        "a setpoint frame holds at most {MAX_NAMES} joints"
    );
    let mut at = FRAME_PREFIX_LEN + 1;
    let mut count = 0u8;
    for (joint, position) in pending.iter().enumerate() {
        if let Some(position) = position {
            out[at] = joint as u8;
            out[at + 1..at + 9].copy_from_slice(&position.to_le_bytes());
            at += 9;
            count += 1;
        }
    }
    out[0..4].copy_from_slice(&((at - 4) as u32).to_le_bytes());
    out[4] = KIND_SETPOINTS;
    out[5] = count;
    at
}

fn parse_hello(body: &[u8]) -> Result<Hello, ProtoError> {
    let short = || ProtoError::BadLength {
        kind: 'H',
        expected: body.len() + 1,
        got: body.len(),
    };
    if body.len() < 10 {
        return Err(ProtoError::BadLength {
            kind: 'H',
            expected: 10,
            got: body.len(),
        });
    }
    let version = u16::from_le_bytes([body[0], body[1]]);
    if version != PROTOCOL_VERSION {
        return Err(ProtoError::BadVersion(version));
    }
    let timestep_ns = u64_at(body, 2);
    let mut at = 10;
    let mut lists: [Vec<String>; 3] = Default::default();
    for list in &mut lists {
        let count = *body.get(at).ok_or_else(short)? as usize;
        at += 1;
        if count > MAX_NAMES {
            return Err(ProtoError::TooManyNames(count));
        }
        for _ in 0..count {
            let n = *body.get(at).ok_or_else(short)? as usize;
            at += 1;
            let bytes = body.get(at..at + n).ok_or_else(short)?;
            at += n;
            let name = std::str::from_utf8(bytes).map_err(|_| ProtoError::BadName)?;
            if name.is_empty() {
                return Err(ProtoError::BadName);
            }
            list.push(name.to_owned());
        }
    }
    if at != body.len() {
        return Err(ProtoError::BadLength {
            kind: 'H',
            expected: at,
            got: body.len(),
        });
    }
    let [joints, cameras, objects] = lists;
    Ok(Hello {
        timestep_ns,
        joints,
        cameras,
        objects,
    })
}

/// The bytes of an image frame body before its PNG file.
pub const IMAGE_HEAD_LEN: usize = 8 + 1 + 4 + 4;

fn parse_image(body: &[u8]) -> Result<ImageFrame<'_>, ProtoError> {
    const HEAD: usize = IMAGE_HEAD_LEN;
    if body.len() < HEAD + PNG_SIGNATURE.len() {
        return Err(ProtoError::BadLength {
            kind: 'I',
            expected: HEAD + PNG_SIGNATURE.len(),
            got: body.len(),
        });
    }
    let png = &body[HEAD..];
    if png[..PNG_SIGNATURE.len()] != PNG_SIGNATURE {
        return Err(ProtoError::NotPng);
    }
    Ok(ImageFrame {
        sim_time_ns: u64_at(body, 0),
        camera: body[8],
        width: u32_at(body, 9),
        height: u32_at(body, 13),
        png,
    })
}

/// Split a `u64 sim_time_ns`, `u8 count`, `count * stride` body.
fn counted(body: &[u8], kind: char, stride: usize) -> Result<(u64, &[u8]), ProtoError> {
    if body.len() < 9 {
        return Err(ProtoError::BadLength {
            kind,
            expected: 9,
            got: body.len(),
        });
    }
    let count = body[8] as usize;
    exact(body, kind, 9 + count * stride)?;
    Ok((u64_at(body, 0), &body[9..]))
}

fn exact(body: &[u8], kind: char, expected: usize) -> Result<(), ProtoError> {
    if body.len() == expected {
        Ok(())
    } else {
        Err(ProtoError::BadLength {
            kind,
            expected,
            got: body.len(),
        })
    }
}

fn u32_at(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

fn u64_at(b: &[u8], at: usize) -> u64 {
    let mut a = [0u8; 8];
    a.copy_from_slice(&b[at..at + 8]);
    u64::from_le_bytes(a)
}

fn f64_at(b: &[u8], at: usize) -> f64 {
    f64::from_bits(u64_at(b, at))
}
