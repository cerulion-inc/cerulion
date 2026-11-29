//! What the node knows about its worker's stream: the hello, and the newest
//! frame of each kind in the bytes read so far.
//!
//! Pure: it reads bytes and keeps numbers, with no socket and no node, so the
//! rules below are tested with hand-written frames.

use crate::proto::{self, Frame, Hello, ImageFrame, ProtoError, MAX_NAMES};
use crate::targets;
use crate::truth;

/// The output a camera feeds, by the name the worker gives it in its hello.
pub const CAMERA_OUTPUTS: [&str; 2] = ["front", "wrist"];

/// The scene, as the worker's hello describes it.
#[derive(Debug, Clone, PartialEq)]
pub struct World {
    /// The hello itself.
    pub hello: Hello,
    /// `hello.joints` in the `string[]` layout of a JointState `name` field.
    pub name_bytes: Vec<u8>,
    /// The order the truth JSON lists `hello.objects` in.
    pub truth_order: Vec<usize>,
    /// For each hello camera index, its slot in [`CAMERA_OUTPUTS`].
    pub camera_slot: Vec<usize>,
}

impl World {
    fn new(hello: Hello) -> Result<Self, ProtoError> {
        for (what, names) in [
            ("joint", &hello.joints),
            ("camera", &hello.cameras),
            ("object", &hello.objects),
        ] {
            for (i, name) in names.iter().enumerate() {
                if names[..i].contains(name) {
                    return Err(ProtoError::DuplicateName {
                        what,
                        name: name.clone(),
                    });
                }
            }
        }
        let mut camera_slot = Vec::with_capacity(hello.cameras.len());
        for name in &hello.cameras {
            let slot = CAMERA_OUTPUTS
                .iter()
                .position(|c| c == name)
                .ok_or_else(|| ProtoError::UnknownCamera(name.clone()))?;
            camera_slot.push(slot);
        }
        Ok(Self {
            name_bytes: targets::encode_names(&hello.joints),
            truth_order: truth::sorted_order(&hello.objects),
            camera_slot,
            hello,
        })
    }
}

/// Where the newest image of one camera sits in the scanned bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ImageMark {
    /// Simulation time of the image.
    pub sim_time_ns: u64,
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// Start of the PNG file in the scanned bytes.
    pub start: usize,
    /// End of the PNG file in the scanned bytes.
    pub end: usize,
}

/// What one scan found.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Scan {
    /// Bytes of whole frames at the front of the buffer; the rest is a frame
    /// still arriving.
    pub consumed: usize,
    /// A hello arrived in this scan.
    pub hello: bool,
    /// A joint state arrived: the newest is in [`Session::joints`].
    pub joints: bool,
    /// The newest image per [`CAMERA_OUTPUTS`] slot.
    pub images: [Option<ImageMark>; 2],
    /// A truth frame arrived: the newest JSON is in [`Session::truth_json`].
    pub truth: bool,
    /// The worker said goodbye (the viewer window was closed).
    pub bye: bool,
    /// Frames a newer frame of the same kind replaced in this scan.
    pub superseded: u64,
}

/// The node's view of the worker stream.
#[derive(Debug)]
pub struct Session {
    world: Option<World>,
    joint_sim_time_ns: u64,
    position: [f64; MAX_NAMES],
    velocity: [f64; MAX_NAMES],
    effort: [f64; MAX_NAMES],
    truth_json: Vec<u8>,
}

impl Default for Session {
    fn default() -> Self {
        Self {
            world: None,
            joint_sim_time_ns: 0,
            position: [0.0; MAX_NAMES],
            velocity: [0.0; MAX_NAMES],
            effort: [0.0; MAX_NAMES],
            truth_json: Vec::new(),
        }
    }
}

/// The newest joint state, ready to publish.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Joints<'a> {
    /// Simulation time of the sample.
    pub sim_time_ns: u64,
    /// The joint names in `string[]` layout.
    pub name_bytes: &'a [u8],
    /// Positions in rad, in name order.
    pub position: &'a [f64],
    /// Velocities in rad/s.
    pub velocity: &'a [f64],
    /// Efforts in N*m.
    pub effort: &'a [f64],
}

impl Session {
    /// The scene, once the hello has arrived.
    pub fn world(&self) -> Option<&World> {
        self.world.as_ref()
    }

    /// The newest joint state. Panics before the hello.
    pub fn joints(&self) -> Joints<'_> {
        let world = self.world.as_ref().expect("joint state follows the hello");
        let n = world.hello.joints.len();
        Joints {
            sim_time_ns: self.joint_sim_time_ns,
            name_bytes: &world.name_bytes,
            position: &self.position[..n],
            velocity: &self.velocity[..n],
            effort: &self.effort[..n],
        }
    }

    /// The newest truth JSON.
    pub fn truth_json(&self) -> &[u8] {
        &self.truth_json
    }

    /// Read every whole frame at the front of `buf`.
    pub fn scan(&mut self, buf: &[u8]) -> Result<Scan, ProtoError> {
        let mut scan = Scan::default();
        while let Some((frame, used)) = proto::next_frame(&buf[scan.consumed..])? {
            let at = scan.consumed;
            scan.consumed += used;
            if scan.bye {
                return Err(ProtoError::AfterBye);
            }
            let Some(world) = self.world.as_ref() else {
                match frame {
                    Frame::Hello(hello) => {
                        self.world = Some(World::new(hello)?);
                        scan.hello = true;
                        continue;
                    }
                    _ => return Err(ProtoError::MissingHello),
                }
            };
            match frame {
                Frame::Hello(_) => return Err(ProtoError::SecondHello),
                Frame::Joints(f) => {
                    let n = world.hello.joints.len();
                    if f.len() != n {
                        return Err(ProtoError::CountMismatch {
                            kind: 'J',
                            expected: n,
                            got: f.len(),
                        });
                    }
                    for i in 0..n {
                        let s = f.joint(i);
                        self.position[i] = s.position;
                        self.velocity[i] = s.velocity;
                        self.effort[i] = s.effort;
                    }
                    self.joint_sim_time_ns = f.sim_time_ns;
                    scan.superseded += u64::from(scan.joints);
                    scan.joints = true;
                }
                Frame::Image(f) => {
                    let slot = *world
                        .camera_slot
                        .get(usize::from(f.camera))
                        .ok_or(ProtoError::CameraIndex(f.camera))?;
                    let mark = image_mark(buf, at, &f);
                    scan.superseded += u64::from(scan.images[slot].is_some());
                    scan.images[slot] = Some(mark);
                }
                Frame::Truth(f) => {
                    let n = world.hello.objects.len();
                    if f.len() != n {
                        return Err(ProtoError::CountMismatch {
                            kind: 'T',
                            expected: n,
                            got: f.len(),
                        });
                    }
                    truth::write_truth_json(
                        &mut self.truth_json,
                        &world.hello.objects,
                        &world.truth_order,
                        &f,
                    );
                    scan.superseded += u64::from(scan.truth);
                    scan.truth = true;
                }
                Frame::Bye(_) => scan.bye = true,
            }
        }
        Ok(scan)
    }
}

/// Locate `frame`'s PNG inside `buf`, where the frame started at `at`.
fn image_mark(buf: &[u8], at: usize, frame: &ImageFrame<'_>) -> ImageMark {
    // The PNG runs to the end of its frame, so its start is the frame end
    // minus its length.
    let frame_len = proto::FRAME_PREFIX_LEN + proto::IMAGE_HEAD_LEN + frame.png.len();
    let end = at + frame_len;
    debug_assert!(end <= buf.len());
    ImageMark {
        sim_time_ns: frame.sim_time_ns,
        width: frame.width,
        height: frame.height,
        start: end - frame.png.len(),
        end,
    }
}
