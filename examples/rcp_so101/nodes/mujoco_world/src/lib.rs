// A node is a LIBRARY the runtime loads: log with `tracing`,
// never `println!`. (Your own #[cfg(test)] tests may print.)
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

//! `mujoco_world`: the SO-101 kitchen World, simulated by MuJoCo 4.0.1.
//!
//! An `external` node. `external_source()` starts the Python worker
//! (`worker/world.py`) as a child process and hands the runtime the node's end
//! of their socket, so every worker frame wakes the node. The node publishes
//! the newest frame of each kind it read: the joint state (100 Hz, stamped
//! with simulation time, URDF joint names) on `joint_state`, paired RGB and
//! depth PNGs for each camera (5 Hz), and every free object's pose as JSON
//! (10 Hz) on `truth`. A camera's two frames carry the same simulation stamp.
//!
//! Each `joint_target` frame (`name` and `position`, one position per name)
//! sets the position actuator of every joint it names; a joint keeps its
//! newest setpoint until another frame names it. A frame that names an unknown
//! joint, names one twice, or carries a non-finite position is refused whole.
//!
//! The node stops the run when its worker ends: cleanly on the worker's
//! goodbye (the viewer window was closed), and with a fatal error on end of
//! input without one or on bytes that break the protocol.
//!
//! A resim never calls `external_source()`, so it starts no worker and this
//! node publishes nothing: the recording supplies the World's frames.

pub mod proto;
mod worker;

#[cfg(test)]
mod tests;

use std::io::{self, ErrorKind, Read, Write};
use std::os::fd::AsRawFd;
use std::os::unix::net::UnixStream;
use std::process::Child;
use std::time::Duration;

use cerulion_core::prelude::*;
// The node surface offers no flood latch for a node's own repeating failures,
// and the repository keeps one shared latch rather than a copy per site.
use cerulion_core::transport::failure_regime_latch::{FailureRegimeLatch, RegimeDecision};
use native_ros2_messages::builtin_interfaces::Time;
use native_ros2_messages::sensor_msgs::{CompressedImage, JointState};
use native_ros2_messages::std_msgs::String as RosString;

use proto::{Scan, Stream, CAMERAS, MAX_FRAME_LEN, MAX_JOINTS, SETPOINT_FRAME_MAX};

const NODE: &str = "mujoco_world";
const DEPTH_FORMAT: &str = "16UC1; png compressed";
/// Two of the largest frames: a tick can finish one while the next starts.
const RX_CAPACITY: usize = 2 * MAX_FRAME_LEN;
/// How long `shutdown()` waits for the worker to exit before it kills it.
const STOP_GRACE: Duration = Duration::from_secs(5);

/// Count `n` failures on `latch`; the running total when one of them is loud
/// (the first of a regime, then each decade of the total), else `None`.
fn loud(latch: &mut FailureRegimeLatch, n: u64) -> Option<u64> {
    let mut loud = false;
    for _ in 0..n {
        loud |= !matches!(latch.on_failure(), RegimeDecision::Suppressed { .. });
    }
    loud.then(|| latch.total_failures())
}

/// Close a failure regime, with one `info!` when it suppressed repeats.
macro_rules! recovered {
    ($latch:expr, $message:literal) => {
        if let Some(suppressed_count) = $latch.on_success() {
            tracing::info!(node_id = NODE, suppressed_count, $message);
        }
    };
}

/// The node's end of the worker socket and what it keeps about the stream.
/// Rebuilt, never restored: a resim has none.
struct Link {
    sock: UnixStream,
    rx: Vec<u8>,
    filled: usize,
    stream: Stream,
    /// The hello's joints in the `string[]` layout of a JointState `name`.
    name_bytes: Vec<u8>,
    eof: bool,
    /// The worker said goodbye; the run is stopping.
    closing: bool,
    /// Newest setpoint per joint (worker order) not yet sent.
    pending: [Option<f64>; MAX_JOINTS],
    out: [u8; SETPOINT_FRAME_MAX],
    out_len: usize,
    out_sent: usize,
    /// Position, velocity and effort of the newest joint state.
    joint_values: [[f64; MAX_JOINTS]; 3],
    superseded: FailureRegimeLatch,
    refused: FailureRegimeLatch,
    dropped: FailureRegimeLatch,
    stalled: FailureRegimeLatch,
}

impl Link {
    fn new(sock: UnixStream) -> Self {
        Self {
            sock,
            rx: vec![0u8; RX_CAPACITY],
            filled: 0,
            stream: Stream::default(),
            name_bytes: Vec::new(),
            eof: false,
            closing: false,
            pending: [None; MAX_JOINTS],
            out: [0u8; SETPOINT_FRAME_MAX],
            out_len: 0,
            out_sent: 0,
            joint_values: [[0.0; MAX_JOINTS]; 3],
            superseded: FailureRegimeLatch::new(),
            refused: FailureRegimeLatch::new(),
            dropped: FailureRegimeLatch::new(),
            stalled: FailureRegimeLatch::new(),
        }
    }

    /// Read the socket until it would block, end of file or a full buffer (a
    /// full buffer leaves the fd readable, so the node fires again), then
    /// scan the whole frames.
    fn receive(&mut self) -> Result<Scan, NodeError> {
        while self.filled < self.rx.len() {
            match self.sock.read(&mut self.rx[self.filled..]) {
                Ok(0) => {
                    self.eof = true;
                    break;
                }
                Ok(n) => self.filled += n,
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => return Err(NodeError::Io(e)),
            }
        }
        let scan = self
            .stream
            .scan(&self.rx[..self.filled])
            .map_err(|e| NodeError::Fatal(format!("MuJoCo worker protocol: {e:?}")))?;
        if let (true, Some(joints)) = (scan.hello, self.stream.joints()) {
            tracing::info!(node_id = NODE, joints = joints.len(), "MuJoCo World ready");
            self.name_bytes = proto::encode_names(joints);
        }
        if let Some(total_failures) = loud(&mut self.superseded, scan.superseded) {
            // A loss of samples for the run, so its regime never closes.
            tracing::warn!(
                node_id = NODE,
                superseded = scan.superseded,
                total_failures,
                "the node fell behind its worker: when that happens only the newest frame of each kind is published"
            );
        }
        Ok(scan)
    }

    /// Count the `joint_target` frames that overflowed the input before
    /// this tick.
    fn note_dropped(&mut self, dropped: u64) {
        if let Some(total_failures) = loud(&mut self.dropped, dropped) {
            tracing::warn!(
                node_id = NODE,
                input = "joint_target",
                dropped,
                total_failures,
                "joint_target frames were dropped before the World read them; the newer frames still apply"
            );
        } else if dropped == 0 {
            recovered!(
                self.dropped,
                "joint_target frames arrive without drops again"
            );
        }
    }

    /// Fold one `joint_target` frame (its `name` field and positions) into
    /// the pending setpoints.
    fn take_target(&mut self, names: &[u8], positions: &[f64]) {
        let outcome = match self.stream.joints() {
            Some(joints) => {
                let pending = &mut self.pending[..joints.len()];
                proto::apply_target(joints, names, positions, pending)
            }
            None => Err(proto::Refusal::NotReady),
        };
        match outcome {
            Ok(()) => recovered!(self.refused, "joint_target frames are accepted again"),
            Err(error) => {
                if let Some(total_failures) = loud(&mut self.refused, 1) {
                    tracing::warn!(
                        node_id = NODE,
                        input = "joint_target",
                        %error,
                        total_failures,
                        "joint_target frame refused, no setpoint changed"
                    );
                }
            }
        }
    }

    /// Decode the newest joint state into `joint_values`; return its joint count.
    fn decode_joints(&mut self, samples: std::ops::Range<usize>) -> usize {
        let n = samples.len() / 24;
        for i in 0..n {
            let sample = proto::joint_sample(&self.rx[samples.clone()], i);
            for (values, value) in self.joint_values.iter_mut().zip(sample) {
                values[i] = value;
            }
        }
        n
    }

    /// Drop the scanned frames, then stop on a bye (`Ok(true)`), fail on end
    /// of file, or send the pending setpoints.
    fn finish(&mut self, scan: &Scan) -> Result<bool, NodeError> {
        self.rx.copy_within(scan.consumed..self.filled, 0);
        self.filled -= scan.consumed;
        if scan.bye {
            self.closing = true;
            return Ok(true);
        }
        if self.eof {
            return Err(NodeError::Fatal(
                "the MuJoCo worker closed its socket: it exited, and its own error is above in this log"
                    .to_owned(),
            ));
        }
        if self.out_sent == self.out_len && self.pending.iter().any(Option::is_some) {
            self.out_len = proto::encode_setpoints(&self.pending, &mut self.out);
            self.out_sent = 0;
            self.pending = [None; MAX_JOINTS];
        }
        self.out_sent += write_some(&mut self.sock, &self.out[self.out_sent..self.out_len])
            .map_err(NodeError::Io)?;
        if self.out_sent < self.out_len {
            // The worker drains its socket every physics step, so a full
            // buffer means it is stalled. The rest goes out next tick; newer
            // setpoints wait in `pending`.
            if let Some(total_failures) = loud(&mut self.stalled, 1) {
                tracing::warn!(
                    node_id = NODE,
                    size_bytes = self.out_len - self.out_sent,
                    total_failures,
                    "the MuJoCo worker is not reading its socket: setpoints wait for the next tick"
                );
            }
        } else {
            recovered!(self.stalled, "the MuJoCo worker reads its socket again");
        }
        Ok(false)
    }
}

/// Write `buf` until it is all written or the writer would block; return the
/// number of bytes written.
fn write_some(w: &mut impl Write, buf: &[u8]) -> io::Result<usize> {
    let mut sent = 0;
    while sent < buf.len() {
        match w.write(&buf[sent..]) {
            Ok(n) => sent += n,
            Err(e) if e.kind() == ErrorKind::WouldBlock => break,
            Err(e) if e.kind() == ErrorKind::Interrupted => continue,
            Err(e) => return Err(e),
        }
    }
    Ok(sent)
}

#[cerulion_node(external)]
#[derive(Default)]
pub struct MujocoWorld {
    /// Joint setpoints: `name` and `position`, one position per name.
    #[input(accumulate, cap = 16)]
    joint_target: JointState,

    /// Measured joints at 100 Hz, stamped with simulation time.
    #[output]
    joint_state: JointState,
    /// The fixed camera that sees the whole table, PNG at 5 Hz.
    #[output]
    front: CompressedImage,
    /// The camera on the gripper, PNG at 5 Hz.
    #[output]
    wrist: CompressedImage,
    /// Fixed camera optical-axis depth, 16-bit PNG in mm at 5 Hz.
    #[output]
    front_depth: CompressedImage,
    /// Gripper camera optical-axis depth, 16-bit PNG in mm at 5 Hz.
    #[output]
    wrist_depth: CompressedImage,
    /// Every free object's pose at 10 Hz, as JSON.
    #[output]
    truth: RosString,

    #[param(
        default = "scene/kitchen.xml",
        description = "MJCF scene, relative to the workspace root"
    )]
    scene: String,
    #[param(
        default = "body/robot.urdf",
        description = "robot URDF whose joint names the World publishes"
    )]
    urdf: String,
    #[param(default = "front", description = "MJCF camera behind the front output")]
    front_camera: String,
    #[param(
        default = "wrist_cam",
        description = "MJCF camera behind the wrist output"
    )]
    wrist_camera: String,
    #[param(default = false, description = "run without the viewer window")]
    headless: bool,

    /// The interpreter, from `MUJOCO_WORLD_PYTHON` or the default.
    python: String,
    /// The inherited fallback library path (macOS), extended for the worker.
    library_path: String,

    #[cerulion(reconstruct)]
    child: Option<Child>,
    #[cerulion(reconstruct)]
    link: Option<Link>,
}

#[cerulion_node_impl]
impl MujocoWorld {
    fn init(&mut self, ctx: &mut NodeContext) -> Result<(), NodeError> {
        // Configuration only. `init()` also runs in a resim, so the worker
        // starts in `external_source()`, which a resim never calls.
        self.python = ctx.env_str(worker::PYTHON_ENV, worker::default_python());
        self.library_path = ctx.env_str(worker::LIBRARY_PATH_ENV, "");
        Ok(())
    }

    fn external_source(&mut self) -> ExternalSource {
        let args = [
            ("--scene", self.scene.as_str()),
            ("--urdf", &self.urdf),
            ("--front-camera", &self.front_camera),
            ("--wrist-camera", &self.wrist_camera),
        ];
        let cmd = worker::command(&self.python, &args, self.headless, &self.library_path);
        match worker::spawn(cmd) {
            Ok((child, sock)) => {
                let fd = sock.as_raw_fd();
                tracing::info!(
                    node_id = NODE,
                    pid = child.id(),
                    headless = self.headless,
                    "MuJoCo worker started"
                );
                self.child = Some(child);
                self.link = Some(Link::new(sock));
                ExternalSource::Fd(fd)
            }
            Err(error) => {
                tracing::error!(
                    node_id = NODE,
                    %error,
                    python = %self.python,
                    "cannot start the MuJoCo worker. From the workspace root run \
                     `uv sync --project sim` and `python3 -I tools/fetch_assets.py`, \
                     or set MUJOCO_WORLD_PYTHON to an interpreter with mujoco 4.0.1"
                );
                ExternalSource::HostDriven
            }
        }
    }

    fn tick(&mut self) -> Result<(), NodeError> {
        let dropped = self.joint_target.dropped();
        // A resim has no link: the recording supplies the World's frames.
        let Some(mut link) = self.link.take() else {
            return Ok(());
        };
        let result = self.step(&mut link, dropped);
        self.link = Some(link);
        if let Err(NodeError::Fatal(_)) = &result {
            // The runtime stops this node, not the run, and a run whose World
            // is gone only waits: stop it as a bye does. The error still goes
            // to the runtime, so the run exits with it.
            tracing::info!(node_id = NODE, "the World cannot go on: stopping the run");
            self.request_shutdown();
        }
        result
    }

    fn shutdown(&mut self) -> Result<(), NodeError> {
        if let Some(link) = self.link.take() {
            tracing::info!(
                node_id = NODE,
                refused_targets = link.refused.total_failures(),
                dropped_targets = link.dropped.total_failures(),
                superseded_frames = link.superseded.total_failures(),
                "World stopping"
            );
        }
        // The link's socket is closed above, so the worker reads end of file.
        if let Some(child) = self.child.take() {
            worker::stop(child, STOP_GRACE)?;
        }
        Ok(())
    }

    /// One live tick: read the worker, take the new setpoints, publish the
    /// newest frames, send the setpoints.
    fn step(&mut self, link: &mut Link, dropped: u64) -> Result<(), NodeError> {
        if link.closing {
            return Ok(());
        }
        let scan = link.receive()?;
        link.note_dropped(dropped);
        for frame in self.joint_target.iter() {
            link.take_target(frame.name_bytes(), frame.position());
        }
        // A frame above its output's max_slice_len fails its write; the tick
        // still finishes, and the runtime logs and counts its error.
        let published = self.publish(link, &scan);
        if link.finish(&scan)? {
            tracing::info!(
                node_id = NODE,
                "the viewer window was closed: stopping the run"
            );
            self.request_shutdown();
        }
        published
    }

    fn publish(&mut self, link: &mut Link, scan: &Scan) -> Result<(), NodeError> {
        if let Some((sim_time_ns, samples)) = scan.joints.clone() {
            let n = link.decode_joints(samples);
            self.joint_state.header.stamp = Time::from_ns(sim_time_ns);
            self.joint_state.header.frame_id = "";
            self.joint_state.name = &link.name_bytes;
            self.joint_state.position = &link.joint_values[0][..n];
            self.joint_state.velocity = &link.joint_values[1][..n];
            self.joint_state.effort = &link.joint_values[2][..n];
        }
        if let Some(frame) = &scan.images[0] {
            let stamp = Time::from_ns(frame.sim_time_ns);
            self.front.header.stamp = stamp;
            self.front.header.frame_id = CAMERAS[0];
            self.front.format = "png";
            self.front.data = &link.rx[frame.rgb.clone()];
            self.front_depth.header.stamp = stamp;
            self.front_depth.header.frame_id = CAMERAS[0];
            self.front_depth.format = DEPTH_FORMAT;
            self.front_depth.data = &link.rx[frame.depth.clone()];
        }
        if let Some(frame) = &scan.images[1] {
            let stamp = Time::from_ns(frame.sim_time_ns);
            self.wrist.header.stamp = stamp;
            self.wrist.header.frame_id = CAMERAS[1];
            self.wrist.format = "png";
            self.wrist.data = &link.rx[frame.rgb.clone()];
            self.wrist_depth.header.stamp = stamp;
            self.wrist_depth.header.frame_id = CAMERAS[1];
            self.wrist_depth.format = DEPTH_FORMAT;
            self.wrist_depth.data = &link.rx[frame.depth.clone()];
        }
        if let Some(json) = scan.truth.clone() {
            // The scan checked it is UTF-8.
            self.truth.data =
                std::str::from_utf8(&link.rx[json]).map_err(|e| NodeError::Fatal(e.to_string()))?;
        }
        Ok(())
    }
}
