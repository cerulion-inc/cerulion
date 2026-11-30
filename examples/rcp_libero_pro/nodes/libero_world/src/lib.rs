// SPDX-License-Identifier: AGPL-3.0-only
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]
#![deny(dead_code, unused_imports, unused_variables)]

//! LIBERO-PRO Franka Panda World. A live run starts an offscreen worker;
//! a resim receives the World's recorded outputs without starting Python.
//! The World publishes joint state at 20 Hz, camera PNGs at 5 Hz, and
//! task and object truth at 10 Hz, all on the simulation clock.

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

const NODE: &str = "libero_world";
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

    /// Read from the socket until `self.filled >= target`, it would block, or
    /// end of file. Never reads past `target`, so later frames remain unread in
    /// the kernel socket and preserve `ExternalSource::Fd` wakeups.
    fn read_up_to(&mut self, target: usize) -> Result<bool, NodeError> {
        while self.filled < target {
            match self.sock.read(&mut self.rx[self.filled..target]) {
                Ok(0) => {
                    self.eof = true;
                    return Ok(false);
                }
                Ok(n) => self.filled += n,
                Err(e) if e.kind() == ErrorKind::WouldBlock => return Ok(false),
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => {
                    return Err(NodeError::Fatal(format!(
                        "cannot read the LIBERO worker socket: {e}"
                    )))
                }
            }
        }
        Ok(true)
    }

    /// Read whole frames from the socket until it would block, end of file, a
    /// full buffer, a bye, or a camera frame paired with this tick's joint
    /// state. Stopping on exact frame boundaries keeps later frames in the
    /// kernel socket so the node wakes again without further writes.
    fn receive(&mut self) -> Result<Scan, NodeError> {
        let mut scan = Scan::default();
        loop {
            if scan.consumed + 4 > self.rx.len() {
                break;
            }
            if !self.read_up_to(scan.consumed + 4)? {
                break;
            }
            let len = proto::frame_len(&self.rx[scan.consumed..])
                .map_err(|e| NodeError::Fatal(format!("LIBERO worker protocol: {e:?}")))?;
            let frame_end = scan.consumed + 4 + len;
            if frame_end > self.rx.len() {
                break;
            }
            if !self.read_up_to(frame_end)? {
                break;
            }
            let paired = self
                .stream
                .scan_frame(&mut scan, &self.rx[..frame_end])
                .map_err(|e| NodeError::Fatal(format!("LIBERO worker protocol: {e:?}")))?;
            if scan.bye || paired {
                break;
            }
        }
        if let (true, Some(joints)) = (scan.hello, self.stream.joints()) {
            tracing::info!(node_id = NODE, joints = joints.len(), "LIBERO World ready");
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
        let outcome =
            proto::apply_target(self.stream.joints(), names, positions, &mut self.pending);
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
        if self.eof && (self.filled == 0 || scan.consumed == 0) {
            return Err(NodeError::Fatal(
                "the LIBERO worker closed its socket: it exited, and its own error is above in this log"
                    .to_owned(),
            ));
        }
        if self.out_sent == self.out_len && self.pending.iter().any(Option::is_some) {
            self.out_len = proto::encode_setpoints(&self.pending, &mut self.out);
            self.out_sent = 0;
            self.pending = [None; MAX_JOINTS];
        }
        self.out_sent += write_some(&mut self.sock, &self.out[self.out_sent..self.out_len])
            .map_err(|e| {
                NodeError::Fatal(format!("cannot write to the LIBERO worker socket: {e}"))
            })?;
        if self.out_sent < self.out_len {
            // The worker drains its socket every physics step, so a full
            // buffer means it is stalled. The rest goes out next tick; newer
            // setpoints wait in `pending`.
            if let Some(total_failures) = loud(&mut self.stalled, 1) {
                tracing::warn!(
                    node_id = NODE,
                    size_bytes = self.out_len - self.out_sent,
                    total_failures,
                    "the LIBERO worker is not reading its socket: setpoints wait for the next tick"
                );
            }
        } else {
            recovered!(self.stalled, "the LIBERO worker reads its socket again");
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
            Ok(0) => return Err(ErrorKind::WriteZero.into()),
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
pub struct LiberoWorld {
    /// Joint setpoints: `name` and `position`, one position per name.
    #[input(accumulate, cap = 16)]
    joint_target: JointState,

    /// Measured joints at 20 Hz, stamped with simulation time.
    #[output]
    joint_state: JointState,
    /// The fixed camera that sees the whole table, PNG at 5 Hz.
    #[output]
    agentview: CompressedImage,
    /// The camera on the gripper, PNG at 5 Hz.
    #[output]
    wrist: CompressedImage,
    /// Fixed camera optical-axis depth, 16-bit PNG in mm at 5 Hz.
    #[output]
    agentview_depth: CompressedImage,
    /// Gripper camera optical-axis depth, 16-bit PNG in mm at 5 Hz.
    #[output]
    wrist_depth: CompressedImage,
    /// Task status and object poses at 10 Hz, as JSON.
    #[output]
    truth: RosString,

    #[param(
        default = "scene/cells.json",
        description = "pinned LIBERO-PRO cell catalog"
    )]
    cells: String,
    #[param(
        default = "scene/LIBERO-PRO-data.sha256",
        description = "LIBERO-PRO benchmark asset hashes"
    )]
    sha256: String,
    #[param(
        default = "body/robot.urdf",
        description = "URDF whose moving joints the World publishes"
    )]
    urdf: String,
    #[param(default = false, description = "publish camera depth PNGs")]
    depth: bool,

    python: String,
    cell: String,
    bx: String,
    gl: String,
    depth_enabled: bool,

    #[cerulion(reconstruct)]
    child: Option<Child>,
    #[cerulion(reconstruct)]
    link: Option<Link>,
}

#[cerulion_node_impl]
impl LiberoWorld {
    fn init(&mut self, ctx: &mut NodeContext) -> Result<(), NodeError> {
        // Configuration only. `init()` also runs in a resim, so the worker
        // starts in `external_source()`, which a resim never calls.
        self.python = ctx.env_str(worker::PYTHON_ENV, "sim/.venv/bin/python");
        self.cell = ctx.env_str("CERULION_LIBERO_CELL", "");
        self.bx = ctx.env_str("CERULION_LIBERO_BX", "assets/bx");
        self.gl = ctx.env_str("MUJOCO_GL", "");
        self.depth_enabled = worker::depth_enabled(&ctx.env_str(worker::DEPTH_ENV, ""), self.depth);
        Ok(())
    }

    fn external_source(&mut self) -> ExternalSource {
        let args = [
            ("--cells", self.cells.as_str()),
            ("--sha256", &self.sha256),
            ("--urdf", &self.urdf),
            ("--cell", &self.cell),
            ("--bx", &self.bx),
        ];
        let cmd = worker::command(&self.python, &args, self.depth_enabled, &self.gl);
        match worker::spawn(cmd) {
            Ok((child, sock)) => {
                let fd = sock.as_raw_fd();
                tracing::info!(
                    node_id = NODE,
                    pid = child.id(),
                    depth = self.depth_enabled,
                    "LIBERO worker started"
                );
                self.child = Some(child);
                self.link = Some(Link::new(sock));
                ExternalSource::Fd(fd)
            }
            Err(error) => {
                tracing::error!(
                    node_id = NODE,
                    %error,
                    "cannot start the LIBERO worker; set LIBERO_WORLD_PYTHON to the simulation environment's Python 3.10 interpreter"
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
                "the LIBERO worker said goodbye: stopping the run"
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
            self.agentview.header.stamp = stamp;
            self.agentview.header.frame_id = CAMERAS[0];
            self.agentview.format = "png";
            self.agentview.data = &link.rx[frame.rgb.clone()];
            if self.depth_enabled && !frame.depth.is_empty() {
                self.agentview_depth.header.stamp = stamp;
                self.agentview_depth.header.frame_id = CAMERAS[0];
                self.agentview_depth.format = DEPTH_FORMAT;
                self.agentview_depth.data = &link.rx[frame.depth.clone()];
            }
        }
        if let Some(frame) = &scan.images[1] {
            let stamp = Time::from_ns(frame.sim_time_ns);
            self.wrist.header.stamp = stamp;
            self.wrist.header.frame_id = CAMERAS[1];
            self.wrist.format = "png";
            self.wrist.data = &link.rx[frame.rgb.clone()];
            if self.depth_enabled && !frame.depth.is_empty() {
                self.wrist_depth.header.stamp = stamp;
                self.wrist_depth.header.frame_id = CAMERAS[1];
                self.wrist_depth.format = DEPTH_FORMAT;
                self.wrist_depth.data = &link.rx[frame.depth.clone()];
            }
        }
        if let Some(json) = scan.truth.clone() {
            // The scan checked it is UTF-8.
            self.truth.data =
                std::str::from_utf8(&link.rx[json]).map_err(|e| NodeError::Fatal(e.to_string()))?;
        }
        Ok(())
    }
}
