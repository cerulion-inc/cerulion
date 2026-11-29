// A node is a LIBRARY the runtime loads: log with `tracing`,
// never `println!`. (Your own #[cfg(test)] tests may print.)
#![cfg_attr(not(test), deny(clippy::print_stdout, clippy::print_stderr))]

//! `mujoco_world`: the SO-101 kitchen World, simulated by MuJoCo 4.0.1.
//!
//! An `external` (driver) node. `external_source()` starts the Python worker
//! (`worker/world.py`) as a child process and hands the runtime the node's end
//! of their socket, so every worker frame wakes the node. The worker steps the
//! physics at the model timestep, paced to the wall clock, shows the viewer
//! window, and sends:
//!
//! - the joint state at 100 Hz, published on `joint_state`
//!   (`sensor_msgs/JointState`, stamped with simulation time, URDF joint names);
//! - a PNG of each camera at 5 Hz, published on `front` and `wrist`
//!   (`sensor_msgs/CompressedImage`, format `png`);
//! - every free object's pose at 10 Hz, published on `truth`
//!   (`std_msgs/String`, JSON, see [`truth`]).
//!
//! Each `joint_target` frame (`sensor_msgs/JointState`, `position` = setpoint
//! per named joint) sets the position actuator of every joint it names; a
//! joint keeps its newest setpoint until another frame names it. A frame that
//! names an unknown joint, names one twice, or carries a non-finite position
//! is refused whole (see [`targets`]).
//!
//! A resim never calls `external_source()`, so it starts no worker and this
//! node publishes nothing: the recording supplies the World's frames.

pub mod proto;
pub mod session;
pub mod targets;
pub mod truth;
mod worker;

#[cfg(test)]
mod tests;

use std::io::{ErrorKind, Read, Write};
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

use proto::{MAX_FRAME_LEN, MAX_NAMES, SETPOINT_FRAME_MAX};
use session::{ImageMark, Scan, Session, CAMERA_OUTPUTS};

/// Room for two of the largest frames, so one tick can finish a frame that
/// is still arriving while the next one starts.
const RX_CAPACITY: usize = 2 * MAX_FRAME_LEN;

/// How long `shutdown()` waits for the worker to exit before it kills it.
const STOP_GRACE: Duration = Duration::from_secs(5);

const PNG_FORMAT: &str = "png";

/// The node's outputs, in the order its per-output counters use.
const OUTPUTS: [&str; 4] = ["joint_state", "front", "wrist", "truth"];

/// The live worker and everything the node keeps about its stream. Rebuilt,
/// never restored: a resim has no worker.
struct Link {
    child: Child,
    sock: UnixStream,
    rx: Vec<u8>,
    filled: usize,
    session: Session,
    eof: bool,
    /// The worker said goodbye; the run is stopping.
    closing: bool,
    /// Newest setpoint per joint (worker order) not yet sent.
    pending: [Option<f64>; MAX_NAMES],
    out: [u8; SETPOINT_FRAME_MAX],
    out_len: usize,
    out_sent: usize,
    published_joint_states: u64,
    published_images: [u64; 2],
    published_truths: u64,
    applied_targets: u64,
    superseded: FailureRegimeLatch,
    refused_targets: FailureRegimeLatch,
    dropped_targets: FailureRegimeLatch,
    write_stalls: FailureRegimeLatch,
    /// One per output, in [`OUTPUTS`] order.
    unpublished: [FailureRegimeLatch; 4],
}

impl Link {
    fn new(child: Child, sock: UnixStream) -> Self {
        Self {
            child,
            sock,
            rx: vec![0u8; RX_CAPACITY],
            filled: 0,
            session: Session::default(),
            eof: false,
            closing: false,
            pending: [None; MAX_NAMES],
            out: [0u8; SETPOINT_FRAME_MAX],
            out_len: 0,
            out_sent: 0,
            published_joint_states: 0,
            published_images: [0; 2],
            published_truths: 0,
            applied_targets: 0,
            superseded: FailureRegimeLatch::new(),
            refused_targets: FailureRegimeLatch::new(),
            dropped_targets: FailureRegimeLatch::new(),
            write_stalls: FailureRegimeLatch::new(),
            unpublished: Default::default(),
        }
    }

    /// Read the socket until it would block, end of file, or the buffer is
    /// full. A full buffer leaves the fd readable, so the node fires again.
    fn read_available(&mut self) -> Result<(), NodeError> {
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
        Ok(())
    }

    /// Drop the scanned frames from the front of the buffer.
    fn compact(&mut self, consumed: usize) {
        self.filled = drop_front(&mut self.rx, self.filled, consumed);
    }

    /// Send the pending setpoints, finishing an earlier partial write first.
    fn flush_setpoints(&mut self) -> Result<(), NodeError> {
        if self.out_sent == self.out_len && self.pending.iter().any(Option::is_some) {
            self.out_len = proto::encode_setpoints(&self.pending, &mut self.out);
            self.out_sent = 0;
            self.pending = [None; MAX_NAMES];
        }
        while self.out_sent < self.out_len {
            match self.sock.write(&self.out[self.out_sent..self.out_len]) {
                Ok(n) => self.out_sent += n,
                Err(e) if e.kind() == ErrorKind::WouldBlock => {
                    // The worker drains its socket every physics step, so a
                    // full buffer means it is stalled. Keep the rest for the
                    // next tick; newer setpoints wait in `pending`.
                    let unsent = self.out_len - self.out_sent;
                    let total = self.write_stalls.total_failures() + 1;
                    match self.write_stalls.on_failure() {
                        RegimeDecision::Loud | RegimeDecision::StillFailing { .. } => {
                            tracing::warn!(
                                node_id = "mujoco_world",
                                size_bytes = unsent,
                                total_failures = total,
                                "the MuJoCo worker is not reading its socket: setpoints wait for the next tick"
                            )
                        }
                        RegimeDecision::Suppressed { .. } => tracing::debug!(
                            node_id = "mujoco_world",
                            size_bytes = unsent,
                            total_failures = total,
                            "setpoint write would block again"
                        ),
                    }
                    return Ok(());
                }
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => return Err(NodeError::Io(e)),
            }
        }
        if let Some(suppressed) = self.write_stalls.on_success() {
            tracing::info!(
                node_id = "mujoco_world",
                suppressed_count = suppressed,
                "the MuJoCo worker reads its socket again"
            );
        }
        Ok(())
    }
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
    /// The first worker-less tick was logged.
    noted_no_worker: bool,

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
        let args = worker::WorkerArgs {
            python: &self.python,
            scene: &self.scene,
            urdf: &self.urdf,
            front_camera: &self.front_camera,
            wrist_camera: &self.wrist_camera,
            headless: self.headless,
            library_path: &self.library_path,
        };
        match worker::spawn(&args) {
            Ok((child, sock)) => {
                let fd = sock.as_raw_fd();
                tracing::info!(
                    node_id = "mujoco_world",
                    pid = child.id(),
                    headless = self.headless,
                    "MuJoCo worker started"
                );
                self.link = Some(Link::new(child, sock));
                ExternalSource::Fd(fd)
            }
            Err(error) => {
                tracing::error!(
                    node_id = "mujoco_world",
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
        let Some(mut link) = self.link.take() else {
            if !self.noted_no_worker {
                self.noted_no_worker = true;
                tracing::info!(
                    node_id = "mujoco_world",
                    "no MuJoCo worker in this run (a resim): the recording supplies the World's frames"
                );
            }
            return Ok(());
        };
        let result = self.step(&mut link, dropped);
        self.link = Some(link);
        result
    }

    fn shutdown(&mut self) -> Result<(), NodeError> {
        let Some(link) = self.link.take() else {
            return Ok(());
        };
        let pid = link.child.id();
        tracing::info!(
            node_id = "mujoco_world",
            pid,
            joint_states = link.published_joint_states,
            front_images = link.published_images[0],
            wrist_images = link.published_images[1],
            truths = link.published_truths,
            applied_targets = link.applied_targets,
            refused_targets = link.refused_targets.total_failures(),
            dropped_targets = link.dropped_targets.total_failures(),
            superseded_frames = link.superseded.total_failures(),
            unpublished_frames = link
                .unpublished
                .iter()
                .map(FailureRegimeLatch::total_failures)
                .sum::<u64>(),
            "World stopping"
        );
        match worker::stop(link.child, link.sock, STOP_GRACE)? {
            worker::StopOutcome::Exited(status) => {
                tracing::info!(node_id = "mujoco_world", pid, %status, "MuJoCo worker exited")
            }
            worker::StopOutcome::Killed(status) => tracing::warn!(
                node_id = "mujoco_world",
                pid,
                %status,
                "MuJoCo worker did not exit after its socket closed and was killed"
            ),
        }
        Ok(())
    }

    /// One live tick: read the worker, publish its newest frames, forward the
    /// new setpoints.
    fn step(&mut self, link: &mut Link, dropped: u64) -> Result<(), NodeError> {
        if link.closing {
            return Ok(());
        }
        link.read_available()?;
        let scan = link
            .session
            .scan(&link.rx[..link.filled])
            .map_err(|e| NodeError::Fatal(format!("MuJoCo worker protocol: {e}")))?;
        if scan.hello {
            if let Some(world) = link.session.world() {
                tracing::info!(
                    node_id = "mujoco_world",
                    joints = world.hello.joints.len(),
                    cameras = world.hello.cameras.len(),
                    objects = world.hello.objects.len(),
                    timestep_ns = world.hello.timestep_ns,
                    "MuJoCo World ready"
                );
            }
        }
        self.note_superseded(link, &scan);
        self.take_targets(link, dropped);
        self.publish(link, &scan);
        link.compact(scan.consumed);
        if scan.bye {
            tracing::info!(
                node_id = "mujoco_world",
                "the viewer window was closed: stopping the run"
            );
            link.closing = true;
            self.request_shutdown();
            return Ok(());
        }
        if link.eof {
            return Err(NodeError::Fatal(
                "the MuJoCo worker closed its socket: it exited, and its own error is above in this log"
                    .to_owned(),
            ));
        }
        link.flush_setpoints()
    }

    /// Fold this tick's `joint_target` frames into the pending setpoints.
    fn take_targets(&mut self, link: &mut Link, dropped: u64) {
        if dropped > 0 {
            let loud = record_failures(&mut link.dropped_targets, dropped);
            let total = link.dropped_targets.total_failures();
            if loud {
                tracing::warn!(
                    node_id = "mujoco_world",
                    input = "joint_target",
                    dropped,
                    total_failures = total,
                    "joint_target frames were dropped before the World read them; the newer frames still apply"
                );
            } else {
                tracing::debug!(
                    node_id = "mujoco_world",
                    input = "joint_target",
                    dropped,
                    total_failures = total,
                    "joint_target frames dropped again"
                );
            }
        } else if let Some(suppressed) = link.dropped_targets.on_success() {
            tracing::info!(
                node_id = "mujoco_world",
                input = "joint_target",
                suppressed_count = suppressed,
                "joint_target frames arrive without drops again"
            );
        }
        let Some(world) = link.session.world() else {
            let frames = self.joint_target.len();
            if frames > 0 {
                tracing::warn!(
                    node_id = "mujoco_world",
                    frames,
                    "joint_target frames arrived before the MuJoCo World was ready and were refused"
                );
            }
            return;
        };
        for frame in self.joint_target.iter() {
            let outcome = targets::apply_target(
                &world.hello.joints,
                frame.name_bytes(),
                frame.position(),
                &mut link.pending[..world.hello.joints.len()],
            );
            match outcome {
                Ok(_) => {
                    link.applied_targets += 1;
                    if let Some(suppressed) = link.refused_targets.on_success() {
                        tracing::info!(
                            node_id = "mujoco_world",
                            input = "joint_target",
                            suppressed_count = suppressed,
                            "joint_target frames are accepted again"
                        );
                    }
                }
                Err(refusal) => {
                    let total = link.refused_targets.total_failures() + 1;
                    match link.refused_targets.on_failure() {
                        RegimeDecision::Loud | RegimeDecision::StillFailing { .. } => {
                            tracing::warn!(
                                node_id = "mujoco_world",
                                input = "joint_target",
                                error = %refusal,
                                total_failures = total,
                                "joint_target frame refused, no setpoint changed"
                            )
                        }
                        RegimeDecision::Suppressed { .. } => tracing::debug!(
                            node_id = "mujoco_world",
                            input = "joint_target",
                            error = %refusal,
                            total_failures = total,
                            "joint_target frame refused again"
                        ),
                    }
                }
            }
        }
    }

    /// Count frames a newer frame of the same kind replaced in one tick.
    ///
    /// The count is the run's loss of intermediate samples, so its regime never
    /// closes: the first one warns, then each decade of the total (10, 100, ...).
    fn note_superseded(&mut self, link: &mut Link, scan: &Scan) {
        if scan.superseded == 0 {
            return;
        }
        let loud = record_failures(&mut link.superseded, scan.superseded);
        let total = link.superseded.total_failures();
        if loud {
            tracing::warn!(
                node_id = "mujoco_world",
                superseded = scan.superseded,
                total_failures = total,
                "the node fell behind its worker: when that happens only the newest frame of each kind is published"
            );
        } else {
            tracing::debug!(
                node_id = "mujoco_world",
                superseded = scan.superseded,
                total_failures = total,
                "worker frames superseded again"
            );
        }
    }

    /// Publish the newest frame of each kind the scan found.
    ///
    /// Every port assignment is fallible (the macro adds the `?`): a PNG above
    /// the output's `max_slice_len` fails its write. Such a frame is dropped,
    /// counted and logged per output; the tick's other outputs still publish.
    fn publish(&mut self, link: &mut Link, scan: &Scan) {
        if scan.joints {
            let written = self.write_joint_state(link.session.joints());
            if note_written(&mut link.unpublished, 0, written) {
                link.published_joint_states += 1;
            }
        }
        if let Some(mark) = scan.images[0] {
            let written = self.write_front(&link.rx, mark);
            if note_written(&mut link.unpublished, 1, written) {
                link.published_images[0] += 1;
            }
        }
        if let Some(mark) = scan.images[1] {
            let written = self.write_wrist(&link.rx, mark);
            if note_written(&mut link.unpublished, 2, written) {
                link.published_images[1] += 1;
            }
        }
        if scan.truth {
            let written = self.write_truth(link.session.truth_json());
            if note_written(&mut link.unpublished, 3, written) {
                link.published_truths += 1;
            }
        }
    }

    fn write_joint_state(&mut self, j: session::Joints<'_>) -> Result<(), NodeError> {
        self.joint_state.header.stamp = Time::from_ns(j.sim_time_ns);
        self.joint_state.header.frame_id = "";
        self.joint_state.name = j.name_bytes;
        self.joint_state.position = j.position;
        self.joint_state.velocity = j.velocity;
        self.joint_state.effort = j.effort;
        Ok(())
    }

    fn write_front(&mut self, rx: &[u8], mark: ImageMark) -> Result<(), NodeError> {
        self.front.header.stamp = Time::from_ns(mark.sim_time_ns);
        self.front.header.frame_id = CAMERA_OUTPUTS[0];
        self.front.format = PNG_FORMAT;
        self.front.data = &rx[mark.start..mark.end];
        Ok(())
    }

    fn write_wrist(&mut self, rx: &[u8], mark: ImageMark) -> Result<(), NodeError> {
        self.wrist.header.stamp = Time::from_ns(mark.sim_time_ns);
        self.wrist.header.frame_id = CAMERA_OUTPUTS[1];
        self.wrist.format = PNG_FORMAT;
        self.wrist.data = &rx[mark.start..mark.end];
        Ok(())
    }

    fn write_truth(&mut self, json: &[u8]) -> Result<(), NodeError> {
        let json = std::str::from_utf8(json)
            .map_err(|e| NodeError::Logic(format!("truth JSON is not UTF-8: {e}")))?;
        self.truth.data = json;
        Ok(())
    }
}

/// Count and log the outcome of writing one frame to output `OUTPUTS[i]`;
/// true when it was written.
fn note_written(
    latches: &mut [FailureRegimeLatch; 4],
    i: usize,
    written: Result<(), NodeError>,
) -> bool {
    let output = OUTPUTS[i];
    let latch = &mut latches[i];
    let error = match written {
        Ok(()) => {
            if let Some(suppressed) = latch.on_success() {
                tracing::info!(
                    node_id = "mujoco_world",
                    output,
                    suppressed_count = suppressed,
                    "the World writes this output again"
                );
            }
            return true;
        }
        Err(error) => error,
    };
    let loud = record_failures(latch, 1);
    let total = latch.total_failures();
    if loud {
        tracing::warn!(
            node_id = "mujoco_world",
            output,
            %error,
            total_failures = total,
            "a World frame could not be written and was dropped"
        );
    } else {
        tracing::debug!(
            node_id = "mujoco_world",
            output,
            %error,
            total_failures = total,
            "a World frame was dropped again"
        );
    }
    false
}

/// Move the bytes `consumed..filled` of `buf` to its front and return the new
/// fill level.
fn drop_front(buf: &mut [u8], filled: usize, consumed: usize) -> usize {
    buf.copy_within(consumed..filled, 0);
    filled - consumed
}

/// Record `count` failures on `latch`; true when any of them is a loud one.
fn record_failures(latch: &mut FailureRegimeLatch, count: u64) -> bool {
    let mut loud = false;
    for _ in 0..count {
        loud |= !matches!(latch.on_failure(), RegimeDecision::Suppressed { .. });
    }
    loud
}
