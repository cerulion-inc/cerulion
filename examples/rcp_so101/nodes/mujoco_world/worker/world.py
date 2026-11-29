"""The MuJoCo World worker of the rcp_so101 workspace.

The mujoco_world node starts this script in its external_source() with one end
of a socket pair as fd 0 and fd 1. It:

- steps MuJoCo at the model timestep, paced to the wall clock;
- sends the joint state at 100 Hz and every free object's pose at 10 Hz,
  stamped with simulation time (step count times timestep);
- renders colour and depth for the front and wrist cameras at 5 Hz from
  simulation time 0, from a copy of the state on a separate thread;
- applies each setpoint the node sends to that joint's position actuator;
- shows the passive viewer unless `--headless`;
- exits when the node closes the socket, and says goodbye when the viewer
  window is closed.

Frames go through one sender thread, so the physics never blocks on the socket.
The protocol is in wire.py.
"""

import argparse
import os
import platform
import queue
import socket
import sys
import threading
import time
import xml.etree.ElementTree as ET

# `-I` leaves the script's folder off sys.path; wire.py lives beside this file.
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wire  # noqa: E402

JOINT_PERIOD_NS = 10_000_000
TRUTH_PERIOD_NS = 100_000_000
CAMERA_PERIOD_NS = 200_000_000
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
PNG_LEVEL = 6
VIEWER_PERIOD_S = 1.0 / 60.0
# Further behind the wall clock than this (a stalled machine), the pacer
# restarts from now instead of running the backlog at full speed.
MAX_BEHIND_S = 0.1
SEND_BUFFER_BYTES = 4 * 1024 * 1024
# Frames waiting for the socket beyond this are dropped and counted.
MAX_QUEUED_FRAMES = 512


def log(message):
    print(f"mujoco_world worker: {message}", file=sys.stderr, flush=True)


def parse_args(argv):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--scene", required=True, help="MJCF scene")
    ap.add_argument("--urdf", required=True, help="robot URDF whose joint names are published")
    ap.add_argument("--front-camera", required=True, help="MJCF camera behind the front output")
    ap.add_argument("--wrist-camera", required=True, help="MJCF camera behind the wrist output")
    ap.add_argument("--headless", action="store_true", help="no viewer window")
    return ap.parse_args(argv)


def gl_backend(headless, system, environ):
    """The MUJOCO_GL value to set before MuJoCo is imported, or None to keep it.

    MuJoCo picks its OpenGL backend from MUJOCO_GL when it is imported. On Linux
    its default, GLFW, needs a display even to render offscreen, so a headless
    run there with no display and MUJOCO_GL unset or empty uses EGL. A set
    MUJOCO_GL is kept; macOS renders offscreen without a display by default."""
    if not headless or system != "Linux" or environ.get("MUJOCO_GL", "").strip():
        return None
    if environ.get("DISPLAY") or environ.get("WAYLAND_DISPLAY"):
        return None
    return "egl"


def urdf_moving_joints(path):
    """Names of the URDF joints that move (every type but fixed).

    Only the `<joint>` children of `<robot>`: a `<transmission>` names its joint
    in a nested `<joint>` element too."""
    root = ET.parse(path).getroot()
    return [j.get("name") for j in root.findall("joint") if j.get("type") != "fixed"]


def depth_png(depth_m, clear_depth_m):
    """Encode MuJoCo optical-axis metres as unsigned 16-bit millimetres."""
    import numpy as np

    # The clear value is measured in the same projection and depth buffer.
    # Comparing two bounds also excludes NaN and infinity.
    metres = np.where((depth_m > 0) & (depth_m < clear_depth_m), depth_m, 0)
    mm = np.rint(metres.astype(np.float64) * 1000)
    mm[mm > 65535] = 0
    height, width = depth_m.shape
    return wire.png_gray16(mm.astype(">u2").tobytes(), width, height, PNG_LEVEL)


def render_depth(renderer):
    renderer.enable_depth_rendering()
    try:
        return renderer.render()
    finally:
        renderer.disable_depth_rendering()


class Sender(threading.Thread):
    """Writes queued frames to the socket in order; the only writer."""

    def __init__(self, sock):
        super().__init__(name="sender", daemon=True)
        self._sock = sock
        self._queue = queue.Queue(MAX_QUEUED_FRAMES)
        self.dropped = 0
        self.error = None

    def put(self, frame):
        try:
            self._queue.put_nowait(frame)
        except queue.Full:
            self.dropped += 1

    def run(self):
        while (frame := self._queue.get()) is not None:
            try:
                self._sock.sendall(frame)
            except OSError as e:
                self.error = e
                return

    def close(self, timeout, last):
        """Queue `last` (if any) behind everything queued, send it all, then
        stop, waiting at most `timeout` seconds for each step."""
        for frame in ([last] if last else []) + [None]:
            try:
                self._queue.put(frame, timeout=timeout)
            except queue.Full:
                self.dropped += 1
        self.join(timeout)


class Cameras(threading.Thread):
    """Renders the cameras from state snapshots on its own thread.

    `offer()` runs on the physics thread and only copies the state. One snapshot
    can wait while another renders; one offered while a snapshot already waits
    is skipped and counted."""

    def __init__(self, mujoco, model, camera_ids, sender):
        super().__init__(name="cameras", daemon=True)
        self._mj = mujoco
        self._m = model
        self._camera_ids = camera_ids
        self._sender = sender
        self._spec = mujoco.mjtState.mjSTATE_INTEGRATION
        self._queue = queue.Queue(1)
        self.ready = threading.Event()
        self.skipped = 0
        self.error = None

    def offer(self, data, sim_time_ns):
        import numpy as np
        state = np.empty(self._mj.mj_stateSize(self._m, self._spec))
        self._mj.mj_getState(self._m, data, state, self._spec)
        try:
            self._queue.put_nowait((sim_time_ns, state))
        except queue.Full:
            self.skipped += 1

    def stop(self, timeout):
        try:
            self._queue.put(None, timeout=timeout)
        except queue.Full:
            pass
        self.join(timeout)

    def _clear_depths(self, renderer, data):
        depths = []
        for cam in self._camera_ids:
            renderer.update_scene(data, camera=cam)
            # Read the actual background value. Perspective depth inversion
            # in MuJoCo can round it away from the model's far distance.
            renderer.scene.ngeom = 0  # repopulated by the next update_scene()
            depths.append(render_depth(renderer)[0, 0])
        return depths

    def _render(self, renderer, data):
        mj = self._mj
        mj.mj_forward(self._m, data)
        for cam in self._camera_ids:
            renderer.update_scene(data, camera=cam)
            renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
            renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
            yield wire.png_rgb(renderer.render().tobytes(), CAMERA_WIDTH, CAMERA_HEIGHT, PNG_LEVEL)

    def _render_depths(self, renderer, data, clear_depths):
        mj = self._mj
        for cam, clear_depth in zip(self._camera_ids, clear_depths, strict=True):
            renderer.update_scene(data, camera=cam)
            renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
            renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
            yield depth_png(render_depth(renderer), clear_depth)

    def _render_pairs(self, rgb_renderer, depth_renderer, data, clear_depths):
        # Keep the colour draws together before the depth pass. The renderers
        # have separate contexts so depth mode never touches the colour buffer.
        colours = list(self._render(rgb_renderer, data))
        return zip(colours, self._render_depths(depth_renderer, data, clear_depths), strict=True)

    def run(self):
        mj = self._mj
        try:
            data = mj.MjData(self._m)
            # The renderers belong to this thread. Warm up both before the
            # physics starts so the 5 Hz cadence holds from time 0.
            with (mj.Renderer(self._m, CAMERA_HEIGHT, CAMERA_WIDTH) as rgb_renderer,
                  mj.Renderer(self._m, CAMERA_HEIGHT, CAMERA_WIDTH) as depth_renderer):
                list(self._render(rgb_renderer, data))
                clear_depths = self._clear_depths(depth_renderer, data)
                list(self._render_depths(depth_renderer, data, clear_depths))
                self.ready.set()
                while (item := self._queue.get()) is not None:
                    sim_time_ns, state = item
                    mj.mj_setState(self._m, data, state, self._spec)
                    pairs = self._render_pairs(rgb_renderer, depth_renderer, data, clear_depths)
                    for slot, (rgb, depth) in enumerate(pairs):
                        self._sender.put(wire.image(sim_time_ns, slot, rgb, depth))
        except Exception as e:  # reported by the physics loop, which then exits
            self.error = e
            self.ready.set()


class Robot:
    """The actuated joints, in joint order, and the free objects."""

    def __init__(self, mujoco, m):
        hinge_or_slide = (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
        joints = {}
        for a in range(m.nu):
            j = int(m.actuator_trnid[a, 0])
            if int(m.actuator_trntype[a]) != int(mujoco.mjtTrn.mjTRN_JOINT) or j in joints \
                    or int(m.jnt_type[j]) not in hinge_or_slide:
                raise SystemExit(f"actuator {m.actuator(a).name!r} must be the only one on a hinge or slide joint")
            joints[j] = a
        order = sorted(joints)
        self.names = [m.joint(j).name for j in order]
        self.qpos = [int(m.jnt_qposadr[j]) for j in order]
        self.dof = [int(m.jnt_dofadr[j]) for j in order]
        self.actuator = [joints[j] for j in order]
        free = int(mujoco.mjtJoint.mjJNT_FREE)
        self.objects = {m.body(b).name: int(m.jnt_qposadr[m.body_jntadr[b]]) for b in range(m.nbody)
                        if m.body_jntnum[b] > 0 and int(m.jnt_type[m.body_jntadr[b]]) == free}

    def joint_samples(self, d):
        return [(float(d.qpos[q]), float(d.qvel[v]), float(d.qfrc_actuator[v])) for q, v in zip(self.qpos, self.dof)]

    def poses(self, d):
        return {name: [float(x) for x in d.qpos[q:q + 7]] for name, q in self.objects.items()}


def load(mujoco, args):
    m = mujoco.MjModel.from_xml_path(args.scene)
    d = mujoco.MjData(m)
    robot = Robot(mujoco, m)
    urdf = urdf_moving_joints(args.urdf)
    if sorted(urdf) != sorted(robot.names):
        raise SystemExit(
            f"the scene's actuated joints {robot.names} are not the moving joints of {args.urdf}: {urdf}")
    camera_ids = []
    for name in (args.front_camera, args.wrist_camera):
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, name)
        if cam < 0:
            raise SystemExit(f"the scene has no camera {name!r}; it has {[m.camera(i).name for i in range(m.ncam)]}")
        camera_ids.append(cam)
    key = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key >= 0:
        mujoco.mj_resetDataKeyframe(m, d, key)
    for q, a in zip(robot.qpos, robot.actuator):
        d.ctrl[a] = d.qpos[q]
    mujoco.mj_forward(m, d)
    return m, d, robot, camera_ids


def run(sock, args):
    import mujoco

    m, d, robot, camera_ids = load(mujoco, args)
    timestep_ns = round(m.opt.timestep * 1e9)
    sender = Sender(sock)
    sender.start()
    viewer = None
    if not args.headless:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False)
        viewer.cam.lookat[:] = [0.2, -0.05, 0.05]
        viewer.cam.distance = 0.85
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -28
        viewer.sync()
    cameras = Cameras(mujoco, m, camera_ids, sender)
    cameras.start()
    cameras.ready.wait()
    sender.put(wire.hello(robot.names))

    reader = wire.SetpointReader(len(robot.names))
    sync_every = max(1, round(VIEWER_PERIOD_S / m.opt.timestep))
    step = 0
    next_joint = next_truth = next_camera = 0
    late_restarts = 0
    reason = "the node closed the socket"
    bye = None
    period_s = timestep_ns / 1e9
    next_wall = time.perf_counter()
    try:
        while True:
            if sender.error is not None or cameras.error is not None:
                raise sender.error or cameras.error
            sim_time_ns = step * timestep_ns
            if sim_time_ns >= next_joint:
                sender.put(wire.joints(sim_time_ns, robot.joint_samples(d)))
                next_joint += JOINT_PERIOD_NS
            if sim_time_ns >= next_truth:
                sender.put(wire.truth(sim_time_ns, robot.poses(d)))
                next_truth += TRUTH_PERIOD_NS
            if sim_time_ns >= next_camera:
                cameras.offer(d, sim_time_ns)
                next_camera += CAMERA_PERIOD_NS

            try:
                data = sock.recv(65536, socket.MSG_DONTWAIT)
            except BlockingIOError:
                data = None
            if data == b"":
                break
            if data:
                for frame in reader.feed(data):
                    for joint, position in frame:
                        d.ctrl[robot.actuator[joint]] = position

            mujoco.mj_step(m, d)
            step += 1

            if viewer is not None and step % sync_every == 0:
                viewer.sync()
                if not viewer.is_running():
                    reason = "the viewer window was closed"
                    bye = wire.BYE
                    break

            next_wall += period_s
            now = time.perf_counter()
            if now < next_wall:
                time.sleep(next_wall - now)
            elif now - next_wall > MAX_BEHIND_S:
                next_wall = now
                late_restarts += 1
    finally:
        # The camera thread may still queue a frame; the bye goes after it,
        # so it is the last frame the node reads.
        cameras.stop(2.0)
        sender.close(2.0, bye)
        if viewer is not None:
            viewer.close()
    log(f"exiting: {reason}; {step} steps ({step * timestep_ns / 1e9:.2f} s simulated), "
        f"{late_restarts} pacer restarts, {cameras.skipped} camera snapshots skipped, "
        f"{sender.dropped} frames dropped")


def take_protocol_fd():
    """Move the protocol off fd 1 and point fd 1 at stderr and fd 0 at
    /dev/null, so a stray print from any library cannot corrupt the frames.
    Runs before MuJoCo is imported."""
    proto_fd = os.dup(1)
    os.dup2(2, 1)
    null = os.open(os.devnull, os.O_RDONLY)
    os.dup2(null, 0)
    os.close(null)
    return proto_fd


def main(argv):
    proto_fd = take_protocol_fd()
    args = parse_args(argv)
    backend = gl_backend(args.headless, platform.system(), os.environ)
    if backend is not None:
        os.environ["MUJOCO_GL"] = backend
        log(f"headless with no display: MUJOCO_GL={backend}")
    sock = socket.socket(fileno=proto_fd)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SEND_BUFFER_BYTES)
    try:
        run(sock, args)
    except (BrokenPipeError, ConnectionResetError):
        log("exiting: the node closed the socket")
    except wire.ProtocolError as e:
        log(f"exiting: {e}")
        return 2
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
