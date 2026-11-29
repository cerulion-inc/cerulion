"""The MuJoCo World worker of the rcp_so101 workspace.

The mujoco_world node starts this script in its external_source() with one end
of a socket pair as fd 0 and fd 1; it is not meant to be started by hand. It:

- steps MuJoCo at the model timestep, paced to the wall clock;
- sends the joint state at 100 Hz and every free object's pose at 10 Hz,
  stamped with simulation time (step count times timestep);
- renders the `front` and `wrist` cameras at 5 Hz on its own thread, from a
  copy of the state, so the physics never waits for a render;
- applies each setpoint the node sends to that joint's position actuator;
- shows the passive viewer unless `--headless`;
- exits when the node closes the socket, and says goodbye when the viewer
  window is closed.

Frames go through one sender thread, so the physics never blocks on the socket.
The protocol is in wire.py.
"""

import argparse
import collections
import os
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
MAX_QUEUED_BYTES = 32 * 1024 * 1024
CAMERA_OUTPUTS = ("front", "wrist")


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


def urdf_moving_joints(path):
    """Names of the URDF joints that move (every type but fixed).

    Only the `<joint>` children of `<robot>`: a `<transmission>` names its joint
    in a nested `<joint>` element too."""
    root = ET.parse(path).getroot()
    return [j.get("name") for j in root.findall("joint") if j.get("type") != "fixed"]


class Sender(threading.Thread):
    """Writes queued frames to the socket in order; the only writer."""

    def __init__(self, sock):
        super().__init__(name="sender", daemon=True)
        self._sock = sock
        self._queue = collections.deque()
        self._queued = 0
        self._cond = threading.Condition()
        self._closing = False
        self.dropped = 0
        self.error = None

    def put(self, frame, droppable=True):
        with self._cond:
            if self._closing:
                # Only the camera thread can still be finishing a render.
                self.dropped += 1
                return
            if droppable and self._queued + len(frame) > MAX_QUEUED_BYTES:
                self.dropped += 1
                return
            self._queue.append(frame)
            self._queued += len(frame)
            self._cond.notify()

    def run(self):
        while True:
            with self._cond:
                while not self._queue and not self._closing:
                    self._cond.wait()
                if not self._queue:
                    return
                frame = self._queue.popleft()
                self._queued -= len(frame)
            try:
                self._sock.sendall(frame)
            except OSError as e:
                self.error = e
                return

    def close(self, timeout, last=None):
        """Queue `last` (if any) behind everything queued, send it all, then
        stop, waiting at most `timeout` seconds."""
        with self._cond:
            if last is not None:
                self._queue.append(last)
                self._queued += len(last)
            self._closing = True
            self._cond.notify()
        self.join(timeout)


class Cameras(threading.Thread):
    """Renders the cameras from state snapshots, one snapshot at a time.

    `offer()` runs on the physics thread and only copies the state; when the
    previous snapshot is still rendering, the new one is skipped and counted."""

    def __init__(self, mujoco, model, camera_ids, sender):
        super().__init__(name="cameras", daemon=True)
        self._mj = mujoco
        self._m = model
        self._camera_ids = camera_ids
        self._sender = sender
        self._spec = mujoco.mjtState.mjSTATE_INTEGRATION
        size = mujoco.mj_stateSize(model, self._spec)
        import numpy as np
        self._state = np.empty(size)
        self._cond = threading.Condition()
        self._busy = False
        self._ready = False
        self._stopping = False
        self._sim_time_ns = 0
        self.skipped = 0
        self.error = None

    def offer(self, data, sim_time_ns):
        with self._cond:
            if self._busy or self._ready:
                self.skipped += 1
                return
            self._mj.mj_getState(self._m, data, self._state, self._spec)
            self._sim_time_ns = sim_time_ns
            self._ready = True
            self._cond.notify()

    def stop(self, timeout):
        with self._cond:
            self._stopping = True
            self._cond.notify()
        self.join(timeout)

    def run(self):
        mj = self._mj
        try:
            data = mj.MjData(self._m)
            # The renderer and its GL context belong to this thread.
            renderer = mj.Renderer(self._m, CAMERA_HEIGHT, CAMERA_WIDTH)
            while True:
                with self._cond:
                    while not self._ready and not self._stopping:
                        self._cond.wait()
                    if self._stopping:
                        break
                    mj.mj_setState(self._m, data, self._state, self._spec)
                    sim_time_ns = self._sim_time_ns
                    self._ready = False
                    self._busy = True
                mj.mj_forward(self._m, data)
                for index, cam in enumerate(self._camera_ids):
                    renderer.update_scene(data, camera=cam)
                    renderer.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = 0
                    renderer.scene.flags[mj.mjtRndFlag.mjRND_REFLECTION] = 0
                    rgb = renderer.render()
                    png = wire.png_rgb(rgb.tobytes(), CAMERA_WIDTH, CAMERA_HEIGHT, PNG_LEVEL)
                    self._sender.put(wire.image(sim_time_ns, index, CAMERA_WIDTH, CAMERA_HEIGHT, png))
                with self._cond:
                    self._busy = False
            renderer.close()
        except Exception as e:  # reported by the physics loop, which then exits
            self.error = e


class Robot:
    """The actuated joints, in joint order, and the free objects."""

    def __init__(self, mujoco, m):
        joints = {}
        for a in range(m.nu):
            if int(m.actuator_trntype[a]) != int(mujoco.mjtTrn.mjTRN_JOINT):
                raise SystemExit(f"actuator {m.actuator(a).name!r} does not drive a joint")
            j = int(m.actuator_trnid[a, 0])
            if j in joints:
                raise SystemExit(f"joint {m.joint(j).name!r} has two actuators")
            if int(m.jnt_type[j]) not in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
                raise SystemExit(f"actuated joint {m.joint(j).name!r} is not a hinge or slide joint")
            joints[j] = a
        order = sorted(joints)
        self.names = [m.joint(j).name for j in order]
        self.qpos = [int(m.jnt_qposadr[j]) for j in order]
        self.dof = [int(m.jnt_dofadr[j]) for j in order]
        self.actuator = [joints[j] for j in order]
        self.objects = []
        self.object_qpos = []
        for b in range(m.nbody):
            if m.body_jntnum[b] > 0:
                j = int(m.body_jntadr[b])
                if int(m.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
                    self.objects.append(m.body(b).name)
                    self.object_qpos.append(int(m.jnt_qposadr[j]))

    def joint_samples(self, d):
        return [(float(d.qpos[q]), float(d.qvel[v]), float(d.qfrc_actuator[v])) for q, v in zip(self.qpos, self.dof)]

    def poses(self, d):
        return [tuple(float(x) for x in d.qpos[q:q + 7]) for q in self.object_qpos]

    def hold(self, d):
        for q, a in zip(self.qpos, self.actuator):
            d.ctrl[a] = d.qpos[q]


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
            known = [m.camera(i).name for i in range(m.ncam)]
            raise SystemExit(f"the scene has no camera {name!r}; it has {known}")
        camera_ids.append(cam)
    key = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key >= 0:
        mujoco.mj_resetDataKeyframe(m, d, key)
    robot.hold(d)
    mujoco.mj_forward(m, d)
    return m, d, robot, camera_ids


def run(sock, args):
    import mujoco

    m, d, robot, camera_ids = load(mujoco, args)
    timestep_ns = round(m.opt.timestep * 1e9)
    sender = Sender(sock)
    sender.start()
    sender.put(wire.hello(timestep_ns, robot.names, list(CAMERA_OUTPUTS), robot.objects), droppable=False)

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
            if sender.error is not None or cameras.error is not None:
                raise sender.error or cameras.error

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
                    bye = wire.bye(wire.BYE_VIEWER_CLOSED)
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
        sender.close(2.0, last=bye)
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
