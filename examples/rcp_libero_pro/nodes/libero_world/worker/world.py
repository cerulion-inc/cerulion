"""Run a pinned LIBERO-PRO Franka Panda cell over the World's socket."""

import argparse
import hashlib
import math
import os
from pathlib import Path
import queue
import socket
import sys
import threading
import time
import xml.etree.ElementTree as ET

# Isolated Python does not put the script's directory on sys.path.
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cells
from gl_macos import configure_gl
import wire


ARM_JOINTS = tuple(f"panda_joint{i}" for i in range(1, 8))
JOINTS = ARM_JOINTS + ("panda_finger_joint1", "panda_finger_joint2")
SIM_JOINTS = tuple(f"robot0_joint{i}" for i in range(1, 8)) + (
    "gripper0_finger_joint1", "gripper0_finger_joint2",
)
SIGNS = (1,) * 8 + (-1,)
SIM_CAMERAS = ("agentview", "robot0_eye_in_hand")
JP_KEYS = ("robot_name", "sim", "eef_name", "eef_rot_offset", "joint_indexes",
           "actuator_range", "policy_freq", "ndim")
ARM_SCALE = 0.2
SETTLE = [0.0] * 6 + [-1.0]
CONTROL_PERIOD_NS = 50_000_000
CONTROL_PERIOD_S = CONTROL_PERIOD_NS / 1e9
CAMERA_PX = 256
FINGER_MAX_M = 0.04
FINGER_MID_M = FINGER_MAX_M / 2.0
FINGER_COUPLE_TOL_M = 1e-4
LIMIT_TOL = 1e-6
SOCKET_SNDBUF = 4 * 1024 * 1024


def take_protocol_fd():
    """Keep simulator output off the socket and give libraries no stdin."""
    proto_fd = os.dup(1)
    os.dup2(2, 1)
    null = os.open(os.devnull, os.O_RDONLY)
    try:
        os.dup2(null, 0)
    finally:
        os.close(null)
    return proto_fd


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cells", type=Path, default="scene/cells.json")
    parser.add_argument("--sha256", type=Path, default="scene/LIBERO-PRO-data.sha256")
    parser.add_argument("--urdf", type=Path, default="body/robot.urdf")
    parser.add_argument("--cell", default=os.environ.get("CERULION_LIBERO_CELL", ""))
    parser.add_argument("--bx", type=Path, default=os.environ.get("CERULION_LIBERO_BX", "assets/bx"))
    parser.add_argument("--depth", action="store_true", default=None)
    args = parser.parse_args(argv)
    if args.depth is None:
        setting = os.environ.get("CERULION_LIBERO_DEPTH")
        args.depth = setting in ("1", "true")
    return args


def validate_urdf(path):
    """Validate moving joint names and parse each joint's (lower, upper) bounds."""
    try:
        if not path.is_file():
            raise cells.CellError(f"URDF not found: {path}")
        root = ET.parse(path).getroot()
    except cells.CellError:
        raise
    except (OSError, ET.ParseError) as exc:
        raise cells.CellError(f"cannot read URDF {path}: {exc}") from exc
    if root.tag != "robot":
        raise cells.CellError("URDF moving joints do not match the LIBERO-PRO Franka Panda")
    limits = {}
    for joint in root.findall("joint"):
        if joint.get("type") == "fixed":
            continue
        name = joint.get("name", "")
        if name in limits:
            raise cells.CellError(f"URDF declares duplicate moving joint: {name!r}")
        lim = joint.find("limit")
        if lim is None or lim.get("lower") is None or lim.get("upper") is None:
            raise cells.CellError(f"URDF joint {name!r} is missing lower/upper limits")
        try:
            lo = float(lim.get("lower"))
            hi = float(lim.get("upper"))
        except ValueError as exc:
            raise cells.CellError(f"URDF joint {name!r} has non-numeric limits") from exc
        if not (math.isfinite(lo) and math.isfinite(hi) and lo <= hi):
            raise cells.CellError(f"URDF joint {name!r} has invalid limits [{lo}, {hi}]")
        limits[name] = (lo, hi)
    if sorted(limits) != sorted(JOINTS):
        raise cells.CellError("URDF moving joints do not match the LIBERO-PRO Franka Panda")
    return limits


def verify_urdf_limits(urdf_limits, arm_range):
    """Ensure every URDF joint bound lies inside MuJoCo's simulated range."""
    for i, name in enumerate(ARM_JOINTS):
        lo_u, hi_u = urdf_limits[name]
        lo_s, hi_s = float(arm_range[i][0]), float(arm_range[i][1])
        if lo_u < lo_s - LIMIT_TOL or hi_u > hi_s + LIMIT_TOL:
            raise cells.CellError(
                f"URDF limits for {name} [{lo_u}, {hi_u}] exceed MuJoCo limits [{lo_s}, {hi_s}]"
            )
    for name in JOINTS[7:]:
        lo_u, hi_u = urdf_limits[name]
        if lo_u < -LIMIT_TOL or hi_u > FINGER_MAX_M + LIMIT_TOL:
            raise cells.CellError(
                f"URDF limits for {name} [{lo_u}, {hi_u}] exceed gripper limits [0.0, {FINGER_MAX_M}]"
            )


def depth_png(np, model, buffer):
    """Linearize OpenGL NDC depth into big-endian 16-bit millimetres, upright."""
    znear = float(model.vis.map.znear * model.stat.extent)
    zfar = float(model.vis.map.zfar * model.stat.extent)
    raw = buffer[::-1].astype(np.float64)
    # Mask non-finite, negative, zero, and sky/far raw NDC samples before inversion.
    raw_ok = np.isfinite(raw) & (raw > 0.0) & (raw < 1.0)
    safe_raw = np.where(raw_ok, raw, 0.0)
    with np.errstate(divide="ignore", invalid="ignore"):
        z_m = np.where(raw_ok, znear / (1.0 - safe_raw * (1.0 - znear / zfar)), 0.0)
    valid = raw_ok & np.isfinite(z_m) & (z_m > 0.0) & (z_m < zfar * 0.999) & (z_m <= 65.535)
    mm = np.rint(np.where(valid, z_m, 0.0) * 1000.0).astype(">u2")
    height, width = mm.shape
    return wire.png_gray16(mm.tobytes(), width, height)


def gripper_current_action(target_m, np):
    """Map desired finger opening in [0.0, 0.04] m to PandaGripper current_action in [-1, 1].

    Robosuite's SingleArm.grip_action maps current_action[0] linearly to
    ctrl[0] in [0.0, 0.04] and current_action[1] to ctrl[1] in [-0.04, 0.0].
    Setting current_action directly and passing action[7] = 0.0 eliminates the
    4 mm bang-bang step chatter and lets e-stop/hold freeze immediately at the
    measured finger position while preserving full close/open actuator limits.
    """
    u = float(np.clip(target_m / FINGER_MID_M - 1.0, -1.0, 1.0))
    return np.array([u, -u], dtype=np.float64)


def _finite_list(values):
    return [float(v) if math.isfinite(float(v)) else 0.0 for v in values]


class World:
    def __init__(self, env, cell, np, start_state_sha256, urdf_limits=None):
        self.env = env
        self.np = np
        self.cell_id = cell.id
        self.start_state_sha256 = start_state_sha256
        self.sim = env.sim
        self.model = self.sim.model._model
        self.data = self.sim.data._data
        self.robot = env.env.robots[0]
        joints = [self.model.joint(name).id for name in SIM_JOINTS]
        self.qpos = self.model.jnt_qposadr[joints]
        self.dof = self.model.jnt_dofadr[joints]
        self.arm_range = self.model.jnt_range[joints[:7]]
        if urdf_limits is not None:
            verify_urdf_limits(urdf_limits, self.arm_range)
        self.signs = np.array(SIGNS)
        q = self.positions()
        self.q_goal = q[:7].copy()
        # One coupled scalar goal for both mechanically mirrored fingers.
        self.finger_goal = float(np.clip(q[7:].mean(), 0.0, FINGER_MAX_M))
        self.goals = env.env.parsed_problem["goal_state"]
        self.objects = [(name, env.env.obj_body_id[name])
                        for name in sorted(set(env.env.objects_dict) | set(env.env.fixtures_dict))]

    def positions(self):
        return self.data.qpos[self.qpos] * self.signs

    def joint_samples(self):
        d = self.data
        return zip(self.positions(), d.qvel[self.dof] * self.signs,
                   d.qfrc_actuator[self.dof] * self.signs)

    def setpoints(self, entries):
        arm_updates = []
        finger_targets = {}
        for joint, position in entries:
            if not math.isfinite(position):
                raise wire.ProtocolError("non-finite setpoint position")
            if joint < 7:
                arm_updates.append((joint, position))
            else:
                finger_targets[joint] = float(self.np.clip(position, 0.0, FINGER_MAX_M))
        if len(finger_targets) == 2:
            f1, f2 = finger_targets[7], finger_targets[8]
            if abs(f1 - f2) > FINGER_COUPLE_TOL_M:
                raise wire.ProtocolError("conflicting coupled finger targets")
        for joint, position in arm_updates:
            lo, hi = self.arm_range[joint]
            self.q_goal[joint] = self.np.clip(position, lo, hi)
        if finger_targets:
            self.finger_goal = float(sum(finger_targets.values()) / len(finger_targets))

    def step(self):
        q = self.positions()
        action = self.np.empty(8)
        action[:7] = self.np.clip((self.q_goal - q[:7]) / ARM_SCALE, -1.0, 1.0)
        self.robot.gripper.current_action = gripper_current_action(self.finger_goal, self.np)
        action[7] = 0.0
        self.env.step(action)

    def render(self, camera, depth):
        raw = self.sim.render(CAMERA_PX, CAMERA_PX, camera_name=SIM_CAMERAS[camera], depth=depth)
        rgb, depth_image = (raw[0], depth_png(self.np, self.model, raw[1])) if depth else (raw, b"")
        return wire.png_rgb(rgb[::-1].tobytes(), CAMERA_PX, CAMERA_PX), depth_image

    def truth(self, step):
        return {
            "sim_time_ns": step * CONTROL_PERIOD_NS,
            "cell_id": self.cell_id,
            "control_step": step,
            "start_state_sha256": self.start_state_sha256,
            "success": bool(self.env.check_success()),
            "goals": [bool(self.env.env._eval_predicate(goal)) for goal in self.goals],
            "language": self.env.language_instruction,
            "objects": {name: {"pos": _finite_list(self.data.xpos[body]),
                               "quat": _finite_list(self.data.xquat[body])}
                        for name, body in self.objects},
        }

    def state_frames(self, step):
        stamp = step * CONTROL_PERIOD_NS
        frames = [wire.joints(stamp, list(self.joint_samples()))]
        if step % 2 == 0:
            frames.append(wire.truth(self.truth(step)))
        return frames

    def camera_frames(self, step, depth):
        if step % 4 != 0:
            return []
        stamp = step * CONTROL_PERIOD_NS
        return [wire.image(stamp, camera, *self.render(camera, depth))
                for camera in range(len(wire.CAMERAS))]

    def close(self):
        self.env.close()


def boot(args):
    try:
        bx_dir = args.bx.resolve(strict=True)
    except OSError as exc:
        raise cells.CellError(f"benchmark directory not found: {args.bx}") from exc
    cell = cells.load_cell(args.cells, args.sha256, bx_dir, args.cell)
    urdf_limits = validate_urdf(args.urdf)

    # Import trusted environment packages before putting LIBERO-PRO on sys.path.
    configure_gl()
    import numpy as np
    import yaml
    from robosuite.controllers import controller_factory, load_controller_config

    pro_root = (bx_dir / "LIBERO-PRO").resolve(strict=True)
    config = cells.verify_config(bx_dir, pro_root, yaml)
    os.environ["LIBERO_CONFIG_PATH"] = str(config)
    sys.path.insert(0, str(pro_root))

    import libero.libero as libero
    if Path(libero.__file__).resolve().parent != pro_root / "libero" / "libero":
        raise cells.CellError("Python did not import libero from the pinned LIBERO-PRO checkout")
    from libero.libero.envs import OffScreenRenderEnv

    inits = cells.load_init_states(cell)
    if (not isinstance(inits, np.ndarray) or inits.ndim != 2 or len(inits) != cell.num_inits
            or inits.dtype.kind != "f" or not np.isfinite(inits[cell.init_index]).all()):
        raise cells.CellError("init archive does not match the cell's numeric state catalog")

    env = OffScreenRenderEnv(bddl_file_name=str(cell.bddl), camera_heights=CAMERA_PX,
                             camera_widths=CAMERA_PX, ignore_done=True)
    try:
        env.seed(142 + cell.init_index)
        env.reset()
        env.set_init_state(inits[cell.init_index])
        for camera in SIM_CAMERAS:
            env.env.modify_observable(camera + "_image", "enabled", False)
        for _ in range(10):
            env.step(SETTLE)
        state = np.ascontiguousarray(env.get_sim_state(), dtype=np.float64)
        start_state_sha256 = hashlib.sha256(state.tobytes()).hexdigest()
        if bool(env.check_success()):
            raise cells.CellError(f"{cell.id} is already solved at reset")
        if env.env.control_timestep != CONTROL_PERIOD_S:
            raise cells.CellError("LIBERO-PRO is not running at 20 Hz")

        robot = env.env.robots[0]
        jp_cfg = load_controller_config(default_controller="JOINT_POSITION")
        jp_cfg.update({key: robot.controller_config[key] for key in JP_KEYS})
        jp_cfg.update(kp=150.0, damping_ratio=1.0, output_max=ARM_SCALE, output_min=-ARM_SCALE)
        robot.controller = controller_factory(jp_cfg["type"], jp_cfg)
        robot.controller.update(force=True)
        env.env._action_dim = robot.action_dim
        return World(env, cell, np, start_state_sha256, urdf_limits=urdf_limits)
    except BaseException:
        env.close()
        raise


class Sender(threading.Thread):
    """Send complete steps in order without blocking physics on socket writes."""

    def __init__(self, sock):
        super().__init__(name="libero-sender", daemon=True)
        self.sock = sock
        self.pending = queue.Queue(maxsize=32)
        self.stopped = threading.Event()
        self.error = None

    def send(self, frames):
        if not frames:
            return
        if self.error is not None:
            raise self.error
        try:
            self.pending.put_nowait(frames)
        except queue.Full as exc:
            raise RuntimeError("the node is not reading the simulation frames") from exc

    def run(self):
        while not self.stopped.is_set():
            try:
                frames = self.pending.get(timeout=CONTROL_PERIOD_S)
            except queue.Empty:
                continue
            try:
                for frame in frames:
                    self.sock.sendall(frame)
            except OSError as exc:
                self.error = exc
                return

    def close(self):
        self.stopped.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass  # the node already closed the socket
        self.join()


def run(sock, args):
    world = boot(args)
    try:
        # Render the first snapshot before saying hello: no readiness on failed boot.
        first_state = [wire.hello(JOINTS), *world.state_frames(0)]
        first_cameras = world.camera_frames(0, args.depth)
        sender = Sender(sock)
        sender.start()
        try:
            sender.send(first_state)
            sender.send(first_cameras)
            reader = wire.SetpointReader(len(JOINTS))
            step = 0
            deadline = time.monotonic()
            while True:
                deadline += CONTROL_PERIOD_S
                remaining = deadline - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                else:
                    deadline = time.monotonic()
                while True:
                    try:
                        data = sock.recv(65536, socket.MSG_DONTWAIT)
                    except BlockingIOError:
                        break
                    if not data:
                        return
                    for entries in reader.feed(data):
                        world.setpoints(entries)
                world.step()
                step += 1
                # Push joint feedback immediately before camera renders so driver
                # freshness never waits on offscreen OpenGL or PNG encoding.
                sender.send(world.state_frames(step))
                sender.send(world.camera_frames(step, args.depth))
        finally:
            sender.close()
    finally:
        world.close()


def main(argv=None):
    args = parse_args(argv)
    sock = socket.fromfd(take_protocol_fd(), socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SOCKET_SNDBUF)
    except OSError:
        pass
    try:
        run(sock, args)
    except (cells.CellError, wire.ProtocolError) as exc:
        print(f"libero_world worker: {exc}", file=sys.stderr, flush=True)
        return 2
    except BrokenPipeError:
        return 0
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
