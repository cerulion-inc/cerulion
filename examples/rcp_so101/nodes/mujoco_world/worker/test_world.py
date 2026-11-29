"""Tests for world.py. The URDF joint list, the OpenGL backend choice and the
frame reader need no MuJoCo; the headless run and camera ray checks need
`mujoco` and the fetched assets, and are skipped without them.

Run from the workspace root:
    sim/.venv/bin/python -B -I -m unittest discover -s nodes/mujoco_world/worker -v
"""

from contextlib import contextmanager
import json
import math
import os
import socket
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world  # noqa: E402

WORKSPACE = Path(__file__).resolve().parents[3]
try:
    import mujoco
except ImportError:
    mujoco = None

URDF = """<?xml version="1.0"?>
<robot name="probe">
  <link name="base"/><link name="a"/><link name="b"/><link name="c"/><link name="d"/>
  <joint name="mount" type="fixed"><parent link="base"/><child link="a"/></joint>
  <joint name="pan" type="revolute"><parent link="a"/><child link="b"/></joint>
  <joint name="spin" type="continuous"><parent link="b"/><child link="c"/></joint>
  <joint name="slide" type="prismatic"><parent link="c"/><child link="d"/></joint>
  <transmission name="pan_trans">
    <joint name="pan"><hardwareInterface>PositionJointInterface</hardwareInterface></joint>
  </transmission>
</robot>
"""


class UrdfJoints(unittest.TestCase):
    def test_every_moving_robot_joint_once_and_no_transmission_joint(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "robot.urdf")
            with open(path, "w") as f:
                f.write(URDF)
            self.assertEqual(world.urdf_moving_joints(path), ["pan", "spin", "slide"])


class GlBackend(unittest.TestCase):
    def test_only_a_headless_linux_run_without_a_display_or_a_choice_gets_egl(self):
        # (headless, system, environment, MUJOCO_GL to set)
        cases = [
            (True, "Linux", {}, "egl"),
            (True, "Linux", {"MUJOCO_GL": " ", "DISPLAY": ""}, "egl"),
            (True, "Linux", {"MUJOCO_GL": "osmesa"}, None),
            (True, "Linux", {"MUJOCO_GL": "glfw"}, None),
            (True, "Linux", {"DISPLAY": ":0"}, None),
            (True, "Linux", {"WAYLAND_DISPLAY": "wayland-0"}, None),
            (False, "Linux", {}, None),
            (True, "Darwin", {}, None),
            (True, "Windows", {}, None),
        ]
        for headless, system, environ, want in cases:
            self.assertEqual(world.gl_backend(headless, system, environ), want, (headless, system, environ))


def read_exactly(sock, n):
    """`n` bytes from `sock`, however the stream splits them."""
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise AssertionError(f"the worker closed the socket after {len(buf)} of {n} bytes")
        buf += chunk
    return bytes(buf)


def read_frame(sock):
    """One worker frame as (kind, body)."""
    length, kind = struct.unpack("<IB", read_exactly(sock, 5))
    return chr(kind), read_exactly(sock, length - 1)


def camera_pair(body):
    stamp, camera, rgb_len = struct.unpack_from("<QBI", body)
    split = 13 + rgb_len
    return stamp, camera, body[13:split], body[split:]


class Trickle:
    """A socket that returns its bytes one at a time, then end of input."""

    def __init__(self, data):
        self._data = data

    def recv(self, n):
        chunk, self._data = self._data[:1], self._data[1:]
        return chunk


class ReadFrame(unittest.TestCase):
    def test_a_frame_split_into_single_bytes_reads_whole(self):
        sock = Trickle(b"\x03\x00\x00\x00Tab" + b"\x01\x00\x00\x00B")
        self.assertEqual(read_frame(sock), ("T", b"ab"))
        self.assertEqual(read_frame(sock), ("B", b""))

    def test_an_early_close_fails_with_the_byte_count(self):
        for data, message in [(b"\x03\x00", "after 2 of 5 bytes"), (b"\x03\x00\x00\x00Ta", "after 1 of 2 bytes")]:
            with self.assertRaisesRegex(AssertionError, message):
                read_frame(Trickle(data))


@unittest.skipIf(mujoco is None, "mujoco is not installed (uv sync --project sim)")
class DepthValues(unittest.TestCase):
    def test_depth_rounds_to_nearest_mm_and_zeros_invalid_samples(self):
        import numpy as np

        depths = np.array(
            [[0.0006, 0.1234, 0.1236, 65.535, 65.536],
             [0.0, -0.1, float("nan"), float("inf"), 70.0]],
            dtype=np.float32,
        )
        png = world.depth_png(depths, 70.0)
        idat_len = int.from_bytes(png[33:37], "big")
        self.assertEqual(png[37:41], b"IDAT")
        self.assertEqual(
            zlib.decompress(png[41:41 + idat_len]),
            b"\x00\x00\x01\x00\x7b\x00\x7c\xff\xff\x00\x00" + b"\x00" * 11,
        )


@unittest.skipIf(mujoco is None, "mujoco is not installed (uv sync --project sim)")
@unittest.skipUnless((WORKSPACE / "body/robot.urdf").is_file(), "the assets are not fetched (tools/fetch_assets.py)")
class HeadlessRun(unittest.TestCase):
    @contextmanager
    def worker_socket(self):
        ours, theirs = socket.socketpair()
        with ours, theirs:
            ours.settimeout(30)
            proc = subprocess.Popen(
                [sys.executable, "-B", "-I", "nodes/mujoco_world/worker/world.py", "--scene", "scene/kitchen.xml",
                 "--urdf", "body/robot.urdf", "--front-camera", "front", "--wrist-camera", "wrist_cam", "--headless"],
                stdin=theirs, stdout=theirs, cwd=WORKSPACE)
            theirs.close()
            try:
                yield ours
            finally:
                ours.close()
                try:
                    proc.wait(10)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    raise
            self.assertEqual(proc.returncode, 0)

    def test_frames_keep_their_sim_time_cadence_and_a_setpoint_moves_the_joint(self):
        with self.worker_socket() as ours:
            kind, body = read_frame(ours)
            self.assertEqual(kind, "H")
            names, at = [], 3
            for _ in range(body[2]):
                names.append(body[at + 1:at + 1 + body[at]].decode())
                at += 1 + body[at]
            self.assertEqual(names, ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll",
                                     "gripper"])
            # shoulder_pan (hello index 0) to 0.5 rad.
            ours.sendall(b"\x0b\x00\x00\x00S\x01\x00" + struct.pack("<d", 0.5))
            joints, truths, images, pan = [], [], {0: [], 1: []}, []
            while not joints or joints[-1] < 2_000_000_000:
                kind, body = read_frame(ours)
                if kind == "J":
                    joints.append(struct.unpack_from("<Q", body)[0])
                    pan.append(struct.unpack_from("<d", body, 9)[0])
                elif kind == "T":
                    truth = json.loads(body)
                    self.assertEqual(sorted(truth["objects"]), ["mug", "plate", "spice_jar"])
                    truths.append(truth["sim_time_ns"])
                elif kind == "I":
                    stamp, slot, rgb, depth = camera_pair(body)
                    # Signature and IHDR: 640 x 480, 8-bit RGB and 16-bit greyscale.
                    header = b"\x89PNG\r\n\x1a\n\x00\x00\x00\x0dIHDR\x00\x00\x02\x80\x00\x00\x01\xe0"
                    self.assertEqual(rgb[:29], header + b"\x08\x02\x00\x00\x00")
                    self.assertEqual(depth[:29], header + b"\x10\x00\x00\x00\x00")
                    images[slot].append(stamp)
        ms = 1_000_000
        self.assertEqual(joints, [10 * ms * k for k in range(len(joints))])
        self.assertEqual(truths, [100 * ms * k for k in range(len(truths))])
        self.assertGreaterEqual(len(truths), 20)
        for slot in (0, 1):
            # Every 200 ms from the first step; the last render may still be in flight.
            self.assertEqual(images[slot], [200 * ms * k for k in range(len(images[slot]))], slot)
            self.assertGreaterEqual(len(images[slot]), 9, slot)
        self.assertAlmostEqual(pan[0], 0.0, places=3)
        self.assertAlmostEqual(pan[-1], 0.5, delta=0.02)

    def first_camera_pairs(self):
        pairs = {}
        with self.worker_socket() as ours:
            self.assertEqual(read_frame(ours)[0], "H")
            for _ in range(220):
                kind, body = read_frame(ours)
                if kind == "I":
                    stamp, slot, rgb, depth = camera_pair(body)
                    self.assertEqual(stamp, 0)
                    self.assertNotIn(slot, pairs)
                    pairs[slot] = (rgb, depth)
                    if len(pairs) == 2:
                        break
        self.assertEqual(set(pairs), {0, 1})
        return pairs

    def test_first_depth_frames_match_rays_at_pixel_centres_and_repeat_byte_for_byte(self):
        import numpy as np

        pairs = self.first_camera_pairs()
        model = mujoco.MjModel.from_xml_path(str(WORKSPACE / "scene/kitchen.xml"))
        data = mujoco.MjData(model)
        mujoco.mj_resetDataKeyframe(model, data, model.key("home").id)
        mujoco.mj_forward(model, data)
        near = model.vis.map.znear * model.stat.extent
        far = model.vis.map.zfar * model.stat.extent
        groups = mujoco.MjvOption().geomgroup
        # At home: (slot, column, row, visible geom, z-depth in mm).
        vectors = (
            (0, 393, 232, "jar_cap", 950),
            (0, 500, 240, "table_top", 1087),
            (0, 320, 300, "plate_rim", 887),
            (1, 319, 0, "jar_cap", 104),
            (1, 0, 100, "table_top", 246),
            (1, 0, 479, None, 0),
        )
        for slot, name in enumerate(("front", "wrist_cam")):
            camera = model.camera(name).id
            rotation = data.cam_xmat[camera].reshape(3, 3)
            focal_px = 240 / math.tan(math.radians(model.cam_fovy[camera]) / 2)
            png = pairs[slot][1]
            idat_len = int.from_bytes(png[33:37], "big")
            self.assertEqual(png[37:41], b"IDAT")
            raster = zlib.decompress(png[41:41 + idat_len])
            stride = 1 + 640 * 2
            self.assertEqual(len(raster), stride * 480)
            self.assertEqual(raster[::stride], b"\x00" * 480)
            for sample_slot, x, y, geom, expected_mm in vectors:
                if sample_slot != slot:
                    continue
                with self.subTest(camera=name, x=x, y=y):
                    local = np.array([(x + 0.5 - 320) / focal_px, (240 - y - 0.5) / focal_px, -1.0])
                    ray = rotation @ (local / np.linalg.norm(local))
                    cos_to_axis = ray @ -rotation[:, 2]
                    # Start on the near plane to ignore clipped geometry such as the wrist lens.
                    origin = data.cam_xpos[camera] + ray * (near / cos_to_axis)
                    hit = np.empty(1, dtype=np.int32)
                    distance = mujoco.mj_ray(model, data, origin, ray, groups, True, -1, hit)
                    z = near + distance * cos_to_axis
                    visible = distance >= 0 and z < far
                    self.assertEqual(model.geom(int(hit[0])).name if visible else None, geom)
                    self.assertEqual(round(z * 1000) if visible else 0, expected_mm)
                    (pixel,) = struct.unpack_from(">H", raster, y * stride + 1 + x * 2)
                    self.assertEqual(pixel, expected_mm)
        self.assertEqual(self.first_camera_pairs(), pairs)


if __name__ == "__main__":
    unittest.main()
