"""Tests for world.py. The URDF joint list needs no MuJoCo; the headless run
needs `mujoco` and the fetched assets, and is skipped without them.

Run from the workspace root:
    sim/.venv/bin/python -B -I -m unittest discover -s nodes/mujoco_world/worker -v
"""

import json
import os
import socket
import struct
import subprocess
import sys
import tempfile
import unittest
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


def read_frame(sock):
    """One worker frame as (kind, body)."""
    head = sock.recv(5, socket.MSG_WAITALL)
    length, kind = struct.unpack("<IB", head)
    return chr(kind), sock.recv(length - 1, socket.MSG_WAITALL) if length > 1 else b""


@unittest.skipIf(mujoco is None, "mujoco is not installed (uv sync --project sim)")
@unittest.skipUnless((WORKSPACE / "body/robot.urdf").is_file(), "the assets are not fetched (tools/fetch_assets.py)")
class HeadlessRun(unittest.TestCase):
    def test_frames_keep_their_sim_time_cadence_and_a_setpoint_moves_the_joint(self):
        ours, theirs = socket.socketpair()
        ours.settimeout(30)
        proc = subprocess.Popen(
            [sys.executable, "-B", "-I", "nodes/mujoco_world/worker/world.py", "--scene", "scene/kitchen.xml",
             "--urdf", "body/robot.urdf", "--front-camera", "front", "--wrist-camera", "wrist_cam", "--headless"],
            stdin=theirs, stdout=theirs, cwd=WORKSPACE)
        theirs.close()
        try:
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
                    self.assertEqual(body[9:17], b"\x89PNG\r\n\x1a\n")
                    images[body[8]].append(struct.unpack_from("<Q", body)[0])
        finally:
            ours.close()
            proc.wait(10)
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
        self.assertEqual(proc.returncode, 0)


if __name__ == "__main__":
    unittest.main()
