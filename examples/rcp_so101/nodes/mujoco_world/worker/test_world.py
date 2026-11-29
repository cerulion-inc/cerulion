"""Oracle tests for the parts of world.py that need no MuJoCo: the URDF joint
list and the sender's queue rules.

Run from the workspace root:
    sim/.venv/bin/python -I -m unittest discover -s nodes/mujoco_world/worker -v
"""

import os
import socket
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import world  # noqa: E402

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


def read_exactly(sock, n):
    out = b""
    while len(out) < n:
        chunk = sock.recv(n - len(out))
        if not chunk:
            break
        out += chunk
    return out


class SenderQueue(unittest.TestCase):
    def setUp(self):
        self.ours, self.theirs = socket.socketpair()
        self.ours.settimeout(5)

    def tearDown(self):
        self.ours.close()
        self.theirs.close()

    def test_frames_arrive_in_order_with_the_last_frame_after_them(self):
        s = world.Sender(self.theirs)
        s.put(b"one")
        s.put(b"two", droppable=False)
        s.start()
        s.close(5.0, last=b"bye")
        self.assertEqual(read_exactly(self.ours, 9), b"onetwobye")
        self.assertEqual(s.dropped, 0)

    def test_a_droppable_frame_over_the_byte_cap_is_dropped_and_counted(self):
        s = world.Sender(self.theirs)  # not started: the queue only fills
        s.put(b"x" * world.MAX_QUEUED_BYTES)
        s.put(b"y")
        self.assertEqual(s.dropped, 1)
        s.put(b"z", droppable=False)
        self.assertEqual(s.dropped, 1)

    def test_a_frame_put_after_close_is_dropped_and_counted(self):
        s = world.Sender(self.theirs)
        s.start()
        s.close(5.0)
        s.put(b"late")
        self.assertEqual(s.dropped, 1)
        self.theirs.close()
        self.assertEqual(read_exactly(self.ours, 4), b"")


if __name__ == "__main__":
    unittest.main()
