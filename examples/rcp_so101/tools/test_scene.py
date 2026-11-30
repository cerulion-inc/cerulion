"""Checks that the committed scene, assets.lock and the fetched model agree.

The first test needs only the standard library. The others load the scene and
the installed URDF with MuJoCo and are skipped without `mujoco` or the fetched
assets.

Run from the workspace root:
    sim/.venv/bin/python -B -I -m unittest discover -s tools -v
"""

import json
import posixpath
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path, PurePosixPath

WORKSPACE = Path(__file__).resolve().parent.parent
SCENE = WORKSPACE / "scene/kitchen.xml"
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
try:
    import mujoco
except ImportError:
    mujoco = None


def pinned_paths():
    lock = json.loads((WORKSPACE / "assets.lock").read_text(encoding="utf-8"))
    return {PurePosixPath("assets", s["dest"], p) for s in lock["sources"] for p in s["files"]}


def from_scene(path):
    """A path the scene names, relative to the workspace root."""
    return PurePosixPath(posixpath.normpath(posixpath.join("scene", path)))


class SceneAndLock(unittest.TestCase):
    def test_the_scene_includes_pinned_files_and_declares_the_front_camera(self):
        root = ET.parse(SCENE).getroot()
        pinned = pinned_paths()
        self.assertEqual([from_scene(i.get("file")) for i in root.iter("include")],
                         [PurePosixPath("assets/mujoco_menagerie/robotstudio_so101/so101.xml")])
        self.assertTrue(pinned >= {PurePosixPath("assets/mujoco_menagerie/robotstudio_so101/so101.xml"),
                                   PurePosixPath("assets/so_arm100/Simulation/SO101/so101_new_calib.urdf")})
        meshdir = from_scene(root.find("compiler").get("meshdir"))
        self.assertTrue(any(p.parent == meshdir for p in pinned), meshdir)
        self.assertEqual([c.get("name") for c in root.iter("camera")], ["front"])


@unittest.skipIf(mujoco is None, "mujoco is not installed (uv sync --project sim)")
@unittest.skipUnless((WORKSPACE / "body/robot.urdf").is_file(), "the assets are not fetched (tools/fetch_assets.py)")
class SceneLoad(unittest.TestCase):
    def test_the_scene_loads_with_the_urdf_joints_both_cameras_and_three_objects(self):
        m = mujoco.MjModel.from_xml_path(str(SCENE))
        self.assertEqual([m.joint(m.actuator_trnid[a, 0]).name for a in range(m.nu)], JOINTS)
        urdf = ET.parse(WORKSPACE / "body/robot.urdf").getroot()
        # The URDF lists its joints from the gripper down; the set is what must agree.
        self.assertEqual(sorted(j.get("name") for j in urdf.findall("joint") if j.get("type") != "fixed"),
                         sorted(JOINTS))
        self.assertEqual(sorted(m.camera(i).name for i in range(m.ncam)), ["front", "wrist_cam"])
        free = int(mujoco.mjtJoint.mjJNT_FREE)
        self.assertEqual(sorted(m.body(b).name for b in range(m.nbody)
                                if m.body_jntnum[b] and m.jnt_type[m.body_jntadr[b]] == free),
                         ["mug", "plate", "spice_jar"])
        self.assertGreaterEqual(mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_KEY, "home"), 0)

    def test_no_slip_keeps_the_included_models_solver_options(self):
        opt = mujoco.MjModel.from_xml_path(str(SCENE)).opt
        self.assertEqual(opt.noslip_iterations, 1)
        self.assertEqual(opt.integrator, mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
        self.assertEqual(opt.cone, mujoco.mjtCone.mjCONE_ELLIPTIC)
        self.assertEqual(opt.iterations, 10)
        self.assertEqual(opt.impratio, 10.0)
        self.assertEqual(opt.timestep, 0.005)

    def test_the_installed_urdf_loads_with_every_pinned_mesh_beside_it(self):
        m = mujoco.MjModel.from_xml_path(str(WORKSPACE / "body/robot.urdf"))
        self.assertEqual([m.joint(j).name for j in range(m.njnt)], JOINTS)
        mesh_dir = PurePosixPath("assets/so_arm100/Simulation/SO101/assets")
        self.assertEqual(sorted(m.mesh(i).name for i in range(m.nmesh)),
                         sorted(p.stem for p in pinned_paths() if p.parent == mesh_dir))


if __name__ == "__main__":
    unittest.main()
