"""Tests for fetch_assets.py. A temporary folder stands in for the upstream
repository (file:// URLs) and another for the workspace. The digests are the
sha256 of the literal file bodies below.

Run from the workspace root:
    python3 -B -I -m unittest discover -s tools -v
"""

import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fetch_assets  # noqa: E402

LICENSE = b"license\n"
LICENSE_SHA = "c0c56958ef8be5c1979366896b7e0c7206949a5aa2b23f51429c7f56b10990d3"
URDF = b"<robot/>\n"
URDF_SHA = "707bb0a081fb932f22515727ba1bdd5f460d5b91a2085116f5588ea0f848c353"
URDF_PATH = "Simulation/SO101/so101_new_calib.urdf"
MESH_URDF = (b'<robot><link name="base"><visual><geometry><mesh filename="assets/base.stl"/></geometry></visual>'
             b'<collision><geometry><mesh filename="assets/base.stl"/></geometry></collision></link></robot>\n')
MESH_URDF_SHA = "d2ffd1adf1aeadf109505281208e9ac8b6e0b1a70c4a1eab0b6b580e8c131413"
ESCAPE_URDF = b'<robot><link name="base"><visual><geometry><mesh filename="../../../escape.stl"/></geometry></visual></link></robot>\n'
ESCAPE_URDF_SHA = "e901abe5526225130a2f62829a703e0dd214490d931015680a0045241d9b805f"
MESH = b"solid base\n"
MESH_SHA = "612cc6097919c3cc9a0662934254bd0db5ca7e9347b36a727edc225ef06e9d7f"
MESH_PATH = "Simulation/SO101/assets/base.stl"


_UNSET = object()


class Fetch(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.upstream = Path(tmp.name, "upstream")
        self.root = Path(tmp.name, "workspace")
        (self.upstream / "Simulation/SO101").mkdir(parents=True)
        (self.upstream / "LICENSE").write_bytes(LICENSE)
        (self.upstream / URDF_PATH).write_bytes(URDF)
        self.root.mkdir()

    def run_with(self, files, dest="so_arm100", urdf=_UNSET):
        lock = {"sources": [{"url": self.upstream.as_uri() + "/{path}", "dest": dest, "files": files}]}
        if urdf is _UNSET:
            lock["urdf"] = f"{dest}/{URDF_PATH}"
        elif urdf is not None:
            lock["urdf"] = urdf
        (self.root / "assets.lock").write_text(json.dumps(lock))
        with redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            return fetch_assets.main(self.root)

    def test_matching_files_land_under_assets_and_the_urdf_is_copied(self):
        self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 0)
        self.assertEqual((self.root / "assets/so_arm100/LICENSE").read_bytes(), LICENSE)
        self.assertEqual((self.root / "assets/so_arm100" / URDF_PATH).read_bytes(), URDF)
        self.assertEqual((self.root / "body/robot.urdf").read_bytes(), URDF)
        # A second run keeps the files and still passes.
        self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 0)

    def test_a_digest_mismatch_deletes_the_file_and_exits_1(self):
        stale = self.root / "assets/so_arm100/LICENSE"
        stale.parent.mkdir(parents=True)
        stale.write_bytes(b"stale\n")
        self.assertEqual(self.run_with({"LICENSE": URDF_SHA, URDF_PATH: URDF_SHA}), 1)
        self.assertFalse(stale.exists())
        self.assertFalse((self.root / "body/robot.urdf").exists())

    def test_each_mesh_the_urdf_names_is_copied_beside_body_robot_urdf(self):
        (self.upstream / URDF_PATH).write_bytes(MESH_URDF)
        (self.upstream / MESH_PATH).parent.mkdir()
        (self.upstream / MESH_PATH).write_bytes(MESH)
        self.assertEqual(self.run_with({URDF_PATH: MESH_URDF_SHA, MESH_PATH: MESH_SHA}), 0)
        self.assertEqual((self.root / "body/robot.urdf").read_bytes(), MESH_URDF)
        self.assertEqual((self.root / "body/assets/base.stl").read_bytes(), MESH)
        self.assertEqual(sorted(p.name for p in (self.root / "body").rglob("*")), ["assets", "base.stl", "robot.urdf"])

    def test_a_mesh_the_lock_does_not_pin_is_refused_and_nothing_is_copied(self):
        (self.upstream / URDF_PATH).write_bytes(MESH_URDF)
        # An unverified file where the mesh would be fetched is never copied.
        stray = self.root / "assets/so_arm100" / MESH_PATH
        stray.parent.mkdir(parents=True)
        stray.write_bytes(MESH)
        self.assertEqual(self.run_with({URDF_PATH: MESH_URDF_SHA}), 1)
        self.assertFalse((self.root / "body").exists())

    def test_a_mesh_path_leaving_the_urdf_folder_is_refused(self):
        (self.upstream / URDF_PATH).write_bytes(ESCAPE_URDF)
        self.assertEqual(self.run_with({URDF_PATH: ESCAPE_URDF_SHA}), 1)
        self.assertFalse((self.root / "body").exists())

    def test_dot_relative_mesh_path_normalizes_and_installs_pinned_mesh(self):
        import hashlib
        (self.upstream / MESH_PATH).parent.mkdir()
        (self.upstream / MESH_PATH).write_bytes(MESH)
        for rel in ("./assets/base.stl", "assets/./base.stl"):
            urdf_bytes = MESH_URDF.replace(b'assets/base.stl', rel.encode("ascii"))
            urdf_sha = hashlib.sha256(urdf_bytes).hexdigest()
            (self.upstream / URDF_PATH).write_bytes(urdf_bytes)
            with self.subTest(rel=rel):
                self.assertEqual(self.run_with({URDF_PATH: urdf_sha, MESH_PATH: MESH_SHA}), 0)
                self.assertEqual((self.root / "body/robot.urdf").read_bytes(), urdf_bytes)
                self.assertEqual((self.root / "body/assets/base.stl").read_bytes(), MESH)
        for bad in (".", "./.", "/assets/base.stl", "assets//base.stl", r"assets\base.stl"):
            urdf_bytes = MESH_URDF.replace(b'assets/base.stl', bad.encode("ascii"))
            urdf_sha = hashlib.sha256(urdf_bytes).hexdigest()
            (self.upstream / URDF_PATH).write_bytes(urdf_bytes)
            with self.subTest(bad=bad):
                self.assertEqual(self.run_with({URDF_PATH: urdf_sha, MESH_PATH: MESH_SHA}), 1)

    def test_a_path_escaping_assets_is_refused(self):
        for dest, path in [("..", "LICENSE"), ("so_arm100", "../../LICENSE"), ("/tmp", "LICENSE")]:
            self.assertEqual(self.run_with({path: LICENSE_SHA}, dest=dest), 1, (dest, path))
            self.assertFalse((self.root / "LICENSE").exists())
            self.assertFalse((self.root / "assets/LICENSE").exists())

    def test_missing_unpinned_or_escaping_urdf_field_is_refused(self):
        files = {"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}
        for urdf in [
            None,
            "",
            123,
            "../body/robot.urdf",
            "/tmp/robot.urdf",
            "so_arm100/missing.urdf",
            "so_arm100//Simulation/SO101/so101_new_calib.urdf",
            "so_arm100/./Simulation/SO101/so101_new_calib.urdf",
            "so_arm100/Simulation/SO101/so101_new_calib.urdf/",
            r"so_arm100\Simulation/SO101/so101_new_calib.urdf",
        ]:
            self.assertEqual(self.run_with(files, urdf=urdf), 1, repr(urdf))
            self.assertFalse((self.root / "body/robot.urdf").exists())
            self.assertFalse((self.root / "assets").exists())

    def test_non_so101_urdf_and_uppercase_hex_digest_succeed(self):
        other = "description/panda.urdf"
        (self.upstream / other).parent.mkdir(parents=True)
        (self.upstream / other).write_bytes(URDF)
        self.assertEqual(
            self.run_with({other: URDF_SHA.upper()}, dest="vendor/franka", urdf=f"vendor/franka/{other}"),
            0,
        )
        self.assertEqual((self.root / "assets/vendor/franka" / other).read_bytes(), URDF)
        self.assertEqual((self.root / "body/robot.urdf").read_bytes(), URDF)

    def test_duplicate_keys_duplicate_resolved_paths_and_malformed_locks_are_refused(self):
        raw_dup = (
            f'{{"urdf":"so_arm100/{URDF_PATH}","sources":[{{"url":"{self.upstream.as_uri()}/{{path}}",'
            f'"dest":"so_arm100","files":{{"{URDF_PATH}":"{URDF_SHA}","{URDF_PATH}":"{LICENSE_SHA}"}}}}]}}'
        )
        split_dup = json.dumps({
            "urdf": "a/b/c.urdf",
            "sources": [
                {"url": self.upstream.as_uri() + "/{path}", "dest": "a", "files": {"b/c.urdf": URDF_SHA}},
                {"url": self.upstream.as_uri() + "/{path}", "dest": "a/b", "files": {"c.urdf": URDF_SHA}},
            ],
        })
        malformed = [
            raw_dup,
            split_dup,
            json.dumps({"urdf": "so_arm100/" + URDF_PATH, "sources": None}),
            json.dumps({"urdf": "so_arm100/" + URDF_PATH, "sources": [1]}),
            json.dumps({"urdf": "so_arm100/" + URDF_PATH, "sources": [{"url": "x", "dest": "a", "files": []}]}),
            json.dumps({"urdf": "so_arm100/" + URDF_PATH, "sources": [{"url": 5, "dest": "a", "files": {URDF_PATH: URDF_SHA}}]}),
            json.dumps({"urdf": "so_arm100/" + URDF_PATH, "sources": [{"url": "x", "dest": "so_arm100", "files": {URDF_PATH: "short"}}]}),
            json.dumps({"urdf": "so_arm100/" + URDF_PATH, "sources": [{"url": "x", "dest": "so_arm100", "files": {URDF_PATH: 123}}]}),
        ]
        for payload in malformed:
            (self.root / "assets.lock").write_text(payload)
            with redirect_stdout(StringIO()), redirect_stderr(StringIO()):
                self.assertEqual(fetch_assets.main(self.root), 1, payload)
            self.assertFalse((self.root / "assets").exists())
            self.assertFalse((self.root / "body").exists())

    def test_symlinks_in_parent_or_final_component_cannot_redirect_writes(self):
        outside = self.upstream / "outside_dir"
        outside.mkdir()
        outside_file = outside / "secret"
        outside_file.write_bytes(b"untouched\n")
        # Parent symlink on assets/
        (self.root / "assets").symlink_to(outside, target_is_directory=True)
        self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 1)
        self.assertFalse((outside / "so_arm100").exists())
        (self.root / "assets").unlink()
        # Final-component symlink on assets/so_arm100/LICENSE
        target = self.root / "assets/so_arm100/LICENSE"
        target.parent.mkdir(parents=True)
        target.symlink_to(outside_file)
        self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 1)
        self.assertEqual(outside_file.read_bytes(), b"untouched\n")
        target.unlink()
        # Final-component symlink on body/robot.urdf
        (self.root / "body").mkdir()
        (self.root / "body/robot.urdf").symlink_to(outside_file)
        self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 1)
        self.assertEqual(outside_file.read_bytes(), b"untouched\n")

    def test_mesh_colliding_with_robot_urdf_is_refused(self):
        collide = b'<robot><link name="b"><visual><geometry><mesh filename="robot.urdf"/></geometry></visual></link></robot>\n'
        collide_sha = "38a4baa3e88f4739080fff83e232fdea8cdbdb54fcaa6cb536a2d3bfa826c162"
        mesh_sha = "d30ca7a7a32bf5772dc5eb2a2e7bd35737eff795ad74f2479b359716b59abdfa"
        mesh_rel = "Simulation/SO101/robot.urdf"
        (self.upstream / URDF_PATH).write_bytes(collide)
        (self.upstream / mesh_rel).write_bytes(b"mesh")
        self.assertEqual(self.run_with({URDF_PATH: collide_sha, mesh_rel: mesh_sha}), 1)
        self.assertFalse((self.root / "body/robot.urdf").exists())


if __name__ == "__main__":
    unittest.main()
