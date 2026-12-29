"""Tests for fetch_assets.py. A temporary folder stands in for the upstream
repository (file:// URLs) and another for the workspace. The digests are the
sha256 of the literal file bodies below.

Run from the workspace root:
    python3 -B -I -m unittest discover -s tools -v
"""

import http.client
import json
import os
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path
from unittest import mock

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

    def run_with(self, files, dest="so_arm100"):
        lock = {"sources": [{"url": self.upstream.as_uri() + "/{path}", "dest": dest, "files": files}]}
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

    def test_a_path_escaping_assets_is_refused(self):
        # The absolute destination is a sibling of the workspace, so a write
        # there is visible to this test.
        outside = self.root.parent / "escaped"
        for dest, path in [("..", "LICENSE"), ("so_arm100", "../../LICENSE"), (str(outside), "LICENSE")]:
            self.assertEqual(self.run_with({path: LICENSE_SHA}, dest=dest), 1, (dest, path))
            self.assertFalse((self.root / "LICENSE").exists())
            self.assertFalse((self.root / "assets/LICENSE").exists())
            self.assertFalse((outside / "LICENSE").exists())

    def test_a_stale_file_is_removed_when_its_replacement_cannot_be_fetched(self):
        stale = self.root / "assets/so_arm100/LICENSE"
        stale.parent.mkdir(parents=True)
        stale.write_bytes(b"stale\n")
        (self.upstream / "LICENSE").unlink()
        self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 1)
        self.assertFalse(stale.exists())
        self.assertFalse((self.root / "body/robot.urdf").exists())

    def test_a_stale_file_is_removed_when_opening_or_reading_raises_another_error(self):
        stale = self.root / "assets/so_arm100/LICENSE"
        stale.parent.mkdir(parents=True)
        for error in [http.client.IncompleteRead(b"part"), ValueError("invalid URL")]:
            for phase in ["open", "read"]:
                with self.subTest(error=type(error).__name__, phase=phase):
                    stale.write_bytes(b"stale\n")
                    response = mock.MagicMock()
                    response.__enter__.return_value = response
                    response.read.side_effect = error
                    kwargs = {"side_effect": error} if phase == "open" else {"return_value": response}
                    with mock.patch.object(fetch_assets.urllib.request, "urlopen", **kwargs):
                        if isinstance(error, ValueError):
                            self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 1)
                        else:
                            with self.assertRaises(type(error)):
                                self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA})
                    self.assertFalse(stale.exists())

    def test_a_symlinked_assets_folder_is_refused_and_the_outside_file_is_unchanged(self):
        outside = self.root.parent / "outside_assets"
        (outside / "so_arm100").mkdir(parents=True)
        victim = outside / "so_arm100/LICENSE"
        (self.root / "assets").symlink_to(outside, target_is_directory=True)
        # A successful download would overwrite it; a failed one or a digest
        # mismatch would delete it.
        for upstream in [LICENSE, b"wrong digest\n", None]:
            with self.subTest(upstream=upstream):
                victim.write_bytes(b"keep\n")
                source = self.upstream / "LICENSE"
                source.unlink(missing_ok=True)
                if upstream is not None:
                    source.write_bytes(upstream)
                status = self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA})
                self.assertTrue(victim.exists())
                self.assertEqual(victim.read_bytes(), b"keep\n")
                self.assertEqual(status, 1)

    def test_a_symlinked_body_destination_is_refused_and_its_target_is_unchanged(self):
        outside = self.root.parent / "outside.urdf"
        outside.write_bytes(b"keep\n")
        (self.root / "body").mkdir()
        (self.root / "body/robot.urdf").symlink_to(outside)
        self.assertEqual(self.run_with({URDF_PATH: URDF_SHA}), 1)
        self.assertEqual(outside.read_bytes(), b"keep\n")
        self.assertTrue((self.root / "body/robot.urdf").is_symlink())

    def test_a_symlinked_body_directory_is_refused_and_nothing_lands_outside(self):
        outside = self.root.parent / "outside_body"
        outside.mkdir()
        (self.root / "body").symlink_to(outside, target_is_directory=True)
        self.assertEqual(self.run_with({URDF_PATH: URDF_SHA}), 1)
        self.assertEqual(list(outside.iterdir()), [])


if __name__ == "__main__":
    unittest.main()
