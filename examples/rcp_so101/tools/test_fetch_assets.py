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

    def test_a_path_escaping_assets_is_refused(self):
        for dest, path in [("..", "LICENSE"), ("so_arm100", "../../LICENSE"), ("/tmp", "LICENSE")]:
            self.assertEqual(self.run_with({path: LICENSE_SHA}, dest=dest), 1, (dest, path))
            self.assertFalse((self.root / "LICENSE").exists())
            self.assertFalse((self.root / "assets/LICENSE").exists())


if __name__ == "__main__":
    unittest.main()
