"""Test the asset fetcher with local file URLs and fixed SHA-256 oracles."""

import hashlib
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fetch_assets  # noqa: E402

URDF = "robots/panda_description/urdf/panda.urdf"
MESH = "robots/panda_description/meshes/collision/base.stl"
URDF_BYTES = (b'<robot><link name="base"><collision><geometry><mesh '
              b'filename="package://example-robot-data/robots/panda_description/meshes/collision/base.stl"/>'
              b'</geometry></collision></link></robot>\n')
URDF_SHA = hashlib.sha256(URDF_BYTES).hexdigest()
MESH_BYTES = b"solid base\n"
MESH_SHA = "612cc6097919c3cc9a0662934254bd0db5ca7e9347b36a727edc225ef06e9d7f"
ESCAPE_BYTES = URDF_BYTES.replace(b"meshes/collision/", b"meshes/../../")
ESCAPE_SHA = hashlib.sha256(ESCAPE_BYTES).hexdigest()


class FetchRobot(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.upstream = Path(tmp.name, "upstream")
        self.root = Path(tmp.name, "workspace").resolve()
        self.root.mkdir()
        for path, data in ((URDF, URDF_BYTES), (MESH, MESH_BYTES)):
            target = self.upstream / path
            target.parent.mkdir(parents=True)
            target.write_bytes(data)

    def run_with(self, files, dest="example_robot_data", urdf="example_robot_data/" + URDF):
        lock = {"urdf": urdf, "sources": [
            {"url": self.upstream.as_uri() + "/{path}", "dest": dest, "files": files},
        ]}
        (self.root / "assets.lock").write_text(json.dumps(lock), encoding="utf-8")
        stderr = StringIO()
        with redirect_stdout(StringIO()), redirect_stderr(stderr):
            status = fetch_assets.main(self.root, [])
        return status, stderr.getvalue()

    def test_copies_pinned_urdf_and_mesh_and_reuses_cache_offline(self):
        pins = {URDF: URDF_SHA, MESH: MESH_SHA}
        self.assertEqual(self.run_with(pins), (0, ""))
        for upstream, body, expected in (
            (URDF, "robot.urdf", URDF_BYTES), (MESH, "meshes/collision/base.stl", MESH_BYTES),
        ):
            cached = self.root / "assets/example_robot_data" / upstream
            self.assertEqual(cached.read_bytes(), expected)
            self.assertEqual((self.root / "body" / body).read_bytes(), expected)
            (self.upstream / upstream).unlink()
        self.assertEqual(self.run_with(pins), (0, ""))

    def test_dot_relative_package_mesh_uri_normalizes_and_installs(self):
        dot_urdf = URDF_BYTES.replace(b"meshes/collision/", b"./meshes/./collision/")
        dot_sha = hashlib.sha256(dot_urdf).hexdigest()
        (self.upstream / URDF).write_bytes(dot_urdf)
        self.assertEqual(self.run_with({URDF: dot_sha, MESH: MESH_SHA}), (0, ""))
        self.assertEqual((self.root / "body/meshes/collision/base.stl").read_bytes(), MESH_BYTES)

    def test_bad_download_deletes_stale_asset_and_leaves_no_partial_file(self):
        stale = self.root / "assets/example_robot_data" / MESH
        stale.parent.mkdir(parents=True)
        stale.write_bytes(b"old mesh\n")
        status, error = self.run_with({URDF: URDF_SHA, MESH: URDF_SHA})
        self.assertEqual(status, 1)
        self.assertIn("sha256", error)
        self.assertEqual(list(stale.parent.iterdir()), [])
        self.assertFalse((self.root / "body").exists())

    def test_unpinned_package_mesh_is_refused_even_when_cached(self):
        stray = self.root / "assets/example_robot_data" / MESH
        stray.parent.mkdir(parents=True)
        stray.write_bytes(MESH_BYTES)
        status, error = self.run_with({URDF: URDF_SHA})
        self.assertEqual(status, 1)
        self.assertIn("mesh that assets.lock does not pin", error)
        self.assertFalse((self.root / "body").exists())

    def test_parent_traversal_in_package_uri_is_refused(self):
        (self.upstream / URDF).write_bytes(ESCAPE_BYTES)
        status, error = self.run_with({URDF: ESCAPE_SHA})
        self.assertEqual(status, 1)
        self.assertIn("without parent traversal", error)
        self.assertFalse((self.root / "body").exists())

    def test_parent_and_absolute_paths_in_lock_are_refused_before_fetching(self):
        for files, kwargs in (
            ({URDF: URDF_SHA}, {"urdf": "../" + URDF}),
            ({URDF: URDF_SHA}, {"urdf": "/" + URDF}),
            ({URDF: URDF_SHA}, {"dest": "../example_robot_data"}),
            ({URDF: URDF_SHA, "../" + MESH: MESH_SHA}, {}),
            ({URDF: URDF_SHA, "/" + MESH: MESH_SHA}, {}),
        ):
            with self.subTest(files=files, kwargs=kwargs):
                status, error = self.run_with(files, **kwargs)
                self.assertEqual(status, 1)
                self.assertIn("relative path without parent traversal", error)
                self.assertFalse((self.root / "assets").exists())
                self.assertFalse((self.root / "body").exists())

    def test_unpinned_urdf_is_refused_before_fetching(self):
        status, error = self.run_with({MESH: MESH_SHA})
        self.assertEqual(status, 1)
        self.assertIn("does not pin its URDF", error)
        self.assertFalse((self.root / "assets").exists())

    def test_symlink_outside_workspace_is_refused_before_fetching(self):
        (self.root / "assets").symlink_to(self.upstream, target_is_directory=True)
        status, error = self.run_with({URDF: URDF_SHA, MESH: MESH_SHA})
        self.assertEqual(status, 1)
        self.assertIn("refusing symbolic link", error)
        self.assertFalse((self.upstream / "example_robot_data").exists())
        self.assertFalse((self.root / "body").exists())

    def test_final_component_symlink_in_assets_or_body_is_refused(self):
        outside = self.upstream / "outside.bin"
        outside.write_bytes(b"untouched\n")
        target = self.root / "assets/example_robot_data" / MESH
        target.parent.mkdir(parents=True)
        target.symlink_to(outside)
        status, error = self.run_with({URDF: URDF_SHA, MESH: MESH_SHA})
        self.assertEqual(status, 1)
        self.assertIn("refusing symbolic link", error)
        self.assertEqual(outside.read_bytes(), b"untouched\n")
        target.unlink()
        body_dir = self.root / "body"
        body_dir.mkdir()
        (body_dir / "robot.urdf").symlink_to(outside)
        status, error = self.run_with({URDF: URDF_SHA, MESH: MESH_SHA})
        self.assertEqual(status, 1)
        self.assertIn("refusing symbolic link", error)
        self.assertEqual(outside.read_bytes(), b"untouched\n")

    def test_duplicate_json_keys_and_malformed_lock_fields_are_refused(self):
        raw = (
            '{"urdf":"example_robot_data/' + URDF + '","sources":[{"url":"'
            + self.upstream.as_uri() + '/{path}","dest":"example_robot_data","files":{'
            + f'"{URDF}":"{URDF_SHA}","{URDF}":"{MESH_SHA}"' + "}}]}"
        )
        (self.root / "assets.lock").write_text(raw, encoding="utf-8")
        stderr = StringIO()
        with redirect_stdout(StringIO()), redirect_stderr(stderr):
            status = fetch_assets.main(self.root, [])
        self.assertEqual(status, 1)
        self.assertIn("duplicate JSON key", stderr.getvalue())
        self.assertFalse((self.root / "assets").exists())

        for bad in (
            {"urdf": "example_robot_data/" + URDF, "sources": None},
            {"urdf": "example_robot_data/" + URDF, "sources": [{"url": "x", "dest": "a", "files": {URDF: 123}}]},
            {"urdf": "example_robot_data/" + URDF, "sources": [{"url": 5, "dest": "a", "files": {URDF: URDF_SHA}}]},
        ):
            (self.root / "assets.lock").write_text(json.dumps(bad), encoding="utf-8")
            stderr = StringIO()
            with redirect_stdout(StringIO()), redirect_stderr(stderr):
                status = fetch_assets.main(self.root, [])
            self.assertEqual(status, 1)
            self.assertFalse((self.root / "assets").exists())

    def test_bench_from_materializes_only_pinned_commit_and_verified_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp).resolve()
            src = base / "src_repo"
            dst = base / "dst_repo"
            src.mkdir()
            (src / "libero/libero").mkdir(parents=True)
            tracked = src / "libero/libero/module.py"
            tracked.write_bytes(b"VALUE = 1\n")
            fetch_assets.git(src, "init", "--quiet")
            fetch_assets.git(src, "config", "user.email", "test@example.invalid")
            fetch_assets.git(src, "config", "user.name", "Test")
            fetch_assets.git(src, "add", "libero/libero/module.py")
            fetch_assets.git(src, "commit", "--quiet", "--no-gpg-sign", "-m", "pin")
            commit = fetch_assets.git(src, "rev-parse", "HEAD", capture_output=True, text=True).stdout.strip()
            # Advance HEAD past the pinned commit so fetch must materialize a non-HEAD reachable commit.
            (src / "libero/libero/later.py").write_bytes(b"LATER = True\n")
            fetch_assets.git(src, "add", "libero/libero/later.py")
            fetch_assets.git(src, "commit", "--quiet", "--no-gpg-sign", "-m", "later")
            # Plant untracked override, skip-worktree tracked edit, and verified data in source.
            (src / "libero/libero/evil.py").write_bytes(b"raise RuntimeError('evil')\n")
            fetch_assets.git(src, "update-index", "--skip-worktree", "libero/libero/module.py")
            tracked.write_bytes(b"VALUE = 999\n")
            data_rel = Path("init_files/sample.pruned_init")
            data_file = src / "libero/libero" / data_rel
            data_file.parent.mkdir(parents=True)
            data_file.write_bytes(MESH_BYTES)

            fetch_assets.populate_checkout(dst, "https://unused.invalid/repo", commit, src,
                                           {data_rel: MESH_SHA}, "https://unused.invalid")
            self.assertEqual((dst / "libero/libero/module.py").read_bytes(), b"VALUE = 1\n")
            self.assertFalse((dst / "libero/libero/evil.py").exists())
            self.assertEqual((dst / "libero/libero" / data_rel).read_bytes(), MESH_BYTES)
            # Re-verifying detects an untracked executable added to the materialized tree.
            (dst / "libero/libero/override.py").write_bytes(b"evil = True\n")
            with self.assertRaisesRegex(fetch_assets.FetchError, "unexpected file"):
                fetch_assets.verify_checkout(dst, commit, allowed_extra={data_rel})
            (dst / "libero/libero/override.py").unlink()
            # Re-verifying detects skip-worktree hiding a tracked edit in the materialized tree.
            fetch_assets.git(dst, "update-index", "--skip-worktree", "libero/libero/module.py")
            (dst / "libero/libero/module.py").write_bytes(b"VALUE = 2\n")
            with self.assertRaisesRegex(fetch_assets.FetchError, "non-default git index flags"):
                fetch_assets.verify_checkout(dst, commit, allowed_extra={data_rel})
            fetch_assets.git(dst, "update-index", "--no-skip-worktree", "libero/libero/module.py")
            # Re-verifying refuses git replace objects attempting to substitute a modified commit.
            (dst / "libero/libero/module.py").write_bytes(b"VALUE = 2\n")
            fetch_assets.git(dst, "add", "libero/libero/module.py")
            evil_tree = fetch_assets.git(dst, "write-tree", capture_output=True, text=True).stdout.strip()
            who = "Fixture <fixture@example.invalid> 2 +0000"
            evil_commit = fetch_assets.git(
                dst, "hash-object", "-t", "commit", "-w", "--stdin",
                input=f"tree {evil_tree}\nauthor {who}\ncommitter {who}\n\nEvil\n",
                capture_output=True, text=True,
            ).stdout.strip()
            fetch_assets.git(dst, "update-ref", f"refs/replace/{commit}", evil_commit)
            with self.assertRaisesRegex(fetch_assets.FetchError, "git replace refs"):
                fetch_assets.verify_checkout(dst, commit, allowed_extra={data_rel})


class BenchmarkManifest(unittest.TestCase):
    def test_checksum_file_is_identical_to_harness_manifest(self):
        root = fetch_assets.WORKSPACE
        filename = "LIBERO-PRO-data.sha256"
        self.assertEqual(
            (root / "scene" / filename).read_bytes(),
            (root.parent.parent / "harness/benchmarks" / filename).read_bytes(),
        )

    def test_80_tasks_account_for_all_160_distinct_pinned_files(self):
        root = fetch_assets.WORKSPACE
        cells = json.loads((root / "scene/cells.json").read_text(encoding="utf-8"))
        tasks = [task for suite in cells["suites"].values() for task in suite["tasks"]]
        bddl = {task["bddl"] for task in tasks}
        init = {task["init"] for task in tasks}
        reference = (root.parent.parent / "harness/benchmarks/LIBERO-PRO-data.files.txt").read_text(
            encoding="utf-8"
        ).splitlines()
        self.assertEqual((len(tasks), len(bddl), len(init)), (80, 80, 80))
        self.assertTrue(all(path.startswith("bddl_files/") and path.endswith(".bddl") for path in bddl))
        self.assertTrue(all(path.startswith("init_files/") and path.endswith(".pruned_init") for path in init))
        self.assertCountEqual(bddl | init, reference)
        _, pins = fetch_assets.benchmark_manifest(root)
        self.assertCountEqual([path.as_posix() for path in pins], reference)

    def test_duplicate_cell_is_refused_before_assets_are_created(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "scene").mkdir()
            real = fetch_assets.WORKSPACE / "scene"
            checksums = "LIBERO-PRO-data.sha256"
            (root / "scene" / checksums).write_bytes((real / checksums).read_bytes())
            cells = json.loads((real / "cells.json").read_text(encoding="utf-8"))
            tasks = next(iter(cells["suites"].values()))["tasks"]
            tasks[1]["init"] = tasks[0]["init"]
            (root / "scene/cells.json").write_text(json.dumps(cells), encoding="utf-8")
            with self.assertRaisesRegex(fetch_assets.FetchError, "all 160"):
                fetch_assets.fetch_benchmark(root, None)
            self.assertFalse((root / "assets").exists())

    def test_verifier_refuses_wrong_benchmark_bytes_without_writing(self):
        with tempfile.TemporaryDirectory() as tmp:
            tree = Path(tmp).resolve()
            path = Path("init_files/sample.pruned_init")
            file = tree / "libero/libero" / path
            file.parent.mkdir(parents=True)
            file.write_bytes(MESH_BYTES)
            fetch_assets.verify_data(tree, {path: MESH_SHA})
            with self.assertRaisesRegex(fetch_assets.FetchError, "does not match SHA-256"):
                fetch_assets.verify_data(tree, {path: URDF_SHA})
            self.assertEqual(file.read_bytes(), MESH_BYTES)


if __name__ == "__main__":
    unittest.main()
