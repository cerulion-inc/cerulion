"""Tests for fetch_assets.py. A temporary folder stands in for the upstream
repository (file:// URLs) and another for the workspace. The digests are the
sha256 of the literal file bodies below.

Run from the workspace root:
    python3 -B -I -m unittest discover -s tools -v
"""

import fcntl
import http.client
import io
import json
import os
import shutil
import sys
import threading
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


    def prepare_meshes(self):
        (self.upstream / URDF_PATH).write_bytes(MESH_URDF)
        (self.upstream / MESH_PATH).parent.mkdir(exist_ok=True)
        (self.upstream / MESH_PATH).write_bytes(MESH)
        return {URDF_PATH: MESH_URDF_SHA, MESH_PATH: MESH_SHA}

    def leftovers(self):
        return sorted(str(p.relative_to(self.root)) for p in self.root.rglob(".fetch-*"))

    def test_a_failed_fetch_keeps_the_asset_of_a_concurrent_successful_fetch(self):
        files = {URDF_PATH: URDF_SHA}
        lock = {"sources": [{"url": self.upstream.as_uri() + "/{path}", "dest": "so_arm100", "files": files}]}
        (self.root / "assets.lock").write_text(json.dumps(lock))
        real_open = fetch_assets.urllib.request.urlopen
        real_flock = fcntl.flock
        for kind in ("error", "mismatch"):
            for initial in (None, b"stale\n"):
                with self.subTest(kind=kind, initial=initial):
                    shutil.rmtree(self.root / "assets", ignore_errors=True)
                    shutil.rmtree(self.root / "body", ignore_errors=True)
                    target = self.root / "assets/so_arm100" / URDF_PATH
                    if initial is not None:
                        target.parent.mkdir(parents=True)
                        target.write_bytes(initial)
                    progressed = threading.Event()
                    result = {}

                    def second():
                        try:
                            result["status"] = fetch_assets.main(self.root)
                        finally:
                            progressed.set()

                    other = threading.Thread(target=second)

                    def flock(fd, operation):
                        if threading.current_thread() is other:
                            try:
                                return real_flock(fd, operation | fcntl.LOCK_NB)
                            except BlockingIOError:
                                progressed.set()
                        return real_flock(fd, operation)

                    def urlopen(url, **kwargs):
                        if threading.current_thread() is other:
                            return real_open(url, **kwargs)
                        other.start()
                        self.assertTrue(progressed.wait(timeout=10))
                        if kind == "error":
                            raise OSError("download failed")
                        return io.BytesIO(b"wrong bytes\n")

                    with mock.patch.object(fcntl, "flock", flock), \
                            mock.patch.object(fetch_assets.urllib.request, "urlopen", urlopen), \
                            redirect_stdout(StringIO()), redirect_stderr(StringIO()):
                        status = fetch_assets.main(self.root)
                        if other.ident is not None:
                            other.join(timeout=10)
                    self.assertFalse(other.is_alive())
                    self.assertEqual(status, 1)
                    self.assertEqual(result.get("status"), 0)
                    self.assertTrue(target.is_file())
                    self.assertEqual(target.read_bytes(), URDF)
                    self.assertEqual((self.root / "body/robot.urdf").read_bytes(), URDF)

    def test_a_failed_mesh_copy_publishes_no_urdf_on_a_fresh_install(self):
        files = self.prepare_meshes()
        (self.root / "body").mkdir()
        (self.root / "body/assets").write_bytes(b"not a directory\n")
        self.assertEqual(self.run_with(files), 1)
        self.assertFalse((self.root / "body/robot.urdf").exists())
        self.assertEqual(self.leftovers(), [])

    def test_a_failed_staging_leaves_body_unchanged(self):
        files = self.prepare_meshes()
        real_write = Path.write_bytes
        for rerun in (False, True):
            with self.subTest(rerun=rerun):
                if rerun:
                    self.assertEqual(self.run_with(files), 0)
                    (self.root / "assets/so_arm100" / MESH_PATH).unlink()
                writes = []

                def write_bytes(path, data):
                    staged = any(part.startswith(".fetch-") for part in path.parts)
                    if staged and data == MESH:
                        writes.append(path)
                        # Fresh: fail while staging the body's copy of the mesh.
                        # Rerun: fail while staging the missing asset.
                        if rerun or len(writes) == 2:
                            real_write(path, data[:2])
                            raise OSError("staging write failed")
                    return real_write(path, data)

                with mock.patch.object(Path, "write_bytes", write_bytes):
                    self.assertEqual(self.run_with(files), 1)
                self.assertEqual(self.leftovers(), [])
                if rerun:
                    self.assertEqual((self.root / "body/robot.urdf").read_bytes(), MESH_URDF)
                    self.assertEqual((self.root / "body/assets/base.stl").read_bytes(), MESH)
                else:
                    self.assertFalse((self.root / "body/robot.urdf").exists())

    def snapshot(self):
        return {str(p.relative_to(self.root)): p.read_bytes() if p.is_file() else None
                for p in sorted(self.root.rglob("*"))}

    def test_a_stale_asset_is_removed_when_staging_or_publishing_its_download_fails(self):
        stale = self.root / "assets/so_arm100/LICENSE"
        real_write = Path.write_bytes
        real_replace = os.replace
        for phase in ("stage", "publish"):
            with self.subTest(phase=phase):
                stale.parent.mkdir(parents=True, exist_ok=True)
                stale.write_bytes(b"stale\n")

                def write_bytes(path, data):
                    if phase == "stage" and data == LICENSE and any(
                            part.startswith(".fetch-") for part in path.parts):
                        raise OSError("disk full")
                    return real_write(path, data)

                def replace(src, dst, *args, **kwargs):
                    if phase == "publish" and Path(dst) == stale:
                        raise OSError("replace failed")
                    return real_replace(src, dst, *args, **kwargs)

                with mock.patch.object(Path, "write_bytes", write_bytes), mock.patch.object(os, "replace", replace):
                    self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 1)
                self.assertFalse(stale.exists())
                self.assertEqual(self.leftovers(), [])

    def test_an_unreadable_lock_keeps_an_intact_installed_body(self):
        files = self.prepare_meshes()
        self.assertEqual(self.run_with(files), 0)
        before = self.snapshot()
        lock = self.root / "assets.lock"
        for bad in (None, "{", "[]", '{"sources": [1]}'):
            with self.subTest(lock=bad):
                if bad is None:
                    lock.unlink()
                else:
                    lock.write_text(bad)
                with redirect_stdout(StringIO()), redirect_stderr(StringIO()):
                    self.assertEqual(fetch_assets.main(self.root), 1)
                after = self.snapshot()
                before.pop("assets.lock", None)
                after.pop("assets.lock", None)
                self.assertEqual(after, before)

    def test_an_invalid_later_lock_entry_changes_nothing(self):
        files = {URDF_PATH: URDF_SHA, "LICENSE": LICENSE_SHA, "../outside": LICENSE_SHA}
        stale = self.root / "assets/so_arm100/LICENSE"
        stale.parent.mkdir(parents=True)
        stale.write_bytes(b"stale\n")
        before = self.snapshot()
        for bad in ({**files}, {URDF_PATH: URDF_SHA, "LICENSE": "not-a-digest"}):
            with self.subTest(lock=bad):
                self.assertEqual(self.run_with(bad), 1)
                before.pop("assets.lock", None)
                after = self.snapshot()
                after.pop("assets.lock", None)
                self.assertEqual(after, before)
                self.assertFalse((self.root.parent / "outside").exists())

    def test_an_installed_urdf_naming_a_mesh_dropped_from_the_lock_changes_nothing(self):
        files = self.prepare_meshes()
        files["LICENSE"] = LICENSE_SHA
        self.assertEqual(self.run_with(files), 0)
        (self.root / "assets/so_arm100/LICENSE").write_bytes(b"stale\n")
        for keep_installed in (True, False):
            with self.subTest(keep_installed=keep_installed):
                if not keep_installed:
                    # Only the cached asset URDF remains; it is also known before downloading.
                    (self.root / "body/robot.urdf").unlink(missing_ok=True)
                before = self.snapshot()
                with mock.patch.object(fetch_assets.urllib.request, "urlopen",
                                       wraps=fetch_assets.urllib.request.urlopen) as urlopen:
                    self.assertEqual(self.run_with({URDF_PATH: MESH_URDF_SHA, "LICENSE": LICENSE_SHA}), 1)
                after = self.snapshot()
                before.pop("assets.lock", None)
                after.pop("assets.lock", None)
                self.assertEqual(after, before)
                urlopen.assert_not_called()

    def test_prefix_collisions_in_the_lock_are_refused_before_changing_anything(self):
        files = self.prepare_meshes()
        files["LICENSE"] = LICENSE_SHA
        self.assertEqual(self.run_with(files), 0)
        (self.root / "assets/so_arm100/LICENSE").write_bytes(b"stale\n")
        before = self.snapshot()
        before.pop("assets.lock")
        for pair in (("new/a", "new/a/child"), ("new/a/child", "new/a")):
            with self.subTest(pair=pair):
                bad = {**files, **{path: LICENSE_SHA for path in pair}}
                with mock.patch.object(fetch_assets.urllib.request, "urlopen",
                                       wraps=fetch_assets.urllib.request.urlopen) as urlopen:
                    self.assertEqual(self.run_with(bad), 1)
                after = self.snapshot()
                after.pop("assets.lock")
                self.assertEqual(after, before)
                urlopen.assert_not_called()
                self.assertFalse((self.root / "assets/so_arm100/new").exists())

    def test_a_symlinked_body_mesh_withdraws_the_urdf_and_stale_assets_without_following_it(self):
        files = self.prepare_meshes()
        files["LICENSE"] = LICENSE_SHA
        body = self.root / "body"
        stale = self.root / "assets/so_arm100/LICENSE"
        for kind in ("mesh", "parent", "dangling", "body"):
            with self.subTest(kind=kind):
                shutil.rmtree(body, ignore_errors=True)
                if body.is_symlink():
                    body.unlink()
                self.assertEqual(self.run_with(files), 0)
                stale.write_bytes(b"stale\n")
                outside = self.root.parent / f"outside-{kind}"
                outside.mkdir()
                if kind == "mesh":
                    victim = outside / "base.stl"
                    victim.write_bytes(MESH)
                    link = body / "assets/base.stl"
                    link.unlink()
                    link.symlink_to(victim)
                elif kind == "dangling":
                    link = body / "assets/base.stl"
                    link.unlink()
                    link.symlink_to(outside / "missing.stl")
                elif kind == "parent":
                    link = body / "assets"
                    link.rename(outside / "assets")
                    link.symlink_to(outside / "assets", target_is_directory=True)
                else:
                    link = body
                    body.rename(outside / "body")
                    body.symlink_to(outside / "body", target_is_directory=True)

                def outside_files():
                    return {str(p.relative_to(outside)): p.read_bytes()
                            for p in outside.rglob("*") if p.is_file()}

                untouched = outside_files()
                with mock.patch.object(fetch_assets.urllib.request, "urlopen") as urlopen:
                    self.assertEqual(self.run_with(files), 1)
                    urlopen.assert_not_called()
                self.assertTrue(link.is_symlink())
                self.assertEqual(outside_files(), untouched)
                if kind == "body":
                    self.assertEqual((outside / "body/robot.urdf").read_bytes(), MESH_URDF)
                    self.assertEqual(stale.read_bytes(), b"stale\n")
                else:
                    self.assertFalse((body / "robot.urdf").exists())
                    self.assertFalse(stale.exists())
                self.assertEqual(self.leftovers(), [])
        body.unlink()

    def test_a_failed_rerun_does_not_leave_the_old_urdf_beside_a_missing_or_different_mesh(self):
        files = self.prepare_meshes()
        body_urdf = self.root / "body/robot.urdf"
        body_mesh = self.root / "body/assets/base.stl"
        for previous in (None, b"older mesh\n"):
            with self.subTest(previous=previous):
                self.assertEqual(self.run_with(files), 0)
                body_mesh.unlink()
                if previous is not None:
                    body_mesh.write_bytes(previous)
                real_replace = os.replace

                def fail_mesh(src, dst, *args, **kwargs):
                    if Path(dst) == body_mesh:
                        raise OSError("mesh publish failed")
                    return real_replace(src, dst, *args, **kwargs)

                def fail_copy(src, dst, *args, **kwargs):
                    if Path(dst) == body_mesh:
                        raise OSError("mesh publish failed")
                    return real_copy(src, dst, *args, **kwargs)

                real_copy = shutil.copyfile
                with mock.patch.object(os, "replace", fail_mesh), mock.patch.object(shutil, "copyfile", fail_copy):
                    self.assertEqual(self.run_with(files), 1)
                self.assertFalse(body_urdf.exists())
                self.assertEqual(self.leftovers(), [])
                # A later download failure also withdraws an inconsistent URDF.
                body_urdf.write_bytes(MESH_URDF)
                (self.root / "assets/so_arm100" / URDF_PATH).unlink()
                (self.upstream / URDF_PATH).unlink()
                self.assertEqual(self.run_with(files), 1)
                self.assertFalse(body_urdf.exists())
                (self.upstream / URDF_PATH).write_bytes(MESH_URDF)
        self.assertEqual(self.run_with(files), 0)
        self.assertEqual(body_urdf.read_bytes(), MESH_URDF)
        self.assertEqual(body_mesh.read_bytes(), MESH)

    def test_body_publishes_meshes_before_the_urdf_without_changing_hard_links(self):
        files = self.prepare_meshes()
        (self.root / "body/assets").mkdir(parents=True)
        outside_urdf = self.root.parent / "outside.urdf"
        outside_mesh = self.root.parent / "outside.stl"
        outside_urdf.write_bytes(b"old urdf\n")
        outside_mesh.write_bytes(b"old mesh\n")
        os.link(outside_urdf, self.root / "body/robot.urdf")
        os.link(outside_mesh, self.root / "body/assets/base.stl")
        seen = []
        real_replace = os.replace

        def replace(src, dst, *args, **kwargs):
            if Path(dst) == self.root / "body/robot.urdf":
                seen.append((self.root / "body/assets/base.stl").read_bytes())
            return real_replace(src, dst, *args, **kwargs)

        with mock.patch.object(os, "replace", replace):
            self.assertEqual(self.run_with(files), 0)
        self.assertEqual(seen, [MESH])
        self.assertEqual(outside_urdf.read_bytes(), b"old urdf\n")
        self.assertEqual(outside_mesh.read_bytes(), b"old mesh\n")
        self.assertEqual((self.root / "body/robot.urdf").read_bytes(), MESH_URDF)
        self.assertEqual(self.leftovers(), [])

    def test_a_failed_asset_write_leaves_no_partial_asset(self):
        target = self.root / "assets/so_arm100/LICENSE"
        real_replace = os.replace

        def fail(src, dst, *args, **kwargs):
            if Path(dst) == target:
                raise OSError("write failed")
            return real_replace(src, dst, *args, **kwargs)

        real_write = Path.write_bytes

        def partial_write(path, data):
            if path == target:
                real_write(path, data[:2])
                raise OSError("write failed")
            return real_write(path, data)

        with mock.patch.object(os, "replace", fail), mock.patch.object(Path, "write_bytes", partial_write):
            self.assertEqual(self.run_with({"LICENSE": LICENSE_SHA, URDF_PATH: URDF_SHA}), 1)
        self.assertFalse(target.exists())
        self.assertFalse((self.root / "body").exists())
        self.assertEqual(self.leftovers(), [])


if __name__ == "__main__":
    unittest.main()
