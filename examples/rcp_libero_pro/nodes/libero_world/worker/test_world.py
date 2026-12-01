"""Run with python -I -B -m unittest discover -s <worker directory>."""

from contextlib import contextmanager
import hashlib
import io
import json
import os
from pathlib import Path
import pickle
import socket
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import cells
import wire
import world


class CellTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.bx = Path(tmp.name)
        self.catalog_path = self.bx / "cells.json"
        self.manifest = self.bx / "data.sha256"
        self.pro = self.bx / "LIBERO-PRO" / "libero" / "libero"
        self.catalog = {
            "schema": "cerulion.libero_pro.cells/1",
            "pins": dict(cells.PINS),
            "default_cell": "pro_goal_swap_t00_i01",
            "suites": {},
        }
        self.pins = []
        for family in ("goal", "spatial", "object", "10"):
            for variant in ("swap", "task"):
                suite = f"libero_{family}_{variant}"
                task = {"id_prefix": f"pro_{family}_{variant}_t00", "num_inits": 2}
                self.catalog["suites"][suite] = {"tasks": [task]}
                for key, directory, suffix, contents in (
                    ("bddl", "bddl_files", ".bddl", b"(define (problem drawer))\n"),
                    ("init", "init_files", ".pruned_init", b"init archive bytes\n"),
                ):
                    rel = f"{directory}/{suite}/drawer{suffix}"
                    task[key] = rel
                    path = self.pro / rel
                    path.parent.mkdir(parents=True)
                    path.write_bytes(contents)
                    self.pins.append(f"{hashlib.sha256(contents).hexdigest()}  ./{rel}\n")
        self.manifest.write_text("".join(self.pins), encoding="utf-8")
        self.task = self.catalog["suites"]["libero_goal_swap"]["tasks"][0]

    def load(self, cell_id=""):
        self.catalog_path.write_text(json.dumps(self.catalog), encoding="utf-8")
        # Checkout integrity is independently checked against real Git below.
        with patch.object(cells, "_verify_checkout") as verify:
            result = cells.load_cell(self.catalog_path, self.manifest, self.bx, cell_id)
            self.assertEqual(len(verify.call_args_list), 2)
            self.assertEqual(verify.call_args_list[0].args,
                             (self.bx / "LIBERO", "8f1084e3132a39270c3a13ebe37270a43ece2a01"))
            self.assertTrue(verify.call_args_list[0].kwargs["allow_egg_info"])
            self.assertEqual(verify.call_args_list[0].kwargs["tree_pin"],
                             cells.TREE_PINS["libero_commit"])
            self.assertEqual(verify.call_args_list[1].args,
                             (self.bx / "LIBERO-PRO", "eafdb809426b13153aa1e4c42d6601844217dfec"))
            self.assertIn("libero/libero/bddl_files/libero_goal_swap/drawer.bddl",
                          verify.call_args_list[1].kwargs["allowed_extra"])
            self.assertEqual(verify.call_args_list[1].kwargs["tree_pin"],
                             cells.TREE_PINS["libero_pro_commit"])
            return result

    def test_default_and_explicit_cells_across_all_eight_suites(self):
        self.assertEqual(self.load().id, "pro_goal_swap_t00_i01")
        self.assertEqual(self.load().init_index, 1)
        for family in ("goal", "spatial", "object", "10"):
            for variant in ("swap", "task"):
                cell_id = f"pro_{family}_{variant}_t00_i00"
                with self.subTest(cell=cell_id):
                    cell = self.load(cell_id)
                    self.assertEqual((cell.id, cell.init_index), (cell_id, 0))
                    self.assertEqual(cell.bddl.parent.name, f"libero_{family}_{variant}")

    def test_unpinned_out_of_range_and_noncanonical_ids_are_refused(self):
        cases = [
            ("pro_goal_swap_t99_i00", "unknown"),
            ("pro_goal_swap_t00_i02", "out of range"),
            ("pro_goal_swap_t00_i-1", "invalid"),
            ("pro_goal_swap_t00_i1", "invalid"),
            ("../pro_goal_swap_t00_i00", "invalid"),
        ]
        for cell_id, error in cases:
            with self.subTest(cell=cell_id), self.assertRaisesRegex(cells.CellError, error):
                self.load(cell_id)

    def test_traversing_or_escaping_asset_path_is_refused(self):
        original = self.task["bddl"]
        self.task["bddl"] = "bddl_files/libero_goal_swap/../../../elsewhere.bddl"
        with self.assertRaisesRegex(cells.CellError, "unsafe benchmark path"):
            self.load()
        self.task["bddl"] = original
        path = self.pro / original
        outside = self.bx / "drawer.bddl"
        path.rename(outside)
        path.symlink_to(outside)
        with self.assertRaisesRegex(cells.CellError, "inside LIBERO-PRO"):
            self.load()

    def test_tampered_bddl_and_init_are_refused(self):
        for key in ("bddl", "init"):
            path = self.pro / self.task[key]
            original = path.read_bytes()
            path.write_bytes(original + b"changed\n")
            with self.subTest(asset=key), self.assertRaisesRegex(cells.CellError, "SHA-256 mismatch"):
                self.load()
            path.write_bytes(original)

    def test_missing_digest_and_changed_commit_pin_are_refused(self):
        self.manifest.write_text("".join(self.pins[1:]), encoding="utf-8")
        with self.assertRaisesRegex(cells.CellError, "no SHA-256 pin"):
            self.load()
        self.catalog["pins"]["libero_pro_commit"] = "0" * 40
        with self.assertRaisesRegex(cells.CellError, "unexpected LIBERO commit pins"):
            self.load()

    def test_checkout_refuses_wrong_head_tracked_edits_untracked_code_and_index_flags(self):
        repo = self.bx / "checkout"

        def git(*args, stdin=None):
            return subprocess.check_output(
                ["git", "-C", repo, *args],
                env={key: val for key, val in os.environ.items() if not key.startswith("GIT_")},
                input=stdin, text=True,
            ).strip()

        repo.mkdir()
        git("init", "-q", "--template=")
        (repo / ".gitignore").write_text("__pycache__/\n*.pyc\n", encoding="utf-8")
        tracked = repo / "tracked"
        tracked.write_bytes(b"pinned\n")
        git("add", ".gitignore", "tracked")
        tree = git("write-tree")
        who = "Fixture <fixture@example.invalid> 1 +0000"
        pin = git("hash-object", "-t", "commit", "-w", "--stdin",
                  stdin=f"tree {tree}\nauthor {who}\ncommitter {who}\n\nPinned fixture\n")
        git("update-ref", "HEAD", pin)
        # Explicitly allowed non-executable data and egg-info pass.
        (repo / "dataset.bddl").write_bytes(b"pinned data")
        cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"})
        (repo / "libero.egg-info").mkdir()
        (repo / "libero.egg-info/PKG-INFO").write_bytes(b"Name: libero\n")
        cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"}, allow_egg_info=True)
        # Untracked executable .py is refused even if named in allowed_extra.
        evil_py = repo / "numpy.py"
        evil_py.write_bytes(b"raise RuntimeError('override')\n")
        with self.assertRaisesRegex(cells.CellError, "unexpected or unverified"):
            cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl", "numpy.py"})
        evil_py.unlink()
        # Ignored __pycache__/*.pyc is refused.
        cache = repo / "__pycache__"
        cache.mkdir()
        (cache / "mod.cpython-310.pyc").write_bytes(b"bytecode")
        with self.assertRaisesRegex(cells.CellError, "unexpected or unverified"):
            cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"})
        (cache / "mod.cpython-310.pyc").unlink()
        cache.rmdir()
        # skip-worktree index flag hiding a tracked edit is refused.
        git("update-index", "--skip-worktree", "tracked")
        tracked.write_bytes(b"hidden edit\n")
        with self.assertRaisesRegex(cells.CellError, "non-default git index flags"):
            cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"})
        git("update-index", "--no-skip-worktree", "tracked")
        tracked.write_bytes(b"pinned\n")
        # Wrong HEAD and normal tracked edits remain refused.
        with self.assertRaisesRegex(cells.CellError, "pinned HEAD"):
            cells._verify_checkout(repo, "0" * 40, allowed_extra={"dataset.bddl"})
        tracked.write_bytes(b"changed\n")
        with self.assertRaisesRegex(cells.CellError, "modified tracked"):
            cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"})
        git("add", "tracked")
        with self.assertRaisesRegex(cells.CellError, "modified tracked"):
            cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"})
        # Git replace refs cannot hide a modified commit behind the pinned HEAD hash.
        evil_tree = git("write-tree")
        evil_pin = git("hash-object", "-t", "commit", "-w", "--stdin",
                       stdin=f"tree {evil_tree}\nauthor {who}\ncommitter {who}\n\nEvil\n")
        git("update-ref", f"refs/replace/{pin}", evil_pin)
        with self.assertRaisesRegex(cells.CellError, "git replace refs"):
            cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"})
        git("update-ref", "-d", f"refs/replace/{pin}")
        # Mismatched tree pin is refused even when HEAD matches.
        git("reset", "--quiet", "HEAD", "--", "tracked")
        git("checkout", "--", "tracked")
        cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"}, allow_egg_info=True, tree_pin=tree)
        with self.assertRaisesRegex(cells.CellError, "pinned HEAD"):
            cells._verify_checkout(repo, pin, allowed_extra={"dataset.bddl"}, allow_egg_info=True, tree_pin="0" * 40)

    def test_verify_config_refuses_redirected_paths(self):
        class _MiniYaml:
            @staticmethod
            def safe_load(text):
                out = {}
                for line in text.splitlines():
                    k, v = line.split(":", 1)
                    out[k.strip()] = json.loads(v.strip())
                return out

        checkout = (self.bx / "LIBERO-PRO").resolve()
        libero = checkout / "libero"
        data_root = libero / "libero"
        cfg_dir = self.bx / "liberopro-config"
        cfg_dir.mkdir()
        good = {
            "benchmark_root": str(data_root),
            "bddl_files": str(data_root / "bddl_files"),
            "init_states": str(data_root / "init_files"),
            "assets": str(data_root / "assets"),
            "datasets": str(libero / "datasets"),
        }
        (cfg_dir / "config.yaml").write_text(
            "".join(f"{k}: {json.dumps(v)}\n" for k, v in good.items()), encoding="utf-8"
        )
        self.assertEqual(cells.verify_config(self.bx.resolve(), checkout, _MiniYaml), cfg_dir.resolve())
        bad = dict(good, assets=str(self.bx / "elsewhere"))
        (cfg_dir / "config.yaml").write_text(
            "".join(f"{k}: {json.dumps(v)}\n" for k, v in bad.items()), encoding="utf-8"
        )
        with self.assertRaisesRegex(cells.CellError, "assets does not match"):
            cells.verify_config(self.bx.resolve(), checkout, _MiniYaml)
        (cfg_dir / "config.yaml").unlink()
        with self.assertRaisesRegex(cells.CellError, "cannot verify LIBERO-PRO configuration"):
            cells.verify_config(self.bx.resolve(), checkout, _MiniYaml)

    def test_unpickler_and_corrupt_init_archive_fail_closed(self):
        # A GLOBAL lookup only: the fixture contains no REDUCE or command.
        for data, expect in ((b"cos\nsystem\n.", "disallowed init global: os.system"),
                             (b"Pstorage\n.", "persistent init references")):
            with self.subTest(data=data), self.assertRaisesRegex(pickle.UnpicklingError, expect):
                cells._InitUnpickler(io.BytesIO(data)).load()
        corrupt = cells.Cell("pro_goal_swap_t00_i00", 0, self.bx / "a.bddl", b"not a zip", 1)
        with self.assertRaisesRegex(cells.CellError, "cannot decode pinned init archive"):
            cells.load_init_states(corrupt)


class ControlTests(unittest.TestCase):
    def test_gripper_current_action_maps_full_continuous_range(self):
        class _FakeNp:
            float64 = float

            @staticmethod
            def clip(val, lo, hi):
                return max(lo, min(hi, val))

            @staticmethod
            def array(vals, dtype=None):
                return list(vals)

        for target, want in ((0.0, [-1.0, 1.0]), (0.04, [1.0, -1.0]), (0.02, [0.0, 0.0]),
                             (0.018, [-0.1, 0.1]), (-0.01, [-1.0, 1.0]), (0.08, [1.0, -1.0])):
            got = world.gripper_current_action(target, _FakeNp)
            self.assertAlmostEqual(got[0], want[0], places=12)
            self.assertAlmostEqual(got[1], want[1], places=12)

    def test_urdf_missing_or_mismatched_is_refused_and_order_is_ignored(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "robot.urdf"
            with self.assertRaisesRegex(cells.CellError, "URDF not found"):
                world.validate_urdf(path)
            root = ET.Element("robot")
            for name in reversed(world.JOINTS):
                j = ET.SubElement(root, "joint", name=name, type="prismatic" if "finger" in name else "revolute")
                if "finger" in name:
                    ET.SubElement(j, "limit", lower="0.0", upper="0.04")
                else:
                    ET.SubElement(j, "limit", lower="-1.0", upper="1.0")
            ET.SubElement(root, "joint", name="fixed", type="fixed")
            ET.ElementTree(root).write(path)
            parsed = world.validate_urdf(path)
            self.assertEqual(parsed["panda_finger_joint1"], (0.0, 0.04))
            world.verify_urdf_limits(parsed, [(-2.0, 2.0)] * 7)
            with self.assertRaisesRegex(cells.CellError, "exceed MuJoCo limits"):
                world.verify_urdf_limits(parsed, [(-0.5, 0.5)] + [(-2.0, 2.0)] * 6)
            root[0].set("name", "other")
            ET.ElementTree(root).write(path)
            with self.assertRaisesRegex(cells.CellError, "moving joints do not match"):
                world.validate_urdf(path)

    def test_setpoints_coupled_single_finger_and_conflicting_pair_are_atomic(self):
        class _FakeNp:
            float64 = float

            @staticmethod
            def clip(val, lo, hi):
                return max(lo, min(hi, val))

        w = object.__new__(world.World)
        w.np = _FakeNp
        w.arm_range = [(-2.8973, 2.8973)] * 7
        w.q_goal = [0.0] * 7
        w.finger_goal = 0.04
        # Single-finger target updates the whole coupled gripper (not halfway 0.02).
        w.setpoints([(7, 0.0)])
        self.assertAlmostEqual(w.finger_goal, 0.0)
        w.setpoints([(8, 0.03)])
        self.assertAlmostEqual(w.finger_goal, 0.03)
        # Matching two-finger pair succeeds.
        w.setpoints([(0, 0.5), (7, 0.01), (8, 0.01)])
        self.assertAlmostEqual(w.q_goal[0], 0.5)
        self.assertAlmostEqual(w.finger_goal, 0.01)
        # Conflicting two-finger pair refuses atomically without mutating arm or gripper.
        with self.assertRaisesRegex(wire.ProtocolError, "conflicting coupled finger"):
            w.setpoints([(0, 1.0), (7, 0.0), (8, 0.04)])
        self.assertAlmostEqual(w.q_goal[0], 0.5)
        self.assertAlmostEqual(w.finger_goal, 0.01)

    def test_parse_args_keeps_explicit_depth_flag_over_env_zero(self):
        with patch.dict(os.environ, {"CERULION_LIBERO_DEPTH": "0"}):
            self.assertTrue(world.parse_args(["--depth"]).depth)
            self.assertFalse(world.parse_args([]).depth)
        with patch.dict(os.environ, {"CERULION_LIBERO_DEPTH": "1"}):
            self.assertTrue(world.parse_args([]).depth)

    def test_linux_configure_gl_preserves_egl_and_normalizes_empty(self):
        import gl_macos
        with patch.object(sys, "platform", "linux"):
            with patch.dict(os.environ, {"MUJOCO_GL": "egl"}, clear=True):
                gl_macos.configure_gl()
                self.assertEqual(os.environ["MUJOCO_GL"], "egl")
                self.assertEqual(os.environ["PYOPENGL_PLATFORM"], "egl")
            with patch.dict(os.environ, {"MUJOCO_GL": "", "PYOPENGL_PLATFORM": ""}, clear=True):
                gl_macos.configure_gl()
                self.assertEqual(os.environ["MUJOCO_GL"], "osmesa")
                self.assertEqual(os.environ["PYOPENGL_PLATFORM"], "osmesa")

    def test_wire_builders_and_png_encoders_match_oracles(self):
        import zlib
        hello = wire.hello(["a", "bc"])
        self.assertEqual(hello, bytes.fromhex("09000000480200020161026263"))
        j = wire.joints(10_000_000, [(0.5, -1.0, 2.0)])
        self.assertEqual(struct.unpack_from("<IBQB3d", j, 0),
                         (34, ord("J"), 10_000_000, 1, 0.5, -1.0, 2.0))
        rgb = wire.png_rgb(bytes([1, 2, 3, 4, 5, 6]), 2, 1)
        gray = wire.png_gray16(bytes.fromhex("01f404e2"), 2, 1)
        self.assertTrue(rgb.startswith(b"\x89PNG\r\n\x1a\n"))
        self.assertEqual(gray[16:26], bytes.fromhex("00000002000000011000"))
        # Decompress single IDAT payload and check filter byte 0 + big-endian uint16 pixels.
        idat_len, = struct.unpack_from(">I", gray, 33)
        self.assertEqual(gray[37:41], b"IDAT")
        raw_gray = zlib.decompress(gray[41:41 + idat_len])
        self.assertEqual(raw_gray, b"\x00\x01\xf4\x04\xe2")
        img = wire.image(20_000_000, 1, rgb, gray)
        self.assertEqual(struct.unpack_from("<IBQBI", img, 0),
                         (1 + 13 + len(rgb) + len(gray), ord("I"), 20_000_000, 1, len(rgb)))
        t = wire.truth({"ok": True})
        self.assertEqual(t[4:], b'T{"ok":true}')

    def test_depth_png_oracle_handles_linearization_flip_and_invalid_values(self):
        try:
            import numpy as np
        except ImportError:
            self.skipTest("numpy is not installed")
        import zlib
        from types import SimpleNamespace

        # znear = 0.1 * 1.0 = 0.1 m, zfar = 100.0 * 1.0 = 100.0 m.
        # Inverse formula: raw = (1 - znear / z) / (1 - znear / zfar)
        znear, zfar = 0.1, 100.0
        denom = 1.0 - znear / zfar
        raw_500mm = (1.0 - znear / 0.5) / denom
        raw_1250mm = (1.0 - znear / 1.25) / denom
        raw_overflow = (1.0 - znear / 80.0) / denom  # > 65.535 m
        # Bottom row in OpenGL buffer (row 0) becomes top row in upright PNG!
        buf = np.array([
            [raw_500mm, -0.5, 0.0, 1.0],
            [raw_1250mm, np.nan, np.inf, raw_overflow],
        ], dtype=np.float32)
        model = SimpleNamespace(
            vis=SimpleNamespace(map=SimpleNamespace(znear=znear, zfar=zfar)),
            stat=SimpleNamespace(extent=1.0),
        )
        png = world.depth_png(np, model, buf)
        self.assertEqual(png[16:26], bytes.fromhex("00000004000000021000"))
        idat_len, = struct.unpack_from(">I", png, 33)
        raw = zlib.decompress(png[41:41 + idat_len])
        # Row 0 of upright PNG is buf[1] -> [1250, 0, 0, 0]; Row 1 is buf[0] -> [500, 0, 0, 0].
        expected = (
            b"\x00" + struct.pack(">4H", 1250, 0, 0, 0)
            + b"\x00" + struct.pack(">4H", 500, 0, 0, 0)
        )
        self.assertEqual(raw, expected)

    def test_setpoint_reader_reassembles_and_refuses_invalid_values(self):
        reader = wire.SetpointReader(9)
        target = bytes.fromhex("0b000000530108000000000000e03f")
        self.assertEqual(reader.feed(target[:6]), [])
        self.assertEqual(reader.feed(target[6:]), [[(8, 0.5)]])
        for body in (bytes.fromhex("530109000000000000e03f"),
                     bytes.fromhex("530108000000000000f87f"),
                     bytes.fromhex("530208000000000000e03f08000000000000e03f")):
            with self.subTest(body=body), self.assertRaises(wire.ProtocolError):
                reader.feed(struct.pack("<I", len(body)) + body)


GOAL_CELL = "pro_goal_swap_t00_i06"
OBJECT_CELL = "pro_object_swap_t00_i00"
GOAL_MACOS_HASH = "edc94d3675013114a1876c25eb0e720e95ce9f6db6da0c2f5da5d43d1bbcf449"


def frame(reader):
    prefix = reader.read(4)
    if not prefix:
        return None
    length, = struct.unpack("<I", prefix)
    data = reader.read(length)
    if len(data) != length:
        raise EOFError("worker exited in the middle of a frame")
    return chr(data[0]), data[1:]


@unittest.skipUnless(os.environ.get("CERULION_LIBERO_BX"), "set CERULION_LIBERO_BX for live MuJoCo")
class LiveWorldTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.urdf = Path(tmp.name) / "robot.urdf"
        root = ET.Element("robot", name="panda")
        arm_limits = [
            (-2.8973, 2.8973), (-1.7628, 1.7628), (-2.8973, 2.8973),
            (-3.0718, -0.0698), (-2.8973, 2.8973), (-0.0175, 3.7525),
            (-2.8973, 2.8973),
        ]
        for i, name in enumerate(world.JOINTS):
            j = ET.SubElement(root, "joint", name=name, type="prismatic" if "finger" in name else "revolute")
            lo, hi = (0.0, 0.04) if i >= 7 else arm_limits[i]
            ET.SubElement(j, "limit", lower=str(lo), upper=str(hi))
        ET.ElementTree(root).write(self.urdf)

    def args(self, cell, depth=False):
        return ["--cells", os.environ.get("LIBERO_TEST_CELLS", "scene/cells.json"),
                "--sha256", os.environ.get("LIBERO_TEST_SHA256", "scene/LIBERO-PRO-data.sha256"),
                "--urdf", os.environ.get("LIBERO_TEST_URDF", str(self.urdf)),
                "--cell", cell] + (["--depth"] if depth else [])

    @contextmanager
    def worker(self, cell, depth=False, expected_exit=0):
        peer, child_socket = socket.socketpair()
        peer.settimeout(60)
        with peer, child_socket, tempfile.TemporaryFile() as log:
            env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1",
                       CERULION_LIBERO_DEPTH=str(int(depth)))
            proc = subprocess.Popen(
                [sys.executable, "-I", "-B", str(HERE / "world.py"), *self.args(cell, depth)],
                env=env, stdin=child_socket, stdout=child_socket, stderr=log,
            )
            child_socket.close()
            try:
                with peer.makefile("rb") as reader:
                    yield reader
            finally:
                try:
                    peer.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                try:
                    code = proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
                    self.fail("worker did not shut down after its socket closed")
                if code != expected_exit:
                    log.seek(0)
                    self.fail(f"worker exited with {code}:\n{log.read().decode(errors='replace')}")

    def test_worker_reset_hashes_and_timestamps_are_deterministic(self):
        from PIL import Image

        for cell in (GOAL_CELL, OBJECT_CELL):
            hashes = []
            for depth in (False, True):
                with self.subTest(cell=cell, depth=depth), self.worker(cell, depth) as reader:
                    kind, hello = frame(reader)
                    self.assertEqual(kind, "H")
                    self.assertEqual(hello[:3], b"\x02\x00\x09")
                    names, index = [], 3
                    while index < len(hello):
                        size = hello[index]
                        names.append(hello[index + 1:index + 1 + size].decode())
                        index += size + 1
                    self.assertEqual(names, [f"panda_joint{i}" for i in range(1, 8)]
                                     + ["panda_finger_joint1", "panda_finger_joint2"])
                    for step in range(5):
                        stamp = step * 50_000_000
                        kind, joint_state = frame(reader)
                        self.assertEqual((kind, *struct.unpack_from("<QB", joint_state)), ("J", stamp, 9))
                        self.assertEqual(len(joint_state), 9 + 9 * 24)
                        if step % 2 == 0:
                            kind, payload = frame(reader)
                            self.assertEqual(kind, "T")
                            truth = json.loads(payload)
                            self.assertEqual((truth["cell_id"], truth["control_step"], truth["sim_time_ns"]),
                                             (cell, step, stamp))
                            self.assertTrue(truth["language"])
                            self.assertTrue(truth["goals"])
                            pos = next(iter(truth["objects"].values()))
                            self.assertEqual((len(pos["pos"]), len(pos["quat"])), (3, 4))
                            if step == 0:
                                self.assertIs(truth["success"], False)
                                hashes.append(truth["start_state_sha256"])
                        if step % 4 == 0:
                            for slot in (0, 1):
                                kind, image = frame(reader)
                                image_stamp, camera, rgb_len = struct.unpack_from("<QBI", image)
                                self.assertEqual((kind, image_stamp, camera), ("I", stamp, slot))
                                rgb, depth_png = image[13:13 + rgb_len], image[13 + rgb_len:]
                                with Image.open(io.BytesIO(rgb)) as png:
                                    self.assertEqual((png.format, png.size, png.mode), ("PNG", (256, 256), "RGB"))
                                    png.load()
                                if depth:
                                    self.assertEqual(depth_png[16:26], bytes.fromhex("00000100000001001000"))
                                    with Image.open(io.BytesIO(depth_png)) as png:
                                        lo, hi = png.getextrema()
                                        self.assertGreater(hi, 0)
                                        self.assertLess(hi, 10_000)
                                        self.assertLess(lo, hi)
                                else:
                                    self.assertEqual(depth_png, b"")
            self.assertEqual(len(hashes), 2)
            self.assertEqual(hashes[0], hashes[1])
            if sys.platform == "darwin" and cell == GOAL_CELL:
                self.assertEqual(hashes[0], GOAL_MACOS_HASH)

    def test_unpinned_request_exits_without_hello(self):
        with self.worker("pro_goal_swap_t99_i00", expected_exit=2) as reader:
            self.assertIsNone(frame(reader))

    def test_upright_camera_pixels_and_gripper_open_close_and_obstructed_hold(self):
        from PIL import Image

        sim = world.boot(world.parse_args(self.args(OBJECT_CELL)))
        self.addCleanup(sim.close)
        import mujoco
        self.assertEqual(mujoco.__version__, "3.2.3")
        np = sim.np
        for slot, name in enumerate(("agentview", "robot0_eye_in_hand")):
            raw = sim.sim.render(256, 256, camera_name=name)
            rgb, depth_png = sim.render(slot, True)
            with Image.open(io.BytesIO(rgb)) as png:
                pixels = np.asarray(png)
            np.testing.assert_array_equal(pixels, raw[::-1])
            self.assertFalse(np.array_equal(pixels, raw))
            self.assertTrue(depth_png)

        for target, direction in ((-0.01, -1), (0.05, 1)):
            sim.setpoints([(7, target), (8, target)])
            apertures = [sim.positions()[7:]]
            samples = []
            for _ in range(40):
                sim.step()
                apertures.append(sim.positions()[7:])
                samples.append(list(sim.joint_samples())[7:])
            self.assertGreater((direction * np.diff(apertures, axis=0)).min(), -0.0005)
            endpoint = 0.0 if direction == -1 else 0.04
            np.testing.assert_allclose(apertures[-1], [endpoint, endpoint], atol=0.001)
            # Both fingers report matching signs for velocity and actuator effort during motion.
            peak = max(samples, key=lambda pair: abs(pair[0][1]))
            self.assertGreater(direction * peak[0][1], 0.0)
            self.assertGreater(direction * peak[1][1], 0.0)
            self.assertGreater(direction * peak[0][2], 0.0)
            self.assertGreater(direction * peak[1][2], 0.0)

        # Mid-stroke target converges within 1 mm without chatter.
        sim.setpoints([(7, 0.018), (8, 0.018)])
        for _ in range(30):
            sim.step()
        np.testing.assert_allclose(sim.positions()[7:], [0.018, 0.018], atol=0.001)
        mid_samples = list(sim.joint_samples())[7:]
        self.assertLess(max(abs(s[1]) for s in mid_samples), 0.002)

        # E-stop freeze during both opening and closing halts travel at the measured pose.
        for start_pos, move_target in ((0.04, 0.0), (0.0, 0.04)):
            sim.setpoints([(7, start_pos), (8, start_pos)])
            for _ in range(25):
                sim.step()
            sim.setpoints([(7, move_target), (8, move_target)])
            sim.step()
            frozen = sim.positions()[7:].copy()
            sim.setpoints([(7, float(frozen[0])), (8, float(frozen[1]))])
            for _ in range(15):
                sim.step()
            np.testing.assert_allclose(sim.positions()[7:], frozen, atol=0.001)

        # Place the real cell's cheese box between the pads. Support it only
        # until the gripper can catch it, then require sustained contact under gravity.
        m, d = sim.model, sim.data
        box = dict(sim.objects)["cream_cheese_1"]
        joint = m.body_jntadr[box]
        qpos, dof = m.jnt_qposadr[joint], m.jnt_dofadr[joint]
        grip_center = d.site_xpos[m.site("gripper0_grip_site").id].copy()
        d.qpos[qpos:qpos + 3] = grip_center
        d.qvel[dof:dof + 6] = 0
        d.xfrc_applied[box, :3] = -m.opt.gravity * m.body_mass[box]
        mujoco.mj_forward(m, d)
        sim.setpoints([(7, 0.0), (8, 0.0)])
        for _ in range(20):
            sim.step()
        d.xfrc_applied[box, :3] = 0
        gripper = sim.env.env.robots[0].gripper
        cheese_geom = m.geom("cream_cheese_1_g1").id
        pads = {m.geom(f"gripper0_finger{i}_pad_collision").id for i in (1, 2)}
        for _ in range(20):
            sim.step()
            np.testing.assert_array_equal(gripper.current_action, [-1.0, 1.0])
            self.assertTrue((sim.positions()[7:] > 0.015).all())
            contacts = {g for c in d.contact for g, other in ((c.geom1, c.geom2), (c.geom2, c.geom1))
                        if other == cheese_geom}
            self.assertLessEqual(pads, contacts)
        np.testing.assert_allclose(d.xpos[box], grip_center, atol=0.003)
