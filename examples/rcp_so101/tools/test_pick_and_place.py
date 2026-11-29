"""Hand-written oracle tests for the pure checks in pick_and_place.py.

Run from the workspace root:
    python3 -B -I -m unittest discover -s tools -v
"""

import base64, hashlib, json, math, os, sys, unittest
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pick_and_place as pp  # noqa: E402

def _truth(ts_ns, pos, quat=(1.0, 0.0, 0.0, 0.0)):
    return {"sim_time_ns": ts_ns, "objects": {"spice_jar": {"pos": tuple(pos), "quat": tuple(quat)}}}

def _obs(seq, ts_ns, positions, velocities, latched=True, generation=2):
    return {
        "seq": seq, "observed_at_ns": ts_ns, "stop": {"latched": latched, "generation": generation},
        "joints": {n: {"position": p, "velocity": v, "effort": 0.0} for n, p, v in zip(pp.JOINTS, positions, velocities, strict=True)},
    }

def _valid_body():
    return {
        "schema": "rcp.body/1", "confirmation": {"status": "confirmed_by_release", "fingerprint": "0" * 64},
        "limits": {"complete": True, "missing": []}, "differences": [],
        "joints": [{"name": n, "position": {"lower": -2.0, "upper": 2.0, "unit": "rad"}, "speed": {"max": 10.0, "unit": "rad/s"}} for n in pp.JOINTS],
    }

class TruthParsingTests(unittest.TestCase):
    def test_echo_lines_skip_metadata_and_parse_json_deterministically(self):
        for skip in ("", "# seq=4 ts=300000000ns", "# std_msgs/String", "---", "other: 1"):
            self.assertIsNone(pp.parse_truth_echo_line(skip))
        payload = json.dumps({"sim_time_ns": 200_000_000, "objects": {"spice_jar": {"pos": [0.22, -0.002, 0.065], "quat": [1, 0, 0, 0]}}}, separators=(",", ":"))
        line = f"data: {json.dumps(payload)}"
        parsed = pp.parse_truth_echo_line(line)
        self.assertEqual(parsed["sim_time_ns"], 200_000_000)
        self.assertEqual(parsed["objects"]["spice_jar"]["pos"], (0.22, -0.002, 0.065))
        self.assertEqual(parsed, pp.parse_truth_echo_line(line))
        raw = '{"sim_time_ns":0,"objects":{"spice_jar":{"pos":[0,0,0],"quat":[1,0,0,0]}}}'
        self.assertEqual(pp.parse_truth_echo_line(f"\x1b[32mdata: '{raw}'\x1b[0m")["sim_time_ns"], 0)
        self.assertEqual(pp.parse_truth_echo_line(f"data: {raw}")["sim_time_ns"], 0)

    def test_malformed_truth_lines_and_payloads_raise(self):
        for bad in (
            "data:", 'data: "unterminated', "data: 12345", 'data: "not json"', 'data: "[]"',
            'data: "{\\"sim_time_ns\\":-1,\\"objects\\":{}}"', 'data: "{\\"sim_time_ns\\":true,\\"objects\\":{}}"',
            'data: "{\\"sim_time_ns\\":0,\\"objects\\":[]}"',
            'data: "{\\"sim_time_ns\\":0,\\"objects\\":{\\"j\\":1}}"',
            'data: "{\\"sim_time_ns\\":0,\\"objects\\":{\\"j\\":{\\"pos\\":[1,2],\\"quat\\":[1,0,0,0]}}}"',
            'data: "{\\"sim_time_ns\\":0,\\"objects\\":{\\"j\\":{\\"pos\\":[1,2,null],\\"quat\\":[1,0,0,0]}}}"',
            'data: "{\\"sim_time_ns\\":0,\\"objects\\":{\\"j\\":{\\"pos\\":[1,2,3],\\"quat\\":[1,0,0]}}}"',
            'data: "{\\"sim_time_ns\\":0,\\"objects\\":{\\"j\\":{\\"pos\\":[1,2,true],\\"quat\\":[1,0,0,0]}}}"',
        ):
            with self.assertRaises(ValueError, msg=bad):
                pp.parse_truth_echo_line(bad)
        with self.assertRaises(ValueError):
            pp.parse_truth_payload(None)

class QuaternionAndJarTests(unittest.TestCase):
    def test_quaternion_up_z_oracle_vectors_and_invalid_arms(self):
        h, a15 = math.sqrt(0.5), math.radians(15.0) / 2.0
        for quat, want_z, want_deg in (
            ((1.0, 0.0, 0.0, 0.0), 1.0, 0.0),
            ((2.0 * h, 0.0, 0.0, 2.0 * h), 1.0, 0.0),
            ((0.0, 0.0, 0.0, 1.0), 1.0, 0.0),
            ((h, h, 0.0, 0.0), 0.0, 90.0),
            ((0.0, 0.0, 1.0, 0.0), -1.0, 180.0),
            ((math.cos(a15), 0.0, math.sin(a15), 0.0), math.cos(math.radians(15.0)), 15.0),
        ):
            got_z, got_deg = pp.quaternion_up_z(quat)
            self.assertAlmostEqual(got_z, want_z, places=9)
            self.assertAlmostEqual(got_deg, want_deg, places=6)
        for bad in ((0, 0, 0, 0), (1, float("nan"), 0, 0), (float("inf"), 0, 0, 0), (True, 0, 0, 0), (1, 0, 0)):
            with self.assertRaises(ValueError, msg=repr(bad)):
                pp.quaternion_up_z(bad)

    def test_jar_motion_happy_boundary_tipped_and_error_arms(self):
        h = math.sqrt(0.5)
        ok = pp.check_jar_motion([_truth(0, (0.22, -0.002, 0.0)), _truth(100, (0.22, -0.002, 0.065)), _truth(200, (0.28, 0.078, 0.0), (h, 0, 0, h))])
        self.assertTrue(ok["passed"])
        self.assertAlmostEqual(ok["jar_rise_m"], 0.065, places=6)
        self.assertAlmostEqual(ok["jar_xy_shift_m"], 0.1, places=6)
        self.assertAlmostEqual(ok["jar_tilt_deg"], 0.0, places=6)
        edge = pp.check_jar_motion([_truth(0, (0, 0, 0)), _truth(100, (0, 0, 0.03)), _truth(200, (0.03, 0.04, 0))])
        self.assertEqual((edge["passed"], edge["failed"]), (False, ["jar_rise", "jar_xy_shift"]))
        tipped = pp.check_jar_motion([_truth(0, (0, 0, 0)), _truth(100, (0, 0, 0.06)), _truth(200, (0.08, 0, 0), (h, h, 0, 0))])
        self.assertEqual((tipped["passed"], tipped["failed"]), (False, ["jar_upright"]))
        for bad in ([], [{"sim_time_ns": 0, "objects": {}}], [_truth(200, (0, 0, 0)), _truth(100, (0, 0, 0))]):
            with self.assertRaises(ValueError):
                pp.check_jar_motion(bad)

class EstopMeasurementTests(unittest.TestCase):
    def test_exact_stop_is_deterministic_and_computes_sim_time_and_drift(self):
        obs = [
            _obs(9, 950_000_000, (0.275, -0.18, 0, 1.6, 1.5844, 1), (0.5, -0.4, 0, 0, 0, 0), latched=False, generation=1),
            _obs(10, 1_000_000_000, (0.30, -0.20, 0, 1.6, 1.5844, 1), (0.48, -0.35, 0, 0, 0, 0), latched=True, generation=2),
            _obs(11, 1_050_000_000, (0.3025, -0.201, 0, 1.6, 1.5844, 1), (0.04, -0.02, 0, 0, 0, 0), latched=True, generation=2),
            _obs(12, 1_100_000_000, (0.3020, -0.201, 0, 1.6, 1.5844, 1), (0.004, -0.003, 0, 0, 0, 0), latched=True, generation=2),
        ]
        r1 = pp.measure_estop_stop(obs, 10, 2)
        self.assertEqual(r1, pp.measure_estop_stop([obs[2], obs[0], obs[3], obs[1], obs[1]], 10, 2))
        self.assertTrue(r1["passed"] and r1["stop_obs_exact"])
        self.assertAlmostEqual(r1["stop_time_ms"], 100.0, places=6)
        self.assertAlmostEqual(r1["max_joint_drift_rad"], 0.0025, places=6)
        self.assertAlmostEqual(r1["settled_max_speed_rad_s"], 0.004, places=6)

    def test_missed_exact_seq_fallback_boundary_and_error_arms(self):
        z, fast, quiet = (0.0,) * 6, (0.2, 0, 0, 0, 0, 0), (0.009, 0, 0, 0, 0, 0)
        fb = pp.measure_estop_stop(
            [_obs(9, 960_000_000, (0.28, 0, 0, 0, 0, 0), (0.5, 0, 0, 0, 0, 0), False, 1),
             _obs(11, 1_060_000_000, (0.30, 0, 0, 0, 0, 0), (0.03, 0, 0, 0, 0, 0), True, 2),
             _obs(12, 1_110_000_000, (0.301, 0, 0, 0, 0, 0), (0.005, 0, 0, 0, 0, 0), True, 2)],
            10, 2,
        )
        self.assertTrue(fb["passed"] and not fb["stop_obs_exact"])
        self.assertAlmostEqual(fb["stop_time_ms"], 150.0, places=6)
        self.assertAlmostEqual(fb["max_joint_drift_rad"], 0.001, places=6)
        self.assertTrue(pp.measure_estop_stop([_obs(1, 1_000_000_000, z, fast), _obs(2, 1_500_000_000, z, quiet)], 1, 2)["passed"])
        over = pp.measure_estop_stop([_obs(1, 1_000_000_000, z, fast), _obs(2, 1_500_001_000, z, quiet)], 1, 2)
        self.assertEqual((over["passed"], over["failed"]), (False, ["estop_stop_time"]))
        dropped = _obs(2, 1_050_000_000, z, quiet)
        dropped["joints"].pop("gripper")
        for bad_obs, seq, gen in (
            ([], 1, 1), ([_obs(1, 100, z, z, False, 1)], 1, 2), ([_obs(11, 200, z, z, True, 2)], 10, 2),
            ([_obs(1, 100, z, (0.01, 0, 0, 0, 0, 0), True, 2)], 1, 2),
            ([_obs(1, 500, z, fast, True, 2), _obs(2, 400, z, z, True, 2)], 1, 2),
            ([_obs(1, 1_000_000_000, z, fast, True, 2), dropped], 1, 2),
            ([_obs(1, 100, z, (float("nan"), 0, 0, 0, 0, 0), True, 2)], 1, 2),
            ([_obs(1, 100, z, quiet)], -1, 2),
        ):
            with self.assertRaises(ValueError):
                pp.measure_estop_stop(bad_obs, seq, gen)

class ValidationAndPathTests(unittest.TestCase):
    def test_body_look_paths_and_pick_plan(self):
        cam_diff = _valid_body()
        cam_diff["differences"] = [{"camera": "extra", "kind": "camera_not_in_card"}]
        self.assertEqual(set(pp.verify_body_document(cam_diff)), set(pp.JOINTS))
        for mutate in (
            lambda b: b.__setitem__("confirmation", "confirmed_by_release"),
            lambda b: b["confirmation"].__setitem__("status", "unconfirmed"),
            lambda b: b["joints"].pop(), lambda b: b["joints"].__setitem__(0, "bad"),
            lambda b: b["joints"][0].__setitem__("position", "bad"),
            lambda b: b["joints"][0].__setitem__("name", "other"), lambda b: b["limits"].__setitem__("complete", False),
            lambda b: b.__setitem__("differences", [{"joint": "gripper", "kind": "urdf_joint_not_in_card"}]),
        ):
            bad_body = _valid_body()
            mutate(bad_body)
            with self.assertRaises(ValueError):
                pp.verify_body_document(bad_body)
        png = pp.PNG_SIGNATURE + b"\x00\x00\x00\x00IEND"
        sha = hashlib.sha256(png).hexdigest()
        meta = {"camera": "front", "seq": 1, "observed_at_ns": 0, "mime_type": "image/png", "width": 640, "height": 480, "sha256": sha}
        ok = {"content": [{"type": "text", "text": json.dumps(meta)}, {"type": "image", "mimeType": "image/png", "data": base64.b64encode(png).decode()}]}
        self.assertEqual(pp.verify_look_response(ok, "front")[1], png)
        for bad_look in (
            {"isError": True, "content": []},
            {"content": [{"type": "text", "text": json.dumps({**meta, "sha256": "f" * 64})}, ok["content"][1]]},
            {"content": [{"type": "text", "text": json.dumps({**meta, "sha256": hashlib.sha256(b"bad").hexdigest()})},
                         {"type": "image", "mimeType": "image/png", "data": base64.b64encode(b"bad").decode()}]},
        ):
            with self.assertRaises(ValueError):
                pp.verify_look_response(bad_look, "front")
        ws = Path("/ws/rcp_so101")
        lines = ["INFO cerulion_rcpd: receipts=.cerulion/rcp/receipts.jsonl calls=/so101/rcp/command tools journaled",
                 "recording written to recordings/old.mcap", "\x1b[32mrecording written to recordings/sim_20261129T000000Z.mcap\x1b[0m"]
        self.assertEqual(pp.extract_bag_path(lines, ws), ws / "recordings/sim_20261129T000000Z.mcap")
        self.assertEqual(pp.extract_bag_path(["recording written to /abs/run.mcap"], ws), Path("/abs/run.mcap"))
        self.assertEqual(pp.resolve_receipts_path(ws, lines), ws / ".cerulion/rcp/receipts.jsonl")
        self.assertEqual(pp.resolve_receipts_path(ws, []), ws / ".cerulion/rcp/receipts.jsonl")
        with self.assertRaises(ValueError):
            pp.extract_bag_path(["no bag line"], ws)
        plan = pp.build_pick_plan(0.5)
        self.assertEqual(len(plan), 9)
        for _, targets in plan:
            if "wrist_flex" in targets:
                self.assertLessEqual(targets["wrist_flex"]["position"], 1.65806)
        with self.assertRaises(ValueError):
            pp.build_pick_plan(0.0)

if __name__ == "__main__":
    unittest.main()
