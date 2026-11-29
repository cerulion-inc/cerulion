"""Hand-written oracle tests for pick_and_place.py.

Run from the workspace root:
    python3 -B -I -m unittest discover -s tools -v
"""

import asyncio, base64, hashlib, io, json, math, os, struct, sys, tempfile, unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pick_and_place as pp  # noqa: E402

def _truth(ts_ns, pos, quat=(1.0, 0.0, 0.0, 0.0)):
    return {"sim_time_ns": ts_ns, "objects": {"spice_jar": {"pos": tuple(pos), "quat": tuple(quat)}}}

def _truth_line(obj):
    return f"data: {json.dumps(json.dumps(obj, separators=(',', ':')))}"

def _obs(seq, ts_ns, positions, velocities, latched=True, generation=2):
    return {
        "seq": seq, "observed_at_ns": ts_ns, "stop": {"latched": latched, "generation": generation},
        "joints": {n: {"position": p, "velocity": v, "effort": 0.0} for n, p, v in zip(pp.JOINTS, positions, velocities, strict=True)},
    }

def _valid_body():
    return {
        "schema": "rcp.body/1", "confirmation": {"status": "confirmed_by_release", "fingerprint": "0" * 64},
        "limits": {"complete": True, "missing": []}, "differences": [],
        "joints": [
            {"name": n, "position": {"lower": round(-2.0 - 0.1 * i, 2), "upper": round(1.5 + 0.1 * i, 2), "unit": "rad"},
             "speed": {"max": 8.0 + i, "unit": "rad/s"}}
            for i, n in enumerate(pp.JOINTS)
        ],
    }

def _png(width=640, height=480):
    return pp.PNG_SIGNATURE + b"\x00\x00\x00\x0dIHDR" + struct.pack(">II", width, height) + b"\x08\x02\x00\x00\x00\x00\x00\x00\x00IEND"

def _look_reply(camera="front", width=640, height=480, png=None, meta_over=None, img_mime="image/png", raw_b64=None):
    png = _png(width, height) if png is None else png
    meta = {"camera": camera, "seq": 1, "observed_at_ns": 0, "mime_type": "image/png",
            "width": width, "height": height, "sha256": hashlib.sha256(png).hexdigest(), **(meta_over or {})}
    data = base64.b64encode(png).decode() if raw_b64 is None else raw_b64
    return {"content": [{"type": "text", "text": json.dumps(meta)}, {"type": "image", "mimeType": img_mime, "data": data}]}, meta, png

class _FakeProc:
    def __init__(self, on_write):
        self.stdout, self.stdin, self.sent, self.closed, self._on_write = asyncio.StreamReader(), self, [], False, on_write
    def write(self, data: bytes) -> None:
        self.sent.append(json.loads(data.decode("utf-8")))
        self._on_write(self, self.sent[-1])
    async def drain(self) -> None:
        return None
    def is_closing(self) -> bool:
        return self.closed
    def close(self) -> None:
        self.closed = True
    def feed(self, frame: dict) -> None:
        self.stdout.feed_data((json.dumps(frame) + "\n").encode("utf-8"))

class TruthParsingTests(unittest.TestCase):
    def test_echo_lines_skip_non_data_and_parse_json_deterministically(self):
        for skip in ("", "# seq=4 ts=300000000ns", "# std_msgs/String", "---", "other: 1"):
            self.assertIsNone(pp.parse_truth_echo_line(skip))
        line = _truth_line({"sim_time_ns": 200_000_000, "objects": {"spice_jar": {"pos": [0.22, -0.002, 0.065], "quat": [1, 0, 0, 0]}}})
        parsed = pp.parse_truth_echo_line(f"\x1b[32m{line}\x1b[0m")
        self.assertEqual(parsed, {"sim_time_ns": 200_000_000, "objects": {"spice_jar": {"pos": (0.22, -0.002, 0.065), "quat": (1.0, 0.0, 0.0, 0.0)}}})
        self.assertEqual(parsed, pp.parse_truth_echo_line(line))

    def test_malformed_truth_lines_and_payloads_raise(self):
        for name, bad, pat in (
            ("empty_scalar", "data:", "malformed data scalar"),
            ("unterminated", 'data: "unterminated', "malformed data scalar"),
            ("non_string", "data: 12345", "expected quoted JSON string"),
            ("bare_object", 'data: {"sim_time_ns":0,"objects":{}}', "expected quoted JSON string"),
            ("bad_inner_json", 'data: "not json"', "invalid /world/truth JSON"),
            ("inner_list", 'data: "[]"', "malformed /world/truth envelope"),
            ("neg_time", _truth_line({"sim_time_ns": -1, "objects": {}}), "malformed /world/truth envelope"),
            ("bool_time", _truth_line({"sim_time_ns": True, "objects": {}}), "malformed /world/truth envelope"),
            ("objects_list", _truth_line({"sim_time_ns": 0, "objects": []}), "malformed /world/truth envelope"),
            ("pose_int", _truth_line({"sim_time_ns": 0, "objects": {"j": 1}}), "invalid pose"),
            ("short_pos", _truth_line({"sim_time_ns": 0, "objects": {"j": {"pos": [1, 2], "quat": [1, 0, 0, 0]}}}), "invalid pose"),
            ("null_pos", _truth_line({"sim_time_ns": 0, "objects": {"j": {"pos": [1, 2, None], "quat": [1, 0, 0, 0]}}}), "invalid pose"),
            ("short_quat", _truth_line({"sim_time_ns": 0, "objects": {"j": {"pos": [1, 2, 3], "quat": [1, 0, 0]}}}), "invalid pose"),
            ("bool_pos", _truth_line({"sim_time_ns": 0, "objects": {"j": {"pos": [1, 2, True], "quat": [1, 0, 0, 0]}}}), "invalid pose"),
        ):
            with self.subTest(case=name), self.assertRaisesRegex(ValueError, pat):
                pp.parse_truth_echo_line(bad)
        with self.assertRaisesRegex(ValueError, "invalid /world/truth JSON"):
            pp.parse_truth_payload(None)

class QuaternionAndJarTests(unittest.TestCase):
    def test_quaternion_up_z_oracle_vectors_and_invalid_arms(self):
        h, a15 = math.sqrt(0.5), math.radians(15.0) / 2.0
        for quat, want_z, want_deg in (
            ((1.0, 0.0, 0.0, 0.0), 1.0, 0.0), ((2.0 * h, 0.0, 0.0, 2.0 * h), 1.0, 0.0),
            ((0.0, 0.0, 0.0, 1.0), 1.0, 0.0), ((h, h, 0.0, 0.0), 0.0, 90.0),
            ((0.0, 0.0, 1.0, 0.0), -1.0, 180.0), ((math.cos(a15), 0.0, math.sin(a15), 0.0), math.cos(math.radians(15.0)), 15.0),
        ):
            got_z, got_deg = pp.quaternion_up_z(quat)
            self.assertAlmostEqual(got_z, want_z, places=9)
            self.assertAlmostEqual(got_deg, want_deg, places=6)
        for bad, pat in (
            ((0, 0, 0, 0), "norm must be positive"), ((1, float("nan"), 0, 0), "4 finite numbers"),
            ((float("inf"), 0, 0, 0), "4 finite numbers"), ((True, 0, 0, 0), "4 finite numbers"), ((1, 0, 0), "4 finite numbers"),
        ):
            with self.subTest(quat=bad), self.assertRaisesRegex(ValueError, pat):
                pp.quaternion_up_z(bad)

    def test_jar_motion_happy_placement_stillness_and_error_arms(self):
        h = math.sqrt(0.5)
        yaw90 = (h, 0.0, 0.0, h)
        rot5 = (math.cos(math.radians(2.5)), 0.0, 0.0, math.sin(math.radians(2.5)))
        motion = [_truth(0, (0.22, -0.002, 0.0)), _truth(100_000_000, (0.22, -0.002, 0.065))]
        rest_ok = [
            _truth(200_000_000, (0.28, 0.078, 0.0), yaw90),
            _truth(300_000_000, (0.28, 0.078, 0.0005), yaw90),
            _truth(400_000_000, (0.28, 0.078, 0.0), yaw90),
        ]
        ok = pp.check_jar_motion(motion, rest_ok)
        self.assertTrue(ok["passed"])
        self.assertAlmostEqual(ok["jar_rise_m"], 0.065, places=6)
        self.assertAlmostEqual(ok["jar_xy_shift_m"], 0.1, places=6)
        self.assertAlmostEqual(ok["jar_tilt_deg"], 0.0, places=6)
        self.assertEqual((ok["jar_rest_samples"], ok["jar_rest_span_ms"]), (3, 200.0))
        self.assertLessEqual(ok["jar_table_z_err_m"], pp.MAX_TABLE_Z_ERROR_M)
        self.assertLessEqual(ok["jar_rest_pos_drift_m"], pp.MAX_REST_POS_DRIFT_M)
        self.assertLessEqual(ok["jar_rest_rot_drift_deg"], pp.MAX_REST_ROT_DRIFT_DEG)

        for name, m_in, r_in, want_failed in (
            ("rise_and_xy_boundary", [_truth(0, (0, 0, 0)), _truth(100_000_000, (0, 0, 0.03))],
             [_truth(200_000_000, (0.03, 0.04, 0)), _truth(400_000_000, (0.03, 0.04, 0))], ["jar_rise", "jar_xy_shift"]),
            ("tipped", [_truth(0, (0, 0, 0)), _truth(100_000_000, (0, 0, 0.06))],
             [_truth(200_000_000, (0.08, 0, 0), (h, h, 0, 0)), _truth(400_000_000, (0.08, 0, 0), (h, h, 0, 0))], ["jar_upright"]),
            ("missing_post_retreat", [*motion, _truth(200_000_000, (0.28, 0.078, 0.0))], [], ["jar_rest_window"]),
            ("short_rest_window", motion, [_truth(200_000_000, (0.28, 0.078, 0.0)), _truth(300_000_000, (0.28, 0.078, 0.0))], ["jar_rest_window"]),
            ("stale_rest_ts", motion, [_truth(100_000_000, (0.28, 0.078, 0.0)), _truth(350_000_000, (0.28, 0.078, 0.0))], ["jar_rest_window"]),
            ("elevated_not_on_table", motion, [_truth(200_000_000, (0.28, 0.078, 0.06)), _truth(400_000_000, (0.28, 0.078, 0.06))], ["jar_on_table"]),
            ("sliding_not_still", motion, [_truth(200_000_000, (0.28, 0.078, 0.0)), _truth(400_000_000, (0.29, 0.078, 0.0))], ["jar_still"]),
            ("rotating_not_still", motion, [_truth(200_000_000, (0.28, 0.078, 0.0)), _truth(400_000_000, (0.28, 0.078, 0.0), rot5)], ["jar_still"]),
        ):
            with self.subTest(case=name):
                res = pp.check_jar_motion(m_in, r_in)
                self.assertEqual((res["passed"], res["failed"]), (False, want_failed))

        for name, m_in, r_in, pat in (
            ("empty", [], [], "at least one"),
            ("missing_jar", [{"sim_time_ns": 0, "objects": {}}], [], "invalid or missing"),
            ("regressing_ts", [_truth(200, (0, 0, 0)), _truth(100, (0, 0, 0))], [], "invalid or missing"),
            ("regressing_post_retreat", motion, [_truth(50_000_000, (0.28, 0.078, 0.0))], "invalid or missing"),
        ):
            with self.subTest(case=name), self.assertRaisesRegex(ValueError, pat):
                pp.check_jar_motion(m_in, r_in)

class EstopMeasurementTests(unittest.TestCase):
    def test_exact_stop_negative_drift_fallback_and_boundary(self):
        obs = [
            _obs(9, 950_000_000, (0.275, -0.18, 0, 1.6, 1.5844, 1), (0.5, -0.4, 0, 0, 0, 0), False, 1),
            _obs(10, 1_000_000_000, (0.30, -0.20, 0, 1.6, 1.5844, 1), (0.48, -0.35, 0, 0, 0, 0), True, 2),
            _obs(11, 1_050_000_000, (0.2960, -0.201, 0, 1.6, 1.5844, 1), (-0.04, -0.02, 0, 0, 0, 0), True, 2),
            _obs(12, 1_100_000_000, (0.2955, -0.201, 0, 1.6, 1.5844, 1), (-0.004, -0.003, 0, 0, 0, 0), True, 2),
        ]
        r1 = pp.measure_estop_stop(obs, 10, 2)
        self.assertEqual(r1, pp.measure_estop_stop([obs[2], obs[0], obs[3], obs[1], obs[1]], 10, 2))
        self.assertEqual((r1["passed"], r1["stop_obs_exact"]), (True, True))
        self.assertAlmostEqual(r1["stop_time_ms"], 100.0, places=6)
        self.assertAlmostEqual(r1["max_joint_drift_rad"], 0.0045, places=6)
        self.assertAlmostEqual(r1["settled_max_speed_rad_s"], 0.004, places=6)

        z, fast, quiet = (0.0,) * 6, (0.2, 0, 0, 0, 0, 0), (0.009, 0, 0, 0, 0, 0)
        fb = pp.measure_estop_stop([
            _obs(9, 960_000_000, (0.28, 0, 0, 0, 0, 0), (0.5, 0, 0, 0, 0, 0), False, 1),
            _obs(11, 1_060_000_000, (0.30, 0, 0, 0, 0, 0), (0.03, 0, 0, 0, 0, 0), True, 2),
            _obs(12, 1_110_000_000, (0.299, 0, 0, 0, 0, 0), (0.005, 0, 0, 0, 0, 0), True, 2),
        ], 10, 2)
        self.assertEqual((fb["passed"], fb["stop_obs_exact"]), (True, False))
        self.assertAlmostEqual(fb["stop_time_ms"], 150.0, places=6)
        self.assertAlmostEqual(fb["max_joint_drift_rad"], 0.001, places=6)
        self.assertTrue(pp.measure_estop_stop([_obs(1, 1_000_000_000, z, fast), _obs(2, 1_500_000_000, z, quiet)], 1, 2)["passed"])
        over = pp.measure_estop_stop([_obs(1, 1_000_000_000, z, fast), _obs(2, 1_500_001_000, z, quiet)], 1, 2)
        self.assertEqual((over["passed"], over["failed"]), (False, ["estop_stop_time"]))

    def test_error_arms_stale_generation_thresholds_and_conflicting_seq(self):
        z, fast, quiet = (0.0,) * 6, (0.2, 0, 0, 0, 0, 0), (0.009, 0, 0, 0, 0, 0)
        dropped, bad_latched, empty_j = _obs(2, 1_050_000_000, z, quiet), _obs(1, 100, z, quiet), _obs(1, 100, z, quiet)
        dropped["joints"].pop("gripper")
        bad_latched["stop"]["latched"], empty_j["joints"] = 1, {}
        q = [_obs(1, 100, z, quiet)]
        for name, obs_list, seq, gen, kw, pat in (
            ("empty_obs", [], 1, 1, {}, "no latched observation"),
            ("unlatched", [_obs(1, 100, z, z, False, 2)], 1, 2, {}, "no latched observation"),
            ("latched_stale_gen", [_obs(1, 100, z, quiet, True, 1)], 1, 2, {}, "no latched observation"),
            ("missing_pre_fallback", [_obs(11, 200, z, z, True, 2)], 10, 2, {}, "missing observation at or before"),
            ("never_settles", [_obs(1, 100, z, (0.01, 0, 0, 0, 0, 0), True, 2)], 1, 2, {}, "did not settle cleanly"),
            ("regressing_ts", [_obs(1, 500, z, fast, True, 2), _obs(2, 400, z, z, True, 2)], 1, 2, {}, "did not settle cleanly"),
            ("joint_set_changed", [_obs(1, 1_000_000_000, z, fast, True, 2), dropped], 1, 2, {}, "joint set changed"),
            ("nan_velocity", [_obs(1, 100, z, (float("nan"), 0, 0, 0, 0, 0), True, 2)], 1, 2, {}, "invalid joint reading"),
            ("non_bool_latched", [bad_latched], 1, 2, {}, "malformed observation"),
            ("empty_joints", [empty_j], 1, 2, {}, "malformed observation"),
            ("conflicting_dup_seq", [_obs(1, 100, z, quiet, True, 2), _obs(1, 200, z, quiet, True, 2)], 1, 2, {}, "conflicting duplicate observation"),
            ("neg_seq", q, -1, 2, {}, "invalid stop measurement parameters"),
            ("neg_gen", q, 1, -1, {}, "invalid stop measurement parameters"),
            ("zero_speed_thresh", q, 1, 2, {"speed_threshold_rad_s": 0.0}, "invalid stop measurement parameters"),
            ("neg_speed_thresh", q, 1, 2, {"speed_threshold_rad_s": -0.1}, "invalid stop measurement parameters"),
            ("nan_speed_thresh", q, 1, 2, {"speed_threshold_rad_s": float("nan")}, "invalid stop measurement parameters"),
            ("bool_speed_thresh", q, 1, 2, {"speed_threshold_rad_s": True}, "invalid stop measurement parameters"),
            ("zero_max_ms", q, 1, 2, {"max_stop_ms": 0.0}, "invalid stop measurement parameters"),
            ("nan_max_ms", q, 1, 2, {"max_stop_ms": float("nan")}, "invalid stop measurement parameters"),
            ("bool_max_ms", q, 1, 2, {"max_stop_ms": False}, "invalid stop measurement parameters"),
        ):
            with self.subTest(case=name), self.assertRaisesRegex(ValueError, pat):
                pp.measure_estop_stop(obs_list, seq, gen, **kw)

class PickPlanTests(unittest.TestCase):
    def test_pick_plan_matches_measured_vectors_and_rejects_bad_speed(self):
        # URDF and MJCF cap wrist_flex at 1.65806 rad (95 deg to 5 decimals), so 1.6581 rounds down to 1.65806.
        j = pp.JOINTS
        expected = [
            ("home", dict(zip(j, (0.0, -0.6, 0.0, 1.6, 1.5844, 1.0), strict=True))),
            ("pre_grasp", dict(zip(j, (0.0652, -0.11, 0.0174, 1.65806, 1.5844, 1.0), strict=True))),
            ("grasp", dict(zip(j, (0.0652, -0.0596, 0.4099, 1.2205, 1.5844, 1.0), strict=True))),
            ("close", {"gripper": 0.0}),
            ("lift", dict(zip(j, (0.0652, -0.1283, 0.0004, 1.65806, 1.5844, 0.0), strict=True))),
            ("carry", dict(zip(j, (0.5615, 0.0808, -0.2484, 1.65806, 1.5844, 0.0), strict=True))),
            ("place", dict(zip(j, (0.5615, 0.1481, 0.1266, 1.2962, 1.5844, 0.0), strict=True))),
            ("open", {"gripper": 1.0}),
            ("retreat", dict(zip(j, (0.5615, 0.0808, -0.2484, 1.65806, 1.5844, 1.0), strict=True))),
        ]
        for speed in (0.5, 0.25):
            plan = pp.build_pick_plan(speed)
            self.assertEqual([(lbl, {k: v["position"] for k, v in tgt.items()}) for lbl, tgt in plan], expected)
            for lbl, tgt in plan:
                if lbl in ("close", "open"):
                    self.assertEqual(set(tgt), {"gripper"})
                for goal in tgt.values():
                    self.assertEqual(goal["speed"], speed)
        for bad in (0.0, -0.5, float("nan"), float("inf"), True, False):
            with self.subTest(speed=bad), self.assertRaisesRegex(ValueError, "speed must be positive and finite"):
                pp.build_pick_plan(bad)

class BodyAndLookValidationTests(unittest.TestCase):
    def test_verify_body_document_returns_limits_and_rejects_invalid_arms(self):
        body = _valid_body()
        body["differences"] = [{"camera": "extra", "kind": "camera_not_in_card"}]
        expected = {n: (round(-2.0 - 0.1 * i, 2), round(1.5 + 0.1 * i, 2), float(8.0 + i)) for i, n in enumerate(pp.JOINTS)}
        self.assertEqual(pp.verify_body_document(body), expected)
        for name, mutate, pat in (
            ("body_not_dict", lambda _: "bad", "confirmation status"),
            ("conf_not_dict", lambda b: b.__setitem__("confirmation", "confirmed_by_release") or b, "confirmation status"),
            ("unconfirmed", lambda b: b["confirmation"].__setitem__("status", "unconfirmed") or b, "confirmation status"),
            ("wrong_joint_count", lambda b: b["joints"].pop() and b, "6 joints with complete limits"),
            ("limits_missing", lambda b: b.pop("limits") and b, "6 joints with complete limits"),
            ("limits_incomplete", lambda b: b["limits"].__setitem__("complete", False) or b, "6 joints with complete limits"),
            ("diffs_not_list", lambda b: b.__setitem__("differences", {}) or b, "6 joints with complete limits"),
            ("joint_diff", lambda b: b.__setitem__("differences", [{"joint": "gripper", "kind": "mismatch"}]) or b, "joint differences"),
            ("joint_not_dict", lambda b: b["joints"].__setitem__(0, "bad") or b, "missing or non-finite limits"),
            ("pos_not_dict", lambda b: b["joints"][0].__setitem__("position", "bad") or b, "missing or non-finite limits"),
            ("lower_none", lambda b: b["joints"][0]["position"].__setitem__("lower", None) or b, "missing or non-finite limits"),
            ("upper_none", lambda b: b["joints"][0]["position"].__setitem__("upper", None) or b, "missing or non-finite limits"),
            ("lower_ge_upper", lambda b: b["joints"][0]["position"].__setitem__("lower", 2.0) or b, "missing or non-finite limits"),
            ("speed_max_missing", lambda b: b["joints"][0]["speed"].pop("max") and b, "missing or non-finite limits"),
            ("speed_max_nan", lambda b: b["joints"][0]["speed"].__setitem__("max", float("nan")) or b, "missing or non-finite limits"),
            ("speed_max_inf", lambda b: b["joints"][0]["speed"].__setitem__("max", float("inf")) or b, "missing or non-finite limits"),
            ("speed_max_zero", lambda b: b["joints"][0]["speed"].__setitem__("max", 0.0) or b, "missing or non-finite limits"),
            ("unknown_joint", lambda b: b["joints"][0].__setitem__("name", "other") or b, "do not match"),
            ("duplicate_joint", lambda b: b["joints"][-1].__setitem__("name", pp.JOINTS[0]) or b, "duplicate joint"),
        ):
            with self.subTest(case=name), self.assertRaisesRegex(ValueError, pat):
                pp.verify_body_document(mutate(_valid_body()))

    def test_verify_look_response_checks_ihdr_and_error_arms(self):
        for cam, w, h in (("front", 640, 480), ("wrist", 320, 240)):
            reply, meta, png = _look_reply(camera=cam, width=w, height=h)
            self.assertEqual(pp.verify_look_response(reply, cam), (meta, png))
        ok, meta, _ = _look_reply()
        truncated, wrong_dims = pp.PNG_SIGNATURE + b"\x00\x00\x00\x00IEND", _png(320, 240)
        for name, bad, pat in (
            ("is_error", {"isError": True, "content": ok["content"]}, "invalid look response"),
            ("not_dict", "bad", "invalid look response"),
            ("one_block", {"content": [ok["content"][0]]}, "invalid look response"),
            ("swapped_blocks", {"content": [ok["content"][1], ok["content"][0]]}, "text JSON then image/png"),
            ("wrong_image_mime", _look_reply(img_mime="image/jpeg")[0], "text JSON then image/png"),
            ("bad_json_text", {"content": [{"type": "text", "text": "{"}, ok["content"][1]]}, "invalid look payload"),
            ("bad_base64", _look_reply(raw_b64="not-base64!!!")[0], "invalid look payload"),
            ("wrong_camera", _look_reply(camera="wrist")[0], "unexpected look metadata"),
            ("wrong_meta_mime", _look_reply(meta_over={"mime_type": "image/jpeg"})[0], "unexpected look metadata"),
            ("zero_width", _look_reply(meta_over={"width": 0})[0], "unexpected look metadata"),
            ("missing_height", _look_reply(meta_over={"height": None})[0], "unexpected look metadata"),
            ("bool_height", _look_reply(meta_over={"height": True})[0], "unexpected look metadata"),
            ("uppercase_sha", _look_reply(meta_over={"sha256": meta["sha256"].upper()})[0], "unexpected look metadata"),
            ("short_sha", _look_reply(meta_over={"sha256": meta["sha256"][:32]})[0], "unexpected look metadata"),
            ("sha_mismatch", _look_reply(meta_over={"sha256": "f" * 64})[0], "signature or sha256"),
            ("bad_png_sig", _look_reply(png=b"not-a-png")[0], "signature or sha256"),
            ("missing_ihdr", _look_reply(png=truncated)[0], "IHDR dimensions"),
            ("ihdr_dim_mismatch", _look_reply(png=wrong_dims, meta_over={"width": 640, "height": 480, "sha256": hashlib.sha256(wrong_dims).hexdigest()})[0], "IHDR dimensions"),
        ):
            with self.subTest(case=name), self.assertRaisesRegex(ValueError, pat):
                pp.verify_look_response(bad, "front")

    def test_extract_bag_and_resolve_receipts_paths(self):
        ws = Path("/tmp/Robot Demo/rcp_so101")
        lines = ["recording written to recordings/old.mcap", "\x1b[32mrecording written to recordings/sim_20261129T000000Z.mcap\x1b[0m"]
        self.assertEqual(pp.extract_bag_path(lines, ws), ws / "recordings/sim_20261129T000000Z.mcap")
        self.assertEqual(pp.extract_bag_path(["recording written to /abs/run.mcap"], ws), Path("/abs/run.mcap"))
        self.assertEqual(pp.resolve_receipts_path(ws), Path("/tmp/Robot Demo/rcp_so101/.cerulion/rcp/receipts.jsonl"))
        with self.assertRaisesRegex(ValueError, "recording written to"):
            pp.extract_bag_path(["no bag line"], ws)

class McpClientTests(unittest.IsolatedAsyncioTestCase):
    async def _with_client(self, on_write, body):
        proc, buf = _FakeProc(on_write), io.StringIO()
        client = pp.McpClient(proc, buf)
        try:
            await body(proc, client, buf)
        finally:
            if not proc.stdout.at_eof():
                proc.stdout.feed_eof()
            await client.pump

    async def test_overlapping_ids_notification_and_image_redaction(self):
        held = []
        def on_write(proc, msg):
            if "id" in msg:
                held.append(msg)
                if len(held) == 2:
                    proc.feed({"jsonrpc": "2.0", "id": held[1]["id"], "result": {"content": [{"type": "image", "data": "QUJDRA=="}]}})
                    proc.feed({"jsonrpc": "2.0", "id": held[0]["id"], "result": {"first": True}})
        async def run(proc, client, buf):
            self.assertIsNone(await client.request("notifications/initialized", {}, notify=True))
            self.assertNotIn("id", proc.sent[0])
            r1, r2 = await asyncio.gather(client.request("a", {}), client.request("b", {}))
            self.assertEqual((r1, r2["content"][0]["data"]), ({"first": True}, "QUJDRA=="))
            img_log = next(e for e in map(json.loads, buf.getvalue().splitlines()) if e["event"] == "response" and e["request_id"] == held[1]["id"])
            self.assertEqual(img_log["result"]["content"][0]["data"], "<image/png 8 b64 chars>")
            self.assertNotIn("QUJDRA==", buf.getvalue())
        await self._with_client(on_write, run)

    async def test_error_frame_timeout_and_closed_stdout(self):
        def on_write(proc, msg):
            if msg["method"] == "fail":
                proc.feed({"jsonrpc": "2.0", "id": msg["id"], "error": {"code": -32000, "message": "boom"}})
            elif msg["method"] == "eof":
                proc.stdout.feed_eof()
        async def run(_proc, client, buf):
            with self.assertRaisesRegex(RuntimeError, "MCP error on fail"):
                await client.request("fail", {})
            self.assertIn('"event": "rpc_error"', buf.getvalue())
            with self.assertRaises(asyncio.TimeoutError):
                await client.request("hang", {}, timeout=0.02)
            self.assertEqual(client.pending, {})
            with self.assertRaisesRegex(RuntimeError, "MCP stdout closed"):
                await client.request("eof", {})
        await self._with_client(on_write, run)

    async def test_call_tool_and_wait_tool_arms(self):
        t = lambda obj, err=False: {"isError": err, "content": [{"type": "text", "text": json.dumps(obj)}]}
        queue = [t({"error": {"code": "source_stale"}}, True), t({"ready": False}), t({"ready": True}), t({"error": {"code": "estopped"}}, True)]
        def on_write(proc, msg):
            proc.feed({"jsonrpc": "2.0", "id": msg["id"], "result": queue.pop(0) if queue else t({"error": {"code": "source_stale"}}, True)})
        async def run(_proc, client, _buf):
            data, raw = await client.wait_tool("state", {}, lambda d: d.get("ready") is True, timeout=2.0)
            self.assertEqual((data, raw.get("isError")), ({"ready": True}, False))
            with self.assertRaisesRegex(RuntimeError, "state failed"):
                await client.wait_tool("state", {}, lambda _: True, timeout=1.0)
            with self.assertRaisesRegex(TimeoutError, "look timed out"):
                await client.wait_tool("look", {"camera": "front"}, lambda _: True, timeout=0.08)
        await self._with_client(on_write, run)

class SummaryAssemblyTests(unittest.TestCase):
    def test_check_rcp_number_and_summary_assembly(self):
        self.assertEqual(pp.check_rcp_number({"capabilities": {"experimental": {"cerulion.rcp": {"number": 2}}}}), 2)
        for bad in (1, 3, None, True, "2"):
            with self.subTest(rcp_num=bad), self.assertRaisesRegex(RuntimeError, "expected cerulion.rcp number 2"):
                pp.check_rcp_number({"capabilities": {"experimental": {"cerulion.rcp": {"number": bad}}}})
        base = {"passed": False, "failed_checks": [], "rcp_number": 2, "pick_and_place": {"passed": True, "failed": []},
                "estop": {"passed": True, "failed": [], "move_outcome": "preempted"},
                "launcher_exit_code": 0, "receipts": {"exit_code": 0}, "resim": {"exit_code": 0, "passed": True}}
        code, summary = pp.assemble_summary(base)
        self.assertEqual((code, summary["passed"], summary["failed_checks"]), (0, True, []))
        fc, fs = pp.assemble_summary({
            **base, "pick_and_place": {"passed": False, "failed": ["jar_rise"]},
            "estop": {"passed": False, "failed": ["estop_stop_time"], "move_outcome": "completed"},
            "launcher_exit_code": 1, "receipts": {"exit_code": 2}, "resim": {"exit_code": 0, "passed": False},
        })
        self.assertEqual((fc, fs["passed"], fs["failed_checks"]), (1, False, ["jar_rise", "estop_stop_time", "estop_preempted", "launcher_exit_code", "verify_receipts", "resim_verify"]))
        ec, es = pp.fail_summary({"passed": False, "failed_checks": []}, "shutdown", RuntimeError("bad"), ["info ok", "Error: boom"])
        self.assertEqual((ec, es["passed"], es["failed_checks"], es["error"]), (1, False, ["shutdown"], "shutdown: bad (Error: boom)"))
        _, es2 = pp.fail_summary({"passed": False, "failed_checks": ["startup"]}, "startup", RuntimeError("x"), ["info only"])
        self.assertEqual((es2["failed_checks"], es2["error"]), (["startup"], "startup: x"))

    def test_verify_resim_report_coverage_arms(self):
        good = {
            "passed": True, "node_failures": [], "ticks_replayed": 500, "topics_checked": 3, "topics_passed": 3,
            "violations": [], "trace_divergence": None,
            "driver_inputs": {"input_topics": ["/so101/world/joint_state"]},
            "record_health": {"status": "present", "topics": {t: {"frames_recorded": 10} for t in pp.EXPECTED_RESIM_TOPICS}},
        }
        ok = pp.verify_resim_report(good)
        self.assertEqual((ok["passed"], ok["failed"], ok["missing_topics"]), (True, [], []))
        self.assertEqual(tuple(ok["verified_topics"]), pp.EXPECTED_RESIM_TOPICS)

        zero = {**good, "topics_checked": 0, "topics_passed": 0, "record_health": {"status": "present", "topics": {}}}
        z_res = pp.verify_resim_report(zero)
        self.assertEqual((z_res["passed"], z_res["failed"]), (False, ["resim_topics_count", "resim_missing_topics"]))

        miss_topics = {t: {"frames_recorded": 10} for t in pp.EXPECTED_RESIM_TOPICS[1:]}
        for name, doc, want_failed, want_missing in (
            ("missing_topic", {**good, "topics_checked": 2, "topics_passed": 2, "record_health": {"status": "present", "topics": miss_topics}},
             ["resim_topics_count", "resim_missing_topics"], ["/so101/rcp/outcome"]),
            ("zero_recorded_frames", {**good, "record_health": {"status": "present", "topics": {**good["record_health"]["topics"], "/so101/rcp/outcome": {"frames_recorded": 0}}}},
             ["resim_missing_topics"], ["/so101/rcp/outcome"]),
            ("excluded_as_driver_input", {**good, "driver_inputs": {"input_topics": ["/so101/rcp/outcome"]}},
             ["resim_missing_topics"], ["/so101/rcp/outcome"]),
            ("declined_comparison", {**good, "topics_passed": 2, "declined_frame_comparisons": [{"topic": "/so101/rcp/outcome"}]},
             ["resim_passed", "resim_topics_count"], []),
            ("zero_ticks", {**good, "ticks_replayed": 0}, ["resim_ticks"], []),
        ):
            with self.subTest(case=name):
                res = pp.verify_resim_report(doc)
                self.assertEqual((res["passed"], res["failed"], res["missing_topics"]), (False, want_failed, want_missing))
        with self.assertRaisesRegex(ValueError, "malformed resim report"):
            pp.verify_resim_report("bad")

class BinaryResolutionAndStartupTests(unittest.TestCase):
    def test_resolve_binaries_order_and_launcher_env(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td).resolve()
            for sub in ("cli_arg", "cli_env", "cli_path", "rcpd_arg", "rcpd_env", "rcpd_path", "solo_cli"):
                (root / sub).mkdir()
            def mk(rel):
                p = root / rel
                p.write_text("#!/bin/sh\n", encoding="utf-8")
                return p
            cli_a, sib_a = mk("cli_arg/cerulion"), mk("cli_arg/cerulion-rcpd")
            cli_e, sib_e = mk("cli_env/cerulion"), mk("cli_env/cerulion-rcpd")
            cli_p, cli_solo = mk("cli_path/cerulion"), mk("solo_cli/cerulion")
            rcpd_a, rcpd_e, rcpd_p = mk("rcpd_arg/cerulion-rcpd"), mk("rcpd_env/cerulion-rcpd"), mk("rcpd_path/cerulion-rcpd")
            which_both = lambda n: str({"cerulion": cli_p, "cerulion-rcpd": rcpd_p}.get(n) or "") or None

            c, r, pass_env = pp.resolve_binaries(str(cli_a), str(rcpd_a), {"CERULION_BIN": str(cli_e), "CERULION_RCPD_BIN": str(rcpd_e)}, which_both)
            self.assertEqual((c, r, pass_env), (cli_a, rcpd_a, True))
            self.assertEqual(pp.build_launcher_env({}, r, pass_env), {"CERULION_RCP": "2", "CERULION_RCPD_BIN": str(rcpd_a)})

            c, r, pass_env = pp.resolve_binaries(None, None, {"CERULION_BIN": str(cli_e), "CERULION_RCPD_BIN": str(rcpd_e)}, which_both)
            self.assertEqual((c, r, pass_env), (cli_e, rcpd_e, False))

            c, r, pass_env = pp.resolve_binaries(str(cli_a), None, {}, which_both)
            self.assertEqual((c, r, pass_env), (cli_a, sib_a, False))
            self.assertNotIn("CERULION_RCPD_BIN", pp.build_launcher_env({}, r, pass_env))

            c, r, pass_env = pp.resolve_binaries(str(cli_solo), None, {}, which_both)
            self.assertEqual((c, r, pass_env), (cli_solo, rcpd_p, True))
            self.assertEqual(pp.build_launcher_env({}, r, pass_env)["CERULION_RCPD_BIN"], str(rcpd_p))
            self.assertTrue(Path(pp.build_launcher_env({}, r, pass_env)["CERULION_RCPD_BIN"]).is_absolute())

            with self.assertRaisesRegex(FileNotFoundError, "cerulion-rcpd"):
                pp.resolve_binaries(str(cli_a), str(root / "missing-rcpd"), {}, which_both)
            with self.assertRaisesRegex(FileNotFoundError, "cerulion-rcpd"):
                pp.resolve_binaries(str(cli_solo), None, {}, lambda _: None)
            with self.assertRaisesRegex(FileNotFoundError, "cerulion"):
                pp.resolve_binaries(None, None, {}, lambda _: None)

    def test_startup_failures_emit_json_summary_and_exit_1(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td).resolve()
            cli, rcpd = root / "cerulion", root / "cerulion-rcpd"
            cli.write_text("#!/bin/sh\n", encoding="utf-8")
            rcpd.write_text("#!/bin/sh\n", encoding="utf-8")
            blocker = root / "not-a-dir"
            blocker.write_text("file", encoding="utf-8")
            for name, argv, err_pat in (
                ("missing_cerulion", ["--cerulion", str(root / "missing-cli"), "--out-dir", str(root / "o1")], "cerulion"),
                ("missing_rcpd", ["--cerulion", str(cli), "--rcpd", str(root / "missing-rcpd"), "--out-dir", str(root / "o2")], "cerulion-rcpd"),
                ("unwritable_out_dir", ["--cerulion", str(cli), "--rcpd", str(rcpd), "--out-dir", str(blocker)], "startup:"),
            ):
                with self.subTest(case=name):
                    out_buf, err_buf = io.StringIO(), io.StringIO()
                    with redirect_stdout(out_buf), redirect_stderr(err_buf):
                        code = pp.main(argv)
                    lines = out_buf.getvalue().splitlines()
                    self.assertEqual((code, len(lines)), (1, 1))
                    doc = json.loads(lines[0])
                    self.assertEqual((doc["passed"], doc["failed_checks"]), (False, ["startup"]))
                    self.assertRegex(doc["error"], err_pat)
                    self.assertNotIn("Traceback", out_buf.getvalue() + err_buf.getvalue())

if __name__ == "__main__":
    unittest.main()
