"""Hand-written oracle tests for llm_trial.py.

Run from the workspace root:
    python3 -B -I -m unittest discover -s tools -p "test_llm_trial.py" -v
"""

import argparse
import asyncio
import fcntl
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import tomllib
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import llm_trial  # noqa: E402

UPRIGHT = (1.0, 0.0, 0.0, 0.0)
NS = 1_000_000_000
END_NS = 3 * NS
PLATE_XY = (0.2, -0.25)

def _about_x(deg):
    half = math.radians(deg) / 2.0
    return (math.cos(half), math.sin(half), 0.0, 0.0)

def _sample(ts_ns, jar, jar_quat=UPRIGHT, plate=(PLATE_XY[0], PLATE_XY[1], 0.0), plate_quat=UPRIGHT, mug=(0.0, 0.0, 0.0)):
    objects = {"spice_jar": {"pos": tuple(jar), "quat": tuple(jar_quat)}, "plate": {"pos": tuple(plate), "quat": tuple(plate_quat)}}
    if mug is not None:
        objects["mug"] = {"pos": tuple(mug), "quat": UPRIGHT}
    return {"sim_time_ns": ts_ns, "objects": objects}

def _run(jar_final=(0.24, -0.25, 0.012), jar_quat=UPRIGHT, plate_quat=UPRIGHT, peak=0.06, rest_ns=NS // 2,
         wobble=0.0, mug_final=(0.0, 0.0, 0.0)):
    """Jar starts at z 0, rises to `peak`, then rests at `jar_final` for `rest_ns` before the last sample."""
    start = (0.22, -0.002, 0.0)
    lifted = (0.22, -0.1, peak)
    shaken = (jar_final[0] + wobble, jar_final[1], jar_final[2])
    return [
        _sample(0, start),
        _sample(NS // 2, lifted),
        _sample(END_NS - rest_ns, jar_final, jar_quat, plate_quat=plate_quat),
        _sample(END_NS - rest_ns // 2, shaken, jar_quat, plate_quat=plate_quat),
        _sample(END_NS, jar_final, jar_quat, plate_quat=plate_quat, mug=mug_final),
    ]

def _gripper(position):
    return [{"joints": {"gripper": {"position": position}}}]

OPEN = _gripper(1.0)

def _failed(truth, obs=OPEN):
    return llm_trial.judge(truth, obs)["failed"]


class JudgeTest(unittest.TestCase):
    def test_full_pass_reports_exact_measurements(self):
        r = llm_trial.judge(_run(), OPEN)
        self.assertEqual(r, {
            "passed": True, "failed": [], "truth_samples": 5,
            "jar_start": [0.22, -0.002, 0.0], "jar_final": [0.24, -0.25, 0.012], "plate_final": [0.2, -0.25, 0.0],
            "jar_lift_m": 0.06, "jar_plate_offset_m": 0.04, "jar_plate_dz_m": 0.012,
            "jar_tilt_deg": 0.0, "plate_tilt_deg": 0.0, "rest_drift_m": 0.0, "rest_rotation_deg": 0.0,
            "final_gripper_rad": 1.0, "mug_moved_m": 0.0,
        })

    def test_a_spinning_upright_jar_with_no_translation_is_not_at_rest(self):
        frames = _run()
        frames[-2]["objects"][llm_trial.JAR]["quat"] = (math.sqrt(0.5), 0., 0., math.sqrt(0.5))
        result = llm_trial.judge(frames, OPEN)
        self.assertEqual(result["failed"], ["jar_at_rest"])
        self.assertEqual(result["jar_tilt_deg"], 0.)
        self.assertEqual(result["rest_drift_m"], 0.)
        self.assertEqual(result["rest_rotation_deg"], 90.)

    def test_same_input_judges_to_equal_dicts(self):
        truth = _run(wobble=0.001)
        self.assertEqual(llm_trial.judge(truth, OPEN), llm_trial.judge(truth, OPEN))

    def test_judge_does_not_change_its_inputs(self):
        truth, obs = _run(), _gripper(1.0)
        before = json.dumps([truth, obs], sort_keys=True)
        llm_trial.judge(truth, obs)
        self.assertEqual(json.dumps([truth, obs], sort_keys=True), before)

    def test_jar_never_raised_fails_jar_lifted(self):
        self.assertEqual(_failed(_run(peak=0.029)), ["jar_lifted"])

    def test_jar_raised_just_over_the_minimum_passes(self):
        self.assertEqual(_failed(_run(peak=0.031)), [])

    def test_jar_resting_off_the_plate_fails_jar_over_plate(self):
        self.assertEqual(_failed(_run(jar_final=(0.2 + 0.066, -0.25, 0.012))), ["jar_over_plate"])

    def test_jar_just_inside_the_plate_offset_passes(self):
        self.assertEqual(_failed(_run(jar_final=(0.2 + 0.064, -0.25, 0.012))), [])

    def test_plate_offset_combines_both_horizontal_axes(self):
        inside = _run(jar_final=(0.2 + 0.0389, -0.25 + 0.052, 0.012))
        outside = _run(jar_final=(0.2 + 0.0391, -0.25 + 0.052, 0.012))
        self.assertEqual(_failed(inside), [])
        self.assertEqual(_failed(outside), ["jar_over_plate"])

    def test_jar_resting_on_the_plate_surface_fails_jar_on_plate_height(self):
        self.assertEqual(_failed(_run(jar_final=(0.24, -0.25, 0.0025))), ["jar_on_plate_height"])

    def test_jar_hovering_above_the_plate_fails_jar_on_plate_height(self):
        self.assertEqual(_failed(_run(jar_final=(0.24, -0.25, 0.0205))), ["jar_on_plate_height"])

    def test_jar_height_just_inside_both_limits_passes(self):
        self.assertEqual(_failed(_run(jar_final=(0.24, -0.25, 0.0035))), [])
        self.assertEqual(_failed(_run(jar_final=(0.24, -0.25, 0.0195))), [])

    def test_height_is_relative_to_the_plate_not_the_floor(self):
        truth = _run()
        for s in truth[2:]:
            s["objects"]["plate"]["pos"] = (0.2, -0.25, 0.05)
        self.assertEqual(_failed(truth), ["jar_on_plate_height"])

    def test_jar_tipped_over_fails_jar_upright(self):
        self.assertEqual(_failed(_run(jar_quat=_about_x(15.5))), ["jar_upright"])

    def test_jar_lying_on_its_side_fails_jar_upright(self):
        self.assertEqual(_failed(_run(jar_quat=_about_x(90.0))), ["jar_upright"])

    def test_jar_tilted_just_inside_the_limit_passes(self):
        self.assertEqual(_failed(_run(jar_quat=_about_x(14.5))), [])

    def test_jar_tilt_is_reported_in_degrees(self):
        self.assertEqual(llm_trial.judge(_run(jar_quat=_about_x(10.0)), OPEN)["jar_tilt_deg"], 10.0)

    def test_jar_still_moving_fails_jar_at_rest(self):
        r = llm_trial.judge(_run(wobble=0.003), OPEN)
        self.assertEqual(r["failed"], ["jar_at_rest"])
        self.assertEqual(r["rest_drift_m"], 0.003)

    def test_jar_drifting_just_inside_the_limit_passes(self):
        self.assertEqual(_failed(_run(wobble=0.0015)), [])

    def test_rest_window_shorter_than_eighty_percent_fails_jar_at_rest(self):
        # 0.39 s of still jar is under 0.8 * 0.5 s = 0.4 s even though the jar did not move.
        self.assertEqual(_failed(_run(rest_ns=390_000_000)), ["jar_at_rest"])

    def test_rest_window_just_over_eighty_percent_passes(self):
        self.assertEqual(_failed(_run(rest_ns=410_000_000)), [])

    def test_gripper_closed_fails_gripper_open(self):
        self.assertEqual(_failed(_run(), _gripper(0.4)), ["gripper_open"])

    def test_gripper_just_open_passes(self):
        self.assertEqual(_failed(_run(), _gripper(0.6)), [])

    def test_no_observations_fails_gripper_open(self):
        r = llm_trial.judge(_run(), [])
        self.assertEqual(r["failed"], ["gripper_open"])
        self.assertIsNone(r["final_gripper_rad"])

    def test_observation_without_gripper_joint_fails_gripper_open(self):
        self.assertEqual(_failed(_run(), [{"joints": {"shoulder_pan": {"position": 1.0}}}]), ["gripper_open"])
        self.assertEqual(_failed(_run(), [{"joints": None}]), ["gripper_open"])
        self.assertEqual(_failed(_run(), [{}]), ["gripper_open"])

    def test_gripper_reading_that_is_not_a_number_fails_gripper_open(self):
        for bad in ("1.0", None, [1.0], float("nan"), float("inf"), True):
            with self.subTest(bad=bad):
                self.assertEqual(_failed(_run(), _gripper(bad)), ["gripper_open"])

    def test_only_the_last_observation_decides_the_gripper(self):
        self.assertEqual(_failed(_run(), _gripper(0.0) + _gripper(1.0)), [])
        self.assertEqual(_failed(_run(), _gripper(1.0) + _gripper(0.0)), ["gripper_open"])

    def test_plate_knocked_over_fails_plate_upright(self):
        self.assertEqual(_failed(_run(plate_quat=_about_x(12.0))), ["plate_upright"])

    def test_plate_tilted_just_inside_the_limit_passes(self):
        self.assertEqual(_failed(_run(plate_quat=_about_x(8.0))), [])

    def test_several_failures_are_listed_in_check_order(self):
        truth = _run(peak=0.01, jar_final=(0.4, -0.25, 0.0), jar_quat=_about_x(40.0), plate_quat=_about_x(30.0))
        self.assertEqual(_failed(truth, _gripper(0.0)), [
            "jar_lifted", "jar_over_plate", "jar_on_plate_height", "jar_upright", "gripper_open", "plate_upright",
        ])

    def test_no_truth_samples_fails_truth_samples(self):
        self.assertEqual(llm_trial.judge([], OPEN), {"passed": False, "failed": ["truth_samples"], "truth_samples": 0})

    def test_one_truth_sample_fails_truth_samples(self):
        self.assertEqual(llm_trial.judge(_run()[:1], OPEN), {"passed": False, "failed": ["truth_samples"], "truth_samples": 1})

    def test_missing_plate_in_the_last_sample_fails_truth_objects(self):
        truth = _run()
        del truth[-1]["objects"]["plate"]
        self.assertEqual(llm_trial.judge(truth, OPEN), {"passed": False, "failed": ["truth_objects"], "truth_samples": 5})

    def test_missing_jar_in_the_first_sample_fails_truth_objects(self):
        truth = _run()
        del truth[0]["objects"]["spice_jar"]
        self.assertEqual(_failed(truth), ["truth_objects"])

    def test_mug_displacement_is_the_straight_line_distance(self):
        self.assertEqual(llm_trial.judge(_run(mug_final=(0.03, 0.04, 0.0)), OPEN)["mug_moved_m"], 0.05)

    def test_missing_mug_reports_no_displacement_and_still_passes(self):
        truth = _run()
        for s in truth:
            del s["objects"]["mug"]
        r = llm_trial.judge(truth, OPEN)
        self.assertIsNone(r["mug_moved_m"])
        self.assertTrue(r["passed"])


class WilsonTest(unittest.TestCase):
    # Wilson score, z = 1.96, z^2 = 3.8416: (p + z^2/2n +- z*sqrt(p(1-p)/n + z^2/4n^2)) / (1 + z^2/n)
    def test_no_passes_in_one_trial(self):
        # lower = 0, upper = 3.8416 / 4.8416 = 0.79347
        self.assertEqual(llm_trial.wilson(0, 1), (0.0, 0.793))

    def test_one_pass_in_one_trial(self):
        # lower = 1 / 4.8416 = 0.20654, upper = 1
        self.assertEqual(llm_trial.wilson(1, 1), (0.207, 1.0))

    def test_four_passes_in_five_trials(self):
        # den 1.76832, centre 1.18416 / 1.76832 = 0.66967, half 1.96 * 0.26536 / 1.76832 = 0.29412
        self.assertEqual(llm_trial.wilson(4, 5), (0.376, 0.964))

    def test_five_passes_in_five_trials(self):
        # lower = 5 / 8.8416 = 0.56551, upper = 1
        self.assertEqual(llm_trial.wilson(5, 5), (0.566, 1.0))

    def test_no_trials_gives_the_whole_range(self):
        self.assertEqual(llm_trial.wilson(0, 0), (0.0, 1.0))

    def test_bounds_stay_inside_zero_and_one(self):
        for passes, n in ((0, 1), (1, 1), (0, 20), (20, 20)):
            lo, hi = llm_trial.wilson(passes, n)
            self.assertTrue(0.0 <= lo <= hi <= 1.0, (passes, n, lo, hi))

    def test_same_input_gives_the_same_interval(self):
        self.assertEqual(llm_trial.wilson(3, 7), llm_trial.wilson(3, 7))


class ParseObservationLineTest(unittest.TestCase):
    OBS = {"seq": 7, "joints": {"gripper": {"position": 1.0}}}

    @staticmethod
    def _line(doc):
        return "data: " + json.dumps(json.dumps(doc))

    def test_data_line_returns_the_decoded_dict(self):
        self.assertEqual(llm_trial.parse_observation_line(self._line(self.OBS) + "\n"), self.OBS)

    def test_ansi_colour_codes_are_ignored(self):
        line = "\x1b[2mdata:\x1b[0m " + json.dumps(json.dumps(self.OBS)) + "\x1b[0m\n"
        self.assertEqual(llm_trial.parse_observation_line(line), self.OBS)

    def test_line_that_is_not_data_returns_none(self):
        for line in ("", "\n", "topic /so101/rcp/observation", "type: Observation", "\x1b[32mINFO\x1b[0m started"):
            with self.subTest(line=line):
                self.assertIsNone(llm_trial.parse_observation_line(line))

    def test_data_that_decodes_to_a_list_returns_none(self):
        self.assertIsNone(llm_trial.parse_observation_line(self._line([1, 2])))

    def test_malformed_inner_json_raises_value_error(self):
        with self.assertRaises(ValueError):
            llm_trial.parse_observation_line('data: "{not json"')

    def test_data_that_is_not_a_quoted_string_raises_value_error(self):
        for line in ("data: not-json", "data:", "data: 5", 'data: "{\\"seq\\": "'):
            with self.subTest(line=line), self.assertRaises(ValueError):
                llm_trial.parse_observation_line(line)


class CleanEnvTest(unittest.TestCase):
    ENV = {
        "PATH": "/usr/bin", "HOME": "/home/u", "USER": "u", "TERM": "xterm",
        "ANTHROPIC_API_KEY": "sk-a", "ANTHROPIC_BASE_URL": "https://a.example", "OPENAI_API_KEY": "sk-o", "CODEX_HOME": "/c",
        "CLAUDE_CODE_SESSION_ID": "s", "AI_AGENT": "x", "AWS_SECRET_ACCESS_KEY": "k", "CERULION_RCP": "1",
    }

    def _clean(self, agent):
        with mock.patch.dict(os.environ, self.ENV, clear=True):
            return llm_trial.clean_env(agent)

    def test_claude_keeps_basics_and_its_own_credentials(self):
        self.assertEqual(self._clean("claude"), {
            "PATH": "/usr/bin", "HOME": "/home/u", "USER": "u", "TERM": "xterm",
            "ANTHROPIC_API_KEY": "sk-a", "ANTHROPIC_BASE_URL": "https://a.example", "CERULION_RCP": "2",
        })

    def test_claude_drops_session_markers_and_other_providers(self):
        env = self._clean("claude")
        for name in ("CLAUDE_CODE_SESSION_ID", "AI_AGENT", "OPENAI_API_KEY", "CODEX_HOME", "AWS_SECRET_ACCESS_KEY"):
            self.assertNotIn(name, env)

    def test_codex_drops_anthropic_variables(self):
        env = self._clean("codex")
        self.assertEqual(env, {
            "PATH": "/usr/bin", "HOME": "/home/u", "USER": "u", "TERM": "xterm",
            "OPENAI_API_KEY": "sk-o", "CODEX_HOME": "/c", "CERULION_RCP": "2",
        })

    def test_oracle_gets_basics_only(self):
        self.assertEqual(self._clean("oracle"), {"PATH": "/usr/bin", "HOME": "/home/u", "USER": "u", "TERM": "xterm", "CERULION_RCP": "2"})

    def test_empty_environment_still_sets_the_rcp_version(self):
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(llm_trial.clean_env("claude"), {"CERULION_RCP": "2"})

    def test_same_environment_gives_equal_results(self):
        self.assertEqual(self._clean("claude"), self._clean("claude"))


class AgentArgvTest(unittest.TestCase):
    SERVER = ["/bin/sh", "-c", 'exec "$0" rcp --sim --workspace "$1" 2>>"$2"', "/opt/bin/cerulion", "/work/space", "/tmp/launcher.log"]
    ENV = {"PATH": "/usr/bin", "ANTHROPIC_API_KEY": "sk-a", "CERULION_RCP": "2"}

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="llm-trial-test-"))
        self.addCleanup(shutil.rmtree, self.tmp, ignore_errors=True)

    def _args(self, agent, **over):
        base = dict(agent=agent, prompt="pick up the jar and put it on the plate", model="m-1", effort=None, max_turns=50)
        return argparse.Namespace(**(base | over))

    def test_server_command_runs_the_launcher_through_sh(self):
        got = llm_trial.server_command(Path("/opt/bin/cerulion"), Path("/work/space"), Path("/tmp/launcher.log"))
        self.assertEqual(got, self.SERVER)

    def test_claude_has_no_tools_and_only_the_robot_server(self):
        argv, _ = llm_trial.agent_argv(self._args("claude"), self.tmp, self.SERVER, self.ENV)
        self.assertEqual(argv[argv.index("--tools") + 1], "")
        self.assertIn("--strict-mcp-config", argv)
        self.assertEqual(argv[argv.index("--allowedTools") + 1], "mcp__robot")
        self.assertEqual(argv[argv.index("-p") + 1], "pick up the jar and put it on the plate")
        self.assertEqual(argv[argv.index("--mcp-config") + 1], str(self.tmp / "mcp.json"))
        self.assertEqual(argv[argv.index("--max-turns") + 1], "50")
        self.assertEqual(argv[argv.index("--model") + 1], "m-1")
        self.assertEqual(argv[argv.index("--setting-sources") + 1], "")
        self.assertNotIn("--effort", argv)

    def test_claude_writes_one_server_named_robot(self):
        llm_trial.agent_argv(self._args("claude"), self.tmp, self.SERVER, self.ENV)
        cfg = json.loads((self.tmp / "mcp.json").read_text(encoding="utf-8"))
        self.assertEqual(list(cfg), ["mcpServers"])
        self.assertEqual(list(cfg["mcpServers"]), ["robot"])
        robot = cfg["mcpServers"]["robot"]
        self.assertEqual(robot["command"], "/bin/sh")
        self.assertEqual(robot["args"], ["-c", 'exec "$0" rcp --sim --workspace "$1" 2>>"$2"', "/opt/bin/cerulion", "/work/space", "/tmp/launcher.log"])
        self.assertEqual(robot["env"], {"CERULION_RCP": "2"})

    def test_claude_config_dir_is_inside_the_trial_dir(self):
        _, env = llm_trial.agent_argv(self._args("claude"), self.tmp, self.SERVER, self.ENV)
        self.assertEqual(env["CLAUDE_CONFIG_DIR"], str(self.tmp / "claude-config"))
        self.assertTrue((self.tmp / "claude-config").is_dir())
        self.assertEqual(env["ANTHROPIC_API_KEY"], "sk-a")
        self.assertEqual(env["MCP_TIMEOUT"], "180000")
        self.assertEqual(env["MCP_TOOL_TIMEOUT"], "300000")

    def test_claude_does_not_change_the_env_it_is_given(self):
        env = dict(self.ENV)
        llm_trial.agent_argv(self._args("claude"), self.tmp, self.SERVER, env)
        self.assertEqual(env, self.ENV)

    def test_claude_effort_is_passed_when_set(self):
        argv, _ = llm_trial.agent_argv(self._args("claude", effort="high"), self.tmp, self.SERVER, self.ENV)
        self.assertEqual(argv[argv.index("--effort") + 1], "high")

    def test_claude_argv_is_deterministic(self):
        a = llm_trial.agent_argv(self._args("claude"), self.tmp, self.SERVER, self.ENV)
        b = llm_trial.agent_argv(self._args("claude"), self.tmp, self.SERVER, self.ENV)
        self.assertEqual(a, b)

    def test_codex_turns_off_the_shell_and_user_config(self):
        argv, env = llm_trial.agent_argv(self._args("codex"), self.tmp, self.SERVER, self.ENV)
        self.assertEqual(argv[:2], ["codex", "exec"])
        self.assertIn("--ignore-user-config", argv)
        pairs = list(zip(argv, argv[1:]))
        self.assertIn(("-c", "features.shell_tool=false"), pairs)
        self.assertIn(("-c", "features.unified_exec=false"), pairs)
        self.assertIn(("-c", 'mcp_servers.robot.default_tools_approval_mode="approve"'), pairs)
        self.assertEqual(argv[argv.index("-s") + 1], "read-only")
        self.assertEqual(env, self.ENV)

    def test_codex_prompt_is_the_last_argument(self):
        argv, _ = llm_trial.agent_argv(self._args("codex", prompt="--help me"), self.tmp, self.SERVER, self.ENV)
        self.assertEqual(argv[-1], "--help me")
        argv, _ = llm_trial.agent_argv(self._args("codex", effort="low"), self.tmp, self.SERVER, self.ENV)
        self.assertEqual(argv[-1], "pick up the jar and put it on the plate")
        self.assertIn(("-c", 'model_reasoning_effort="low"'), list(zip(argv, argv[1:])))

    def test_codex_registers_the_robot_server_with_the_sh_launcher(self):
        argv, _ = llm_trial.agent_argv(self._args("codex"), self.tmp, self.SERVER, self.ENV)
        overrides = [b for a, b in zip(argv, argv[1:]) if a == "-c"]
        self.assertIn('mcp_servers.robot.command="/bin/sh"', overrides)
        args_line = next(o for o in overrides if o.startswith("mcp_servers.robot.args="))
        self.assertEqual(json.loads(args_line.split("=", 1)[1]), self.SERVER[1:])

    def test_no_model_override_leaves_the_client_default(self):
        for agent, flag in (("claude", "--model"), ("codex", "-m")):
            args = llm_trial.parse_args(["--agent", agent, "--out", str(self.tmp)])
            argv, _ = llm_trial.agent_argv(args, self.tmp, self.SERVER, self.ENV)
            self.assertNotIn(flag, argv)

    def test_the_resolved_daemon_and_simulator_settings_reach_both_mcp_clients(self):
        settings = {"DISPLAY": ":2", "WAYLAND_DISPLAY": "wayland-1", "MUJOCO_GL": "egl",
                    "MUJOCO_WORLD_PYTHON": "/opt/sim/bin/python"}
        resolved = Path("/opt/cerulion/bin/cerulion-rcpd")
        expected = {**settings, "CERULION_RCP": "2", "CERULION_RCPD_BIN": str(resolved)}
        with mock.patch.dict(os.environ, {**settings, "CERULION_RCPD_BIN": "relative"}, clear=True):
            env = llm_trial.launcher_env("oracle", resolved)
        self.assertEqual(env, expected)
        llm_trial.agent_argv(self._args("claude"), self.tmp, self.SERVER, env)
        cfg = json.loads((self.tmp / "mcp.json").read_text(encoding="utf-8"))
        self.assertEqual(cfg["mcpServers"]["robot"]["env"], expected)
        argv, _ = llm_trial.agent_argv(self._args("codex"), self.tmp, self.SERVER, env)
        config = next(arg for arg in argv if arg.startswith("mcp_servers.robot.env="))
        self.assertEqual(tomllib.loads(config)["mcp_servers"]["robot"]["env"], expected)

    def test_unknown_agent_raises_value_error(self):
        with self.assertRaises(ValueError):
            llm_trial.agent_argv(self._args("gemini"), self.tmp, self.SERVER, self.ENV)


class SimLockTest(unittest.TestCase):
    def test_kernel_lock_is_exclusive_and_reused_after_exception(self):
        with tempfile.TemporaryDirectory() as folder:
            lock = Path(folder) / "sim.lock"
            with mock.patch.object(llm_trial, "SIM_LOCK", lock):
                with self.assertRaises(KeyboardInterrupt), llm_trial.simulation_lock():
                    inode = lock.stat().st_ino
                    with lock.open("a") as contender:
                        with self.assertRaises(BlockingIOError):
                            fcntl.flock(contender, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    raise KeyboardInterrupt
                with llm_trial.simulation_lock():
                    self.assertEqual(lock.stat().st_ino, inode)


class OracleClearTest(unittest.TestCase):
    def test_clear_is_sent_only_after_the_acked_generation_is_observed_latched(self):
        calls = []
        frames = iter([
            {"joints": dict.fromkeys(llm_trial.pp.JOINTS), "stop": {"latched": False, "generation": 4}},
            {"stop": {"latched": True, "generation": 4}},
            {"stop": {"latched": False, "generation": 5}},
            {"stop": {"latched": True, "generation": 5}},
            {"stop": {"latched": False, "generation": 5}},
        ])

        class Script:
            async def wait_tool(self, tool, args, ready, timeout):
                for frame in frames:
                    calls.append((tool, frame["stop"]))
                    if ready(frame):
                        return frame, {}
                raise AssertionError("tool accepted no observation")

            async def call_tool(self, tool, args):
                calls.append(tool)
                return {"outcome": "completed", "stop": {"latched": tool == "estop", "generation": 5}}, {}

        asyncio.run(llm_trial.clear_for_oracle(Script()))
        self.assertEqual(calls, [
            ("state", {"latched": False, "generation": 4}), "estop",
            ("state", {"latched": True, "generation": 4}),
            ("state", {"latched": False, "generation": 5}),
            ("state", {"latched": True, "generation": 5}), "estop_clear",
            ("state", {"latched": False, "generation": 5}),
        ])


class TrialOutcomeTest(unittest.TestCase):
    def test_an_invalid_trial_does_not_move_the_pass_rate_or_interval(self):
        invalid = llm_trial.trial_verdict(0, True, True, True)
        self.assertEqual(invalid, {"status": "invalid", "passed": False, "invalid_reason": "no_robot_tool_calls"})
        got = llm_trial.trial_counts([
            invalid, llm_trial.trial_verdict(1, True, True, True), llm_trial.trial_verdict(1, True, True, False),
        ])
        self.assertEqual(got, {"trials": 3, "valid_trials": 2, "invalid_trials": 1, "passes": 1,
                               "pass_rate": 0.5, "wilson95": (0.095, 0.905)})
        self.assertEqual(llm_trial.trial_counts([invalid]), {
            "trials": 1, "valid_trials": 0, "invalid_trials": 1, "passes": 0,
            "pass_rate": None, "wilson95": None,
        })

    def test_missing_recording_fails_unless_replay_was_explicitly_skipped(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for bag in (None, root / "unfinalized.mcap"):
                with self.subTest(bag=bag):
                    options = (Path(sys.executable), bag, root, root, {})
                    self.assertEqual(llm_trial.verify_resim(*options, skip=False), {
                        "resim_ok": False, "resim_error": "recording_missing",
                    })
                    self.assertEqual(llm_trial.verify_resim(*options, skip=True), {"resim_ok": None})
                    self.assertFalse((root / "resim.log").exists())

    def test_replay_must_compare_all_three_recorded_driver_outputs(self):
        with tempfile.TemporaryDirectory() as folder:
            report = Path(folder) / "resim.json"
            doc = {"passed": True, "ticks_replayed": 9, "topics_checked": 3, "topics_passed": 3,
                   "violations": [], "record_health": {"status": "present", "topics": {
                       "/so101/rcp/observation": {"frames_recorded": 3},
                       "/so101/rcp/outcome": {"frames_recorded": 2},
                   }}}
            report.write_text(json.dumps(doc), encoding="utf-8")
            partial = llm_trial.read_resim_report(report)
            self.assertFalse(partial["resim_ok"])
            self.assertEqual(partial["resim_failed"], ["resim_missing_topics"])
            topic = "/so101/world/joint_target"
            doc["record_health"]["topics"][topic] = {"frames_recorded": 9}
            report.write_text(json.dumps(doc), encoding="utf-8")
            complete = llm_trial.read_resim_report(report)
            self.assertTrue(complete["resim_ok"])
            self.assertIn(topic, complete["resim_verified_topics"])

    def test_unreadable_replay_report_cannot_verify(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(llm_trial.read_resim_report(Path(folder)), {
                "resim_ok": False, "resim_error": "report_unreadable",
            })

    def test_resume_uses_the_highest_number_even_with_gaps(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for name in ("trial-01", "trial-03", "trial-notes"):
                (root / name).mkdir()
            self.assertEqual(llm_trial.next_trial_index(root), 4)

    def test_only_robot_calls_make_a_client_trial_valid(self):
        with tempfile.TemporaryDirectory() as folder:
            log = Path(folder) / "agent.jsonl"
            self.assertEqual(llm_trial.summarize_agent_log("codex", log)["tool_call_total"], 0)
            for agent, rows, total in [
                ("codex", [
                    {"type": "item.completed", "item": {"id": "u", "type": "mcp_tool_call", "server": "other", "tool": "state"}},
                ], 0),
                ("codex", [
                    {"type": "item.started", "item": {"id": "a", "type": "mcp_tool_call", "server": "robot", "tool": "state"}},
                    {"type": "item.completed", "item": {"id": "a", "type": "mcp_tool_call", "server": "robot", "tool": "state"}},
                ], 1),
                ("claude", [
                    {"type": "assistant", "message": {"content": [{"type": "tool_use", "name": "Read"}]}},
                ], 0),
                ("oracle", [
                    {"event": "request", "method": "initialize"},
                    {"event": "request", "method": "tools/call", "params": {"name": "state"}},
                ], 1),
            ]:
                with self.subTest(agent=agent, total=total):
                    log.write_text("\n".join(map(json.dumps, rows)), encoding="utf-8")
                    self.assertEqual(llm_trial.summarize_agent_log(agent, log)["tool_call_total"], total)


class AgentCleanupTest(unittest.TestCase):
    def test_interrupt_reaps_the_owned_process_and_removes_its_scratch(self):
        with tempfile.TemporaryDirectory() as folder:
            trial = Path(folder)
            proc_ref = []
            scratch = []
            spawn = subprocess.Popen

            def start(*args, **kwargs):
                if "cwd" in kwargs:
                    scratch.append(Path(kwargs["cwd"]))
                return spawn(*args, **kwargs)

            def interrupted(proc, tracked, deadline):
                proc_ref.append(proc)
                raise KeyboardInterrupt

            with (mock.patch.object(llm_trial, "_wait_for_agent", side_effect=interrupted),
                  mock.patch.object(llm_trial.subprocess, "Popen", wraps=start)):
                with self.assertRaises(KeyboardInterrupt):
                    llm_trial._run_agent([sys.executable, "-c", "import signal; signal.pause()"],
                                         os.environ.copy(), trial, trial / "launcher.log", trial, 0)
            self.assertIsNotNone(proc_ref[0].poll())
            self.assertEqual(len(scratch), 1)
            self.assertFalse(scratch[0].exists())
            self.assertTrue((trial / "agent.jsonl").is_file())
            self.assertTrue((trial / "agent.stderr.log").is_file())


if __name__ == "__main__":
    unittest.main()
