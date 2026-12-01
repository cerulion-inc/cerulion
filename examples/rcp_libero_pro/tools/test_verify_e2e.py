"""Unit tests for pure helpers in verify_e2e.py and llm_trial.py."""

from __future__ import annotations

import argparse
import asyncio
import json
import os
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import llm_trial  # noqa: E402
import verify_e2e  # noqa: E402


class VerifyE2eHelperTests(unittest.TestCase):
    def test_parse_truth_line_strips_ansi_and_ignores_non_data_lines(self):
        payload = {"sim_time_ns": 50_000_000, "success": False, "cell_id": "pro_object_swap_t00_i00"}
        line = f"\x1b[32mdata:\x1b[0m {json.dumps(json.dumps(payload))}\n"
        self.assertEqual(verify_e2e.parse_truth_line(line), payload)
        self.assertIsNone(verify_e2e.parse_truth_line("topic: /world/truth\n"))
        self.assertIsNone(verify_e2e.parse_truth_line("data: 123\n"))

    def test_png_dimensions_parses_valid_ihdr_and_rejects_non_png(self):
        hdr = verify_e2e.PNG_SIG + struct.pack(">I4sII", 13, b"IHDR", 256, 256)
        self.assertEqual(verify_e2e.png_dimensions(hdr), (256, 256))
        with self.assertRaisesRegex(RuntimeError, "invalid PNG"):
            verify_e2e.png_dimensions(b"GIF89a" + b"\x00" * 20)

    def test_audit_mcp_isolation_rejects_truth_keys_and_all_scene_objects(self):
        truth = {"objects": {"alphabet_soup_1": {}, "cream_cheese_1": {}, "basket_1": {}}}
        verify_e2e.audit_mcp_isolation(['{"tool":"describe_robot"}'], truth)
        for leak in ("/world/truth", "start_state_sha256", "cream_cheese_1", "basket_1", '"goals"'):
            with self.subTest(leak=leak), self.assertRaisesRegex(RuntimeError, "wire-isolation"):
                verify_e2e.audit_mcp_isolation([f"prefix {leak} suffix"], truth)

    def test_verify_resim_report_checks_all_expected_driver_topics(self):
        good = {
            "passed": True,
            "ticks_replayed": 1000,
            "topics_checked": 3,
            "topics_passed": 3,
            "violations": [],
            "declined_frame_comparisons": [],
            "driver_inputs": {"input_topics": ["/libero/world/joint_state"]},
            "unmodelled_topics": [],
            "record_health": {
                "status": "present",
                "topics": {t: {"frames_recorded": 10} for t in verify_e2e.EXPECTED_RESIM_TOPICS},
            },
        }
        res = verify_e2e.verify_resim_report(good)
        self.assertEqual(res["verified_topics"], list(verify_e2e.EXPECTED_RESIM_TOPICS))

        missing_topic = json.loads(json.dumps(good))
        missing_topic["record_health"]["topics"]["/libero/rcp/outcome"]["frames_recorded"] = 0
        with self.assertRaisesRegex(RuntimeError, "resim_missing_topics"):
            verify_e2e.verify_resim_report(missing_topic)

        with_violation = json.loads(json.dumps(good))
        with_violation["violations"] = [{"topic": "/libero/rcp/outcome"}]
        with self.assertRaisesRegex(RuntimeError, "resim_passed"):
            verify_e2e.verify_resim_report(with_violation)

    def test_mcp_client_rejects_subsequent_requests_after_reader_eof(self):
        async def run():
            with tempfile.TemporaryDirectory() as tmp:
                proc = await asyncio.create_subprocess_exec(
                    sys.executable, "-c", "pass",
                    stdin=asyncio.subprocess.PIPE,
                    stdout=asyncio.subprocess.PIPE,
                )
                mcp = verify_e2e.McpClient(proc, Path(tmp) / "t.jsonl")
                try:
                    await mcp.pump
                    with self.assertRaisesRegex(RuntimeError, "MCP reader terminated"):
                        await mcp.request("tools/list", {}, timeout=1.0)
                finally:
                    await mcp.close()

        asyncio.run(run())


class LlmTrialHelperTests(unittest.TestCase):
    def test_cell_language_resolves_known_cell_and_refuses_bad_or_out_of_range_ids(self):
        self.assertEqual(
            llm_trial.cell_language("pro_object_swap_t00_i00"),
            "Pick the alphabet soup and place it in the basket",
        )
        for bad in (
            "pro_object_swap_t99_i00",
            "pro_object_swap_t00_i99",
            "pro_object_swap_t00_i-1",
            "pro_object_swap_t00",
        ):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                llm_trial.cell_language(bad)

    def test_clean_env_strips_cross_provider_and_ambient_secrets(self):
        ambient = {
            "PATH": "/usr/bin",
            "OPENAI_API_KEY": "sk-openai-test",
            "ANTHROPIC_API_KEY": "sk-anthropic-test",
            "AWS_SECRET_ACCESS_KEY": "secret",
            "CERULION_LIBERO_DEPTH": "1",
        }
        with patch.dict(os.environ, ambient, clear=True):
            codex_env = llm_trial.clean_env("codex", "pro_object_swap_t00_i00", Path("/bin/rcpd"))
            claude_env = llm_trial.clean_env("claude", "pro_object_swap_t00_i00", Path("/bin/rcpd"))
        self.assertIn("OPENAI_API_KEY", codex_env)
        self.assertNotIn("ANTHROPIC_API_KEY", codex_env)
        self.assertNotIn("AWS_SECRET_ACCESS_KEY", codex_env)
        self.assertNotIn("CERULION_LIBERO_DEPTH", codex_env)
        self.assertEqual(codex_env["CERULION_RCP"], "2")

        self.assertIn("ANTHROPIC_API_KEY", claude_env)
        self.assertNotIn("OPENAI_API_KEY", claude_env)
        self.assertNotIn("AWS_SECRET_ACCESS_KEY", claude_env)

    def test_agent_argv_enforces_isolation_and_flags_for_both_agents(self):
        with tempfile.TemporaryDirectory() as tmp:
            trial_dir = Path(tmp)
            server = ["/bin/sh", "-c", 'exec "$0"', "/bin/cerulion"]
            env = {"CERULION_RCP": "2", "CERULION_RCPD_BIN": "/bin/rcpd", "CERULION_LIBERO_CELL": "pro_object_swap_t00_i00"}

            codex_args = argparse.Namespace(agent="codex", model=None, effort="low", max_turns=None)
            codex_cmd, _ = llm_trial.agent_argv(codex_args, "do task", trial_dir, server, env)
            self.assertIn("features.shell_tool=false", codex_cmd)
            self.assertIn("--ignore-user-config", codex_cmd)
            self.assertIn('model_reasoning_effort="low"', codex_cmd)
            self.assertEqual(codex_cmd[-1], "do task")

            bad_codex = argparse.Namespace(agent="codex", model=None, effort=None, max_turns=10)
            with self.assertRaisesRegex(ValueError, "--max-turns"):
                llm_trial.agent_argv(bad_codex, "do task", trial_dir, server, env)

            claude_args = argparse.Namespace(agent="claude", model="sonnet", effort="medium", max_turns=20)
            claude_cmd, claude_env = llm_trial.agent_argv(claude_args, "do task", trial_dir, server, env)
            self.assertIn("--strict-mcp-config", claude_cmd)
            self.assertIn("mcp__robot", claude_cmd)
            self.assertIn("--effort", claude_cmd)
            self.assertIn("medium", claude_cmd)
            self.assertTrue((trial_dir / "mcp.json").is_file())
            self.assertIn("CLAUDE_CONFIG_DIR", claude_env)

    def test_trial_passed_requires_clean_exit_no_timeout_and_verified_replay(self):
        base = {"timed_out": False, "agent_rc": 0, "final_success": True, "replay_error": None}
        self.assertTrue(llm_trial.trial_passed(base))
        for override in (
            {"timed_out": True},
            {"agent_rc": 1},
            {"final_success": False},
            {"replay_error": "bag missing"},
        ):
            with self.subTest(override=override):
                self.assertFalse(llm_trial.trial_passed({**base, **override}))

    def test_track_tree_and_kill_tracked_handle_reparenting_exec_and_pid_reuse(self):
        ps_initial = (
            "  100     1 Mon Nov 30 16:00:00 2026 /bin/sh -c codex\n"
            "  101   100 Mon Nov 30 16:00:01 2026 /bin/sh -c exec cerulion\n"
            "  102   101 Mon Nov 30 16:00:02 2026 cerulion graph run sim\n"
            "  200     1 Mon Nov 30 16:00:04 2026 unrelated_daemon\n"
        )
        tracked: dict[int, str] = {}
        llm_trial._track_tree(100, tracked, llm_trial._parse_ps_table(ps_initial))
        self.assertEqual(set(tracked), {101, 102})

        # Leader 100 exits, 101 is reparented to PID 1 and execs a different binary
        # while keeping its lstart, spawns 103, and PID 102 is recycled with a new start time.
        ps_after = (
            "  101     1 Mon Nov 30 16:00:01 2026 cerulion rcp --sim --workspace .\n"
            "  103   101 Mon Nov 30 16:00:09 2026 python world.py\n"
            "  102     1 Mon Nov 30 16:05:00 2026 other_proc\n"
            "  200     1 Mon Nov 30 16:00:04 2026 unrelated_daemon\n"
        )
        sent: list[tuple[int, int]] = []
        snaps = [llm_trial._parse_ps_table(ps_after), {}]

        def fake_ps():
            return snaps.pop(0) if snaps else {}

        with patch.object(llm_trial, "_ps_table", side_effect=fake_ps), \
                patch.object(llm_trial.os, "kill", side_effect=lambda p, s: sent.append((p, s))):
            killed = llm_trial._kill_tracked(tracked, pause_s=0.0)
        # 101 (reparented and exec'd to a new binary, same lstart) and 103 (spawned by 101)
        # are signalled; recycled 102 and unrelated 200 are untouched.
        self.assertEqual(killed, [101, 103])
        self.assertEqual({pid for pid, _ in sent}, {101, 103})

    def test_prepare_out_dir_and_safe_writes_refuse_symlinks_and_unsafe_dirs(self):
        import shutil
        import stat

        fresh = verify_e2e.prepare_out_dir(None, "rcp-libero-test-")
        try:
            st = os.lstat(fresh)
            self.assertTrue(stat.S_ISDIR(st.st_mode))
            self.assertEqual(stat.S_IMODE(st.st_mode), 0o700)
        finally:
            shutil.rmtree(fresh)

        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            real = base / "real"
            real.mkdir(mode=0o700)
            victim = base / "victim.txt"
            victim.write_bytes(b"keep-me\n")

            # Leaf symlink as --out-dir is refused.
            link_dir = base / "link_dir"
            link_dir.symlink_to(real)
            with self.assertRaisesRegex(RuntimeError, "symbolic link"):
                verify_e2e.prepare_out_dir(str(link_dir), "unused-")

            # Intermediate non-root symlink inside path is refused.
            with self.assertRaisesRegex(RuntimeError, "symbolic link"):
                verify_e2e.prepare_out_dir(str(link_dir / "nested"), "unused-")

            # World-writable existing --out-dir is refused.
            shared = base / "shared"
            shared.mkdir()
            os.chmod(shared, 0o777)
            with self.assertRaisesRegex(RuntimeError, "group- or world-writable"):
                verify_e2e.prepare_out_dir(str(shared), "unused-")

            # Planted symlink inside an otherwise valid output dir cannot overwrite/truncate target.
            planted = real / "sim_stderr.log"
            planted.symlink_to(victim)
            with self.assertRaisesRegex(RuntimeError, "symbolic link"):
                verify_e2e.write_bytes_safe(planted, b"")
            with self.assertRaisesRegex(RuntimeError, "symbolic link"):
                verify_e2e.open_no_follow(planted, "wb")
            self.assertEqual(victim.read_bytes(), b"keep-me\n")

            # Planted symlinked subdir (e.g. frames or claude-config) is refused.
            (real / "frames").symlink_to(base)
            with self.assertRaises(OSError):
                verify_e2e.ensure_private_subdir(real, "frames")

    def test_wait_for_supervised_shutdown_respects_full_budget_and_exits_early_when_done(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / "sim_stderr.log"
            log.write_text("", encoding="utf-8")
            start = "Mon Nov 30 16:00:01 2026"
            tracked = {101: start}

            # 1. Exits immediately once tracked descendants are gone.
            with patch.object(llm_trial, "_ps_table", return_value={}):
                self.assertTrue(llm_trial._wait_for_supervised_shutdown(dict(tracked), log, budget_s=60.0))

            # 2. Slow recording (25s > old 15s cap) stays within 60s budget until launcher exits.
            clock = [0.0]
            sleeps: list[float] = []

            def fake_mono():
                return clock[0]

            def fake_sleep(dt):
                sleeps.append(dt)
                clock[0] += dt
                if clock[0] >= 25.0:
                    log.write_text("recording written to /tmp/a.mcap\n", encoding="utf-8")

            def fake_ps():
                return {} if clock[0] >= 26.0 else {101: (1, start)}

            with patch.object(llm_trial.time, "monotonic", side_effect=fake_mono), \
                    patch.object(llm_trial.time, "sleep", side_effect=fake_sleep), \
                    patch.object(llm_trial, "_ps_table", side_effect=fake_ps):
                done = llm_trial._wait_for_supervised_shutdown(dict(tracked), log, budget_s=60.0, post_flush_grace_s=5.0, poll_s=1.0)
            self.assertTrue(done)
            self.assertGreaterEqual(clock[0], 26.0)
            self.assertLess(clock[0], 35.0)

            # 3. Stuck process after recording flush stops after post-flush grace (not full 60s).
            clock[0] = 0.0
            with patch.object(llm_trial.time, "monotonic", side_effect=fake_mono), \
                    patch.object(llm_trial.time, "sleep", side_effect=lambda dt: clock.__setitem__(0, clock[0] + dt)), \
                    patch.object(llm_trial, "_ps_table", return_value={101: (1, start)}):
                done = llm_trial._wait_for_supervised_shutdown(dict(tracked), log, budget_s=60.0, post_flush_grace_s=5.0, poll_s=1.0)
            self.assertFalse(done)
            self.assertAlmostEqual(clock[0], 5.0)


if __name__ == "__main__":
    unittest.main()
