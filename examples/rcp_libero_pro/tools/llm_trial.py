#!/usr/bin/env python3
"""Run a fair AI agent trial on one pinned LIBERO-PRO cell over RCP 2 stdio MCP.

The agent receives only the MCP server from `cerulion rcp --sim --workspace`
(default RGB-only) and the cell's BDDL language instruction. It runs in a
dedicated empty working directory outside the trial artifact directory, with no
shell, no files, and no access to `/world/truth`. Success is judged externally
from unmodified LIBERO-PRO `env.check_success()` on `/world/truth`.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
import verify_e2e as e2e  # noqa: E402

WORKSPACE = Path(__file__).resolve().parent.parent
SERVER = "robot"
CELL_ID_RE = re.compile(r"(pro_(?:goal|spatial|object|10)_(?:swap|task)_t[0-9]{2})_i([0-9]{2})")
KEEP_ENV = ("PATH", "HOME", "USER", "LOGNAME", "SHELL", "TMPDIR", "LANG", "LC_ALL", "TERM")
SIM_ENV = ("DISPLAY", "WAYLAND_DISPLAY", "MUJOCO_GL", "LIBERO_WORLD_PYTHON", "CERULION_LIBERO_CELL", "CERULION_LIBERO_BX")


def cell_language(cell_id: str) -> str:
    match = CELL_ID_RE.fullmatch(cell_id)
    if not match:
        raise ValueError(f"invalid cell ID: {cell_id!r}")
    prefix, index = match[1], int(match[2])
    catalog = json.loads((WORKSPACE / "scene/cells.json").read_text(encoding="utf-8"))
    for suite in catalog["suites"].values():
        for task in suite["tasks"]:
            if task["id_prefix"] == prefix:
                num_inits = task["num_inits"]
                if type(num_inits) is not int or not 0 <= index < num_inits:
                    raise ValueError(f"init index out of range for cell ID: {cell_id!r}")
                return str(task["language"])
    raise ValueError(f"unknown cell ID: {cell_id!r}")


def clean_env(agent: str, cell: str, rcpd: Path) -> dict[str, str]:
    keep = {k: v for k, v in os.environ.items() if k in KEEP_ENV + SIM_ENV}
    if agent == "claude":
        keep |= {k: v for k, v in os.environ.items() if k.startswith("ANTHROPIC_")}
    elif agent == "codex":
        keep |= {k: v for k, v in os.environ.items() if k.startswith(("OPENAI_", "CODEX_"))}
    return keep | {
        "CERULION_RCP": "2",
        "CERULION_RCPD_BIN": str(rcpd),
        "CERULION_LIBERO_CELL": cell,
    }


def server_command(cli: Path, stderr_log: Path) -> list[str]:
    return [
        "/bin/sh",
        "-c",
        'exec "$0" rcp --sim --workspace "$1" 2>>"$2"',
        str(cli),
        str(WORKSPACE),
        str(stderr_log),
    ]


def agent_argv(args: argparse.Namespace, prompt: str, trial_dir: Path, server: list[str], env: dict[str, str]) -> tuple[list[str], dict[str, str]]:
    server_env = {k: env[k] for k in ("CERULION_RCP", "CERULION_RCPD_BIN", "CERULION_LIBERO_CELL") + SIM_ENV if k in env}
    if args.agent == "claude":
        max_turns = 30 if args.max_turns is None else args.max_turns
        cfg = {"mcpServers": {SERVER: {"type": "stdio", "command": server[0], "args": server[1:], "env": server_env}}}
        (trial_dir / "mcp.json").write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
        config_dir = trial_dir / "claude-config"
        config_dir.mkdir(exist_ok=True)
        argv = [
            "claude", "-p", prompt, "--tools", "", "--strict-mcp-config",
            "--mcp-config", str(trial_dir / "mcp.json"), "--allowedTools", f"mcp__{SERVER}",
            "--setting-sources", "", "--output-format", "stream-json", "--verbose", "--no-session-persistence",
            "--max-turns", str(max_turns),
        ]
        if args.model:
            argv += ["--model", args.model]
        if args.effort:
            argv += ["--effort", args.effort]
        return argv, {**env, "CLAUDE_CONFIG_DIR": str(config_dir), "MCP_TIMEOUT": "180000", "MCP_TOOL_TIMEOUT": "300000"}
    if args.agent == "codex":
        if args.max_turns is not None:
            raise ValueError("--max-turns is supported only with --agent claude")
        toml_args = "[" + ", ".join(json.dumps(a) for a in server[1:]) + "]"
        toml_env = "{" + ", ".join(f"{k}={json.dumps(v)}" for k, v in server_env.items()) + "}"
        argv = [
            "codex", "exec", "--json", "--ignore-user-config", "--skip-git-repo-check", "--ephemeral",
            "-s", "read-only",
            "-c", "features.shell_tool=false", "-c", "features.unified_exec=false", "-c", "features.view_image=false",
            "-c", "features.apply_patch_freeform=false", "-c", 'web_search="disabled"', "-c", 'approval_policy="never"',
            "-c", f"mcp_servers.{SERVER}.command={json.dumps(server[0])}",
            "-c", f"mcp_servers.{SERVER}.args={toml_args}",
            "-c", f"mcp_servers.{SERVER}.env={toml_env}",
            "-c", f"mcp_servers.{SERVER}.startup_timeout_sec=180",
            "-c", f"mcp_servers.{SERVER}.tool_timeout_sec=300",
            "-c", f'mcp_servers.{SERVER}.default_tools_approval_mode="approve"',
        ]
        if args.model:
            argv += ["-m", args.model]
        if args.effort:
            argv += ["-c", f"model_reasoning_effort={json.dumps(args.effort)}"]
        return argv + [prompt], env
    raise ValueError(f"unsupported agent {args.agent!r}")


def _parse_ps_table(text: str) -> dict[int, tuple[int, str]]:
    """Parse `ps -eo pid=,ppid=,lstart=` (ignoring any trailing command) into `{pid: (ppid, lstart)}`."""
    table: dict[int, tuple[int, str]] = {}
    for line in text.splitlines():
        parts = line.split(None, 7)
        if len(parts) < 7:
            continue
        try:
            pid, ppid = int(parts[0]), int(parts[1])
        except ValueError:
            continue
        lstart = " ".join(parts[2:7])
        table[pid] = (ppid, lstart)
    return table


def _ps_table() -> dict[int, tuple[int, str]]:
    res = subprocess.run(
        ["ps", "-eo", "pid=,ppid=,lstart="],
        capture_output=True,
        text=True,
        check=False,
    )
    return _parse_ps_table(res.stdout) if res.returncode == 0 else {}


def _track_tree(root_pid: int, tracked: dict[int, str], table: dict[int, tuple[int, str]] | None = None) -> None:
    snap = _ps_table() if table is None else table
    # Seed from both the root and any still-live tracked descendants so
    # children spawned by a reparented descendant stay tracked too.
    frontier = {root_pid} | {
        pid for pid, start in tracked.items() if snap.get(pid, (None, None))[1] == start
    }
    seen = set(frontier)
    while frontier:
        children = {
            pid: start
            for pid, (ppid, start) in snap.items()
            if ppid in frontier and pid not in seen
        }
        tracked.update(children)
        seen.update(children)
        frontier = set(children)


def _wait_for_agent(proc: subprocess.Popen[Any], tracked: dict[int, str], deadline: float) -> bool:
    while proc.poll() is None:
        _track_tree(proc.pid, tracked)
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return False
        try:
            proc.wait(timeout=min(remaining, 0.25))
        except subprocess.TimeoutExpired:
            continue
    return True


def _stop_agent(proc: subprocess.Popen[Any], tracked: dict[int, str]) -> None:
    if proc.poll() is None:
        _track_tree(proc.pid, tracked)
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except OSError:
            pass
        try:
            proc.wait(timeout=30)
        except subprocess.TimeoutExpired:
            _track_tree(proc.pid, tracked)
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except OSError:
                pass
            proc.wait()


def _kill_tracked(tracked: dict[int, str], *, pause_s: float = 2.0) -> list[int]:
    """Terminate tracked descendants still alive with their original `lstart`."""
    killed: list[int] = []
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        snap = _ps_table()
        # Capture any child spawned by a reparented tracked descendant before signalling.
        _track_tree(-1, tracked, snap)
        living = [pid for pid, start in tracked.items() if snap.get(pid, (None, None))[1] == start]
        if not living:
            break
        for pid in living:
            try:
                os.kill(pid, sig)
                killed.append(pid)
            except (ProcessLookupError, PermissionError):
                pass
        if pause_s > 0:
            time.sleep(pause_s)
    return sorted(set(killed))


def trial_passed(summary: dict[str, Any]) -> bool:
    return (
        summary.get("timed_out") is False
        and summary.get("agent_rc") == 0
        and summary.get("final_success") is True
        and summary.get("replay_error") is None
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--agent", choices=("codex", "claude"), default="codex")
    parser.add_argument("--model", default=None)
    parser.add_argument("--effort", default=None)
    parser.add_argument("--cell", default=e2e.DEFAULT_CELL)
    parser.add_argument("--max-turns", type=int, default=None, help="turn budget (supported with --agent claude; default 30)")
    parser.add_argument("--timeout", type=int, default=300)
    parser.add_argument("--out-dir", default="/tmp/rcp-libero-pro-llm-trial")
    parser.add_argument("--cerulion", default=None)
    parser.add_argument("--rcpd", default=None)
    args = parser.parse_args(argv)

    cli = e2e.resolve_bin("cerulion", args.cerulion)
    rcpd = e2e.resolve_bin("cerulion-rcpd", args.rcpd)
    trial_dir = Path(args.out_dir).resolve()
    trial_dir.mkdir(parents=True, exist_ok=True)

    instruction = cell_language(args.cell)
    stderr_log = trial_dir / "sim_stderr.log"
    stderr_log.write_bytes(b"")
    truth_log = trial_dir / "truth.jsonl"
    agent_log = trial_dir / "agent.jsonl"
    agent_stderr_log = trial_dir / "agent_stderr.log"
    resim_report = trial_dir / "resim_report.json"
    env = clean_env(args.agent, args.cell, rcpd)
    server = server_command(cli, stderr_log)
    cmd, run_env = agent_argv(args, instruction, trial_dir, server, env)

    truth_sub = e2e.TruthSubscriber(cli, WORKSPACE, truth_log)
    truth_sub.start()
    started = time.monotonic()
    timed_out = False
    agent_rc = -1
    tracked: dict[int, str] = {}
    try:
        # Isolate the agent in a dedicated empty working directory outside trial_dir
        # so live truth.jsonl, sim_stderr.log, and mcp.json are never in its cwd.
        with tempfile.TemporaryDirectory(prefix="rcp-libero-agent-") as empty_cwd:
            with agent_log.open("wb") as out, agent_stderr_log.open("wb") as err:
                proc = subprocess.Popen(
                    cmd,
                    cwd=empty_cwd,
                    env=run_env,
                    stdin=subprocess.DEVNULL,
                    stdout=out,
                    stderr=err,
                    start_new_session=True,
                )
                try:
                    if not _wait_for_agent(proc, tracked, started + args.timeout):
                        timed_out = True
                        _stop_agent(proc, tracked)
                finally:
                    _stop_agent(proc, tracked)
                agent_rc = -1 if proc.returncode is None else int(proc.returncode)
    finally:
        # Let the supervised simulation graph finalize and flush its .mcap bag
        # before sweeping any lingering tracked descendants across process groups.
        flush_deadline = time.monotonic() + 15.0
        while time.monotonic() < flush_deadline:
            if stderr_log.is_file() and "recording written to " in stderr_log.read_text(encoding="utf-8", errors="replace"):
                break
            time.sleep(0.25)
        _kill_tracked(tracked)
        truth_sub.stop()

    agent_stderr = agent_stderr_log.read_text(encoding="utf-8", errors="replace") if agent_stderr_log.is_file() else ""
    samples = truth_sub.all_samples()
    any_success = any(bool(s.get("success")) for s in samples)
    final_success = bool(samples[-1].get("success")) if samples else False
    replay: dict[str, Any] = {}
    replay_error = None
    try:
        replay = e2e.verify_receipts_and_resim(cli, rcpd, stderr_log, resim_report)
    except Exception as exc:
        replay_error = str(exc)

    summary = {
        "cell": args.cell,
        "instruction": instruction,
        "agent": args.agent,
        "model": args.model,
        "duration_s": round(time.monotonic() - started, 2),
        "timed_out": timed_out,
        "agent_rc": agent_rc,
        "truth_samples": len(samples),
        "initial_success": bool(samples[0].get("success")) if samples else None,
        "any_success": any_success,
        "final_success": final_success,
        "replay": replay,
        "replay_error": replay_error,
        "agent_stderr_tail": agent_stderr[-1000:],
    }
    (trial_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    return 0 if trial_passed(summary) else 1


if __name__ == "__main__":
    sys.exit(main())
