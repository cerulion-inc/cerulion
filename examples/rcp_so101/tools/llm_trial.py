"""Give a real AI agent one plain request through RCP, then judge the result from MuJoCo truth.

The agent gets only the RCP MCP server that `cerulion rcp --sim` serves. It has no
shell, no files and no simulation truth. A separate subscriber records
`/world/truth` and the driver observations, and the judge reads those after the
agent ends. Each trial starts a fresh simulation.
"""
from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import pick_and_place as pp  # noqa: E402

DEFAULT_PROMPT = "pick up the jar and put it on the plate"
SERVER = "robot"
JAR, PLATE, MUG = "spice_jar", "plate", "mug"
MIN_LIFT_M = 0.03
MAX_PLATE_OFFSET_M = 0.065
JAR_ON_PLATE_DZ_M = (0.003, 0.020)
MAX_JAR_TILT_DEG = 15.0
MAX_PLATE_TILT_DEG = 10.0
REST_WINDOW_NS = 500_000_000
MAX_REST_DRIFT_M = 0.002
MIN_OPEN_GRIPPER_RAD = 0.5
ORACLE_PLAN = (
    ("pre_grasp", (0.0652, -0.11, 0.0174, 1.65806, 1.5844, 1.0)),
    ("grasp", (0.0652, -0.0596, 0.4099, 1.2205, 1.5844, 1.0)),
    ("close", {"gripper": 0.0}),
    ("lift", (0.0652, -0.1283, 0.0004, 1.65806, 1.5844, 0.0)),
    ("carry", (1.0602, 0.4615, -0.679, 1.65806, 1.5844, 0.0)),
    ("place", (1.0602, 0.5336, -0.5318, 1.569, 1.5844, 0.0)),
    ("open", {"gripper": 1.0}),
    ("retreat", (1.0602, 0.4615, -0.679, 1.65806, 1.5844, 1.0)),
)


def _tilt_deg(quat: Sequence[float]) -> float:
    return pp.quaternion_up_z(quat)[1]


def judge(truth: Sequence[dict[str, Any]], observations: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Judge "the jar is on the plate" from truth samples in sim-time order and driver observations."""
    if len(truth) < 2:
        return {"passed": False, "failed": ["truth_samples"], "truth_samples": len(truth)}
    start, final = truth[0]["objects"], truth[-1]["objects"]
    if any(name not in start or name not in final for name in (JAR, PLATE)):
        return {"passed": False, "failed": ["truth_objects"], "truth_samples": len(truth)}
    end_ns = truth[-1]["sim_time_ns"]
    window = [s["objects"][JAR]["pos"] for s in truth if s["sim_time_ns"] >= end_ns - REST_WINDOW_NS]
    jar0, jar, plate = start[JAR]["pos"], final[JAR]["pos"], final[PLATE]["pos"]
    lift = max(s["objects"][JAR]["pos"][2] for s in truth) - jar0[2]
    offset = math.hypot(jar[0] - plate[0], jar[1] - plate[1])
    dz = jar[2] - plate[2]
    tilt, plate_tilt = _tilt_deg(final[JAR]["quat"]), _tilt_deg(final[PLATE]["quat"])
    drift = max(math.dist(p, window[0]) for p in window)
    window_ns = end_ns - next(s["sim_time_ns"] for s in truth if s["sim_time_ns"] >= end_ns - REST_WINDOW_NS)
    gripper = None
    if observations and isinstance((observations[-1].get("joints") or {}).get("gripper"), dict):
        gripper = observations[-1]["joints"]["gripper"].get("position")
    checks = {
        "jar_lifted": lift >= MIN_LIFT_M,
        "jar_over_plate": offset <= MAX_PLATE_OFFSET_M,
        "jar_on_plate_height": JAR_ON_PLATE_DZ_M[0] <= dz <= JAR_ON_PLATE_DZ_M[1],
        "jar_upright": tilt <= MAX_JAR_TILT_DEG,
        "jar_at_rest": window_ns >= REST_WINDOW_NS * 0.8 and drift <= MAX_REST_DRIFT_M,
        "gripper_open": pp._is_finite(gripper) and gripper >= MIN_OPEN_GRIPPER_RAD,
        "plate_upright": plate_tilt <= MAX_PLATE_TILT_DEG,
    }
    mug = None
    if MUG in start and MUG in final:
        mug = round(math.dist(start[MUG]["pos"], final[MUG]["pos"]), 4)
    return {
        "passed": all(checks.values()),
        "failed": [k for k, ok in checks.items() if not ok],
        "truth_samples": len(truth),
        "jar_start": [round(v, 4) for v in jar0],
        "jar_final": [round(v, 4) for v in jar],
        "plate_final": [round(v, 4) for v in plate],
        "jar_lift_m": round(lift, 4),
        "jar_plate_offset_m": round(offset, 4),
        "jar_plate_dz_m": round(dz, 4),
        "jar_tilt_deg": round(tilt, 2),
        "plate_tilt_deg": round(plate_tilt, 2),
        "rest_drift_m": round(drift, 5),
        "final_gripper_rad": gripper,
        "mug_moved_m": mug,
    }


def wilson(passes: int, n: int, z: float = 1.96) -> tuple[float, float]:
    if n == 0:
        return 0.0, 1.0
    p = passes / n
    den = 1 + z * z / n
    mid = (p + z * z / (2 * n)) / den
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return round(max(0.0, mid - half), 3), round(min(1.0, mid + half), 3)


class TopicRecorder(threading.Thread):
    """Runs `cerulion topic echo <topic> --local` until stopped, restarting it while the graph is not up."""

    def __init__(self, cli: Path, workspace: Path, topic: str, parse: Any, sink: Path, env: dict[str, str]) -> None:
        super().__init__(daemon=True)
        self.cli, self.workspace, self.topic, self.parse, self.sink, self.env = cli, workspace, topic, parse, sink, env
        self.samples: list[dict[str, Any]] = []
        self.errors = 0
        self.stop_event = threading.Event()
        self.proc: subprocess.Popen[str] | None = None

    def run(self) -> None:
        with self.sink.open("w", encoding="utf-8") as out:
            while not self.stop_event.is_set():
                self.proc = subprocess.Popen(
                    [str(self.cli), "topic", "echo", self.topic, "--local"], cwd=self.workspace, env=self.env,
                    stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                )
                assert self.proc.stdout is not None
                for line in self.proc.stdout:
                    try:
                        sample = self.parse(line)
                    except ValueError:
                        self.errors += 1
                        continue
                    if sample is not None:
                        self.samples.append(sample)
                        out.write(json.dumps(sample) + "\n")
                    if self.stop_event.is_set():
                        break
                self.proc.wait()
                if not self.stop_event.is_set():
                    time.sleep(0.5)

    def stop(self) -> None:
        self.stop_event.set()
        if self.proc is not None and self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
        self.join(10)


def parse_observation_line(line: str) -> dict[str, Any] | None:
    s = pp._ANSI_RE.sub("", line).strip()
    if not s.startswith("data:"):
        return None
    try:
        doc = json.loads(json.loads(s[5:].strip()))
    except (json.JSONDecodeError, TypeError) as exc:
        raise ValueError(str(exc)) from exc
    return doc if isinstance(doc, dict) else None


KEEP_ENV = ("PATH", "HOME", "USER", "LOGNAME", "SHELL", "TMPDIR", "LANG", "LC_ALL", "TERM")


def clean_env(agent: str) -> dict[str, str]:
    """The agent and the robot get the basic session variables and their own provider's credentials only."""
    keep = {k: v for k, v in os.environ.items() if k in KEEP_ENV}
    if agent == "claude":
        keep |= {k: v for k, v in os.environ.items() if k.startswith("ANTHROPIC_")}
    elif agent == "codex":
        keep |= {k: v for k, v in os.environ.items() if k.startswith(("OPENAI_", "CODEX_"))}
    return keep | {"CERULION_RCP": "2"}


def server_command(cli: Path, workspace: Path, stderr_log: Path) -> list[str]:
    return ["/bin/sh", "-c", 'exec "$0" rcp --sim --workspace "$1" 2>>"$2"', str(cli), str(workspace), str(stderr_log)]


def agent_argv(args: argparse.Namespace, trial_dir: Path, server: list[str], env: dict[str, str]) -> tuple[list[str], dict[str, str]]:
    server_env = {key: env[key] for key in ("CERULION_RCP", "CERULION_RCPD_BIN") if key in env}
    if args.agent == "claude":
        cfg = {"mcpServers": {SERVER: {"type": "stdio", "command": server[0], "args": server[1:], "env": server_env}}}
        (trial_dir / "mcp.json").write_text(json.dumps(cfg, indent=2) + "\n", encoding="utf-8")
        config_dir = trial_dir / "claude-config"
        config_dir.mkdir(exist_ok=True)
        argv = [
            "claude", "-p", args.prompt, "--model", args.model, "--tools", "", "--strict-mcp-config",
            "--mcp-config", str(trial_dir / "mcp.json"), "--allowedTools", f"mcp__{SERVER}",
            "--setting-sources", "", "--output-format", "stream-json", "--verbose", "--no-session-persistence",
            "--max-turns", str(args.max_turns),
        ]
        if args.effort:
            argv += ["--effort", args.effort]
        return argv, {**env, "CLAUDE_CONFIG_DIR": str(config_dir), "MCP_TIMEOUT": "180000", "MCP_TOOL_TIMEOUT": "300000"}
    if args.agent == "codex":
        toml_args = "[" + ", ".join(json.dumps(a) for a in server[1:]) + "]"
        toml_env = "{" + ", ".join(f"{key}={json.dumps(value)}" for key, value in server_env.items()) + "}"
        argv = [
            "codex", "exec", "--json", "--ignore-user-config", "--skip-git-repo-check", "--ephemeral",
            "-m", args.model, "-s", "read-only",
            "-c", "features.shell_tool=false", "-c", "features.unified_exec=false", "-c", "features.view_image=false",
            "-c", "features.apply_patch_freeform=false", "-c", 'web_search="disabled"', "-c", 'approval_policy="never"',
            "-c", f"mcp_servers.{SERVER}.command={json.dumps(server[0])}",
            "-c", f"mcp_servers.{SERVER}.args={toml_args}",
            "-c", f"mcp_servers.{SERVER}.env={toml_env}",
            "-c", f"mcp_servers.{SERVER}.startup_timeout_sec=180",
            "-c", f"mcp_servers.{SERVER}.tool_timeout_sec=300",
            "-c", f'mcp_servers.{SERVER}.default_tools_approval_mode="approve"',
        ]
        if args.effort:
            argv += ["-c", f'model_reasoning_effort="{args.effort}"']
        return argv + [args.prompt], env
    raise ValueError(f"unknown agent {args.agent!r}")


async def run_oracle(server: list[str], transcript: Path, env: dict[str, str]) -> dict[str, Any]:
    proc = await asyncio.create_subprocess_exec(
        *server, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL,
        env=env, limit=16 * 1024 * 1024,
    )
    tracked: dict[int, str] = {}
    with transcript.open("w", encoding="utf-8") as log:
        mcp = pp.McpClient(proc, log)
        try:
            await mcp.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "oracle", "version": "1"}}, timeout=180)
            await mcp.request("notifications/initialized", {}, notify=True)
            obs, _ = await mcp.wait_tool("state", {}, pp._has_joints, timeout=60)
            if not obs["stop"]["latched"]:
                await mcp.call_tool("estop", {"reason": "synchronize"})
            await mcp.call_tool("estop_clear", {"reason": "oracle"})
            await mcp.wait_tool("state", {}, lambda f: not f["stop"]["latched"], timeout=10)
            for label, step in ORACLE_PLAN:
                targets = {k: {"position": v, "speed": pp.PICK_SPEED_RAD_S} for k, v in step.items()} if isinstance(step, dict) else pp._pose(step)
                reply, res = await mcp.call_tool("move_joints", {"targets": targets}, timeout=60)
                if res.get("isError") or reply.get("outcome") != "completed":
                    return {"final_text": f"step {label} failed: {reply}"}
            await asyncio.sleep(1.5)
            return {"final_text": "oracle plan completed"}
        finally:
            await pp._stop_proc(proc, tracked, close_stdin=True, stdin_wait=60.0)
            await pp._cancel((mcp.pump,))


def summarize_agent_log(agent: str, path: Path) -> dict[str, Any]:
    calls: dict[str, int] = {}
    final_text, usage = None, {}
    if not path.is_file():
        return {"tool_calls": calls}
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            ev = json.loads(line)
        except json.JSONDecodeError:
            continue
        if agent == "claude":
            if ev.get("type") == "assistant":
                for block in (ev.get("message") or {}).get("content") or []:
                    if block.get("type") == "tool_use":
                        name = block.get("name", "").removeprefix(f"mcp__{SERVER}__")
                        calls[name] = calls.get(name, 0) + 1
            elif ev.get("type") == "result":
                final_text = ev.get("result")
                usage = {k: ev.get(k) for k in ("num_turns", "duration_ms", "total_cost_usd", "is_error", "subtype")}
        elif agent == "codex":
            item = ev.get("item") or {}
            if ev.get("type") == "item.completed" and item.get("type") == "mcp_tool_call":
                calls[item.get("tool", "?")] = calls.get(item.get("tool", "?"), 0) + 1
            elif ev.get("type") == "item.completed" and item.get("type") == "agent_message":
                final_text = item.get("text")
            elif ev.get("type") == "turn.completed":
                usage = ev.get("usage") or {}
    return {"tool_calls": calls, "tool_call_total": sum(calls.values()), "final_text": final_text, "usage": usage}


def _wait_for_bag_line(stderr_log: Path, workspace: Path, timeout: float) -> Path | None:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        lines = stderr_log.read_text(encoding="utf-8", errors="replace").splitlines() if stderr_log.is_file() else []
        try:
            return pp.extract_bag_path(lines, workspace)
        except ValueError:
            time.sleep(0.5)
    return None


def _kill_tracked(tracked: dict[int, str]) -> list[int]:
    killed = []
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        table = pp._ps_table()
        living = [pid for pid, cmd in tracked.items() if table.get(pid, (None, None))[1] == cmd]
        if not living:
            break
        for pid in living:
            try:
                os.kill(pid, sig)
                killed.append(pid)
            except ProcessLookupError:
                pass
        time.sleep(3)
    return sorted(set(killed))


SIM_LOCK = Path(tempfile.gettempdir()) / "cerulion-rcp-sim.lock"


def acquire_sim_lock(poll_s: float = 5.0) -> None:
    """Graph topics are machine-wide, so only one simulation runs at a time on this computer."""
    while True:
        try:
            SIM_LOCK.mkdir()
            (SIM_LOCK / "owner").write_text(f"{os.getpid()}\n", encoding="utf-8")
            return
        except FileExistsError:
            try:
                pid = int((SIM_LOCK / "owner").read_text(encoding="utf-8").strip())
                os.kill(pid, 0)
            except (OSError, ValueError):
                shutil.rmtree(SIM_LOCK, ignore_errors=True)
                continue
            time.sleep(poll_s)


def release_sim_lock() -> None:
    try:
        if int((SIM_LOCK / "owner").read_text(encoding="utf-8").strip()) == os.getpid():
            shutil.rmtree(SIM_LOCK, ignore_errors=True)
    except (OSError, ValueError):
        pass


def run_trial(args: argparse.Namespace, index: int, cli: Path, rcpd: Path, out: Path) -> dict[str, Any]:
    acquire_sim_lock()
    try:
        return _run_trial(args, index, cli, rcpd, out)
    finally:
        release_sim_lock()


def _run_trial(args: argparse.Namespace, index: int, cli: Path, rcpd: Path, out: Path) -> dict[str, Any]:
    workspace = args.workspace.resolve()
    trial_dir = out / f"trial-{index:02d}"
    trial_dir.mkdir(parents=True, exist_ok=False)
    env = clean_env(args.agent)
    if args.rcpd:
        env["CERULION_RCPD_BIN"] = str(rcpd)
    stderr_log = trial_dir / "launcher.stderr.log"
    server = server_command(cli, workspace, stderr_log)
    truth = TopicRecorder(cli, workspace, "/world/truth", pp.parse_truth_echo_line, trial_dir / "truth.jsonl", env)
    observation = TopicRecorder(cli, workspace, "/so101/rcp/observation", parse_observation_line, trial_dir / "observation.jsonl", env)
    record: dict[str, Any] = {"trial": index, "agent": args.agent, "model": args.model, "effort": args.effort, "prompt": args.prompt}
    truth.start()
    observation.start()
    started = time.monotonic()
    leftover: list[int] = []
    try:
        if args.agent == "oracle":
            record["agent_summary"] = asyncio.run(run_oracle(server, trial_dir / "agent.jsonl", env))
            record["agent_exit"] = 0
        else:
            argv, agent_env = agent_argv(args, trial_dir, server, env)
            cwd = Path(tempfile.mkdtemp(prefix="rcp-trial-cwd-"))
            (trial_dir / "agent.argv.json").write_text(json.dumps(argv, indent=2) + "\n", encoding="utf-8")
            tracked: dict[int, str] = {}
            with (trial_dir / "agent.jsonl").open("w") as so, (trial_dir / "agent.stderr.log").open("w") as se:
                proc = subprocess.Popen(argv, cwd=cwd, env=agent_env, stdin=subprocess.DEVNULL, stdout=so, stderr=se, start_new_session=True)
                deadline = started + args.timeout_s
                while proc.poll() is None and time.monotonic() < deadline:
                    pp._track_tree(proc.pid, tracked)
                    time.sleep(2)
                record["agent_timed_out"] = proc.poll() is None
                if proc.poll() is None:
                    os.killpg(proc.pid, signal.SIGINT)
                    try:
                        proc.wait(30)
                    except subprocess.TimeoutExpired:
                        os.killpg(proc.pid, signal.SIGKILL)
                        proc.wait()
            record["agent_exit"] = proc.returncode
            record["agent_summary"] = summarize_agent_log(args.agent, trial_dir / "agent.jsonl")
            bag = _wait_for_bag_line(stderr_log, workspace, 90)
            leftover = _kill_tracked(tracked)
            shutil.rmtree(cwd, ignore_errors=True)
        record["wall_s"] = round(time.monotonic() - started, 1)
    finally:
        truth.stop()
        observation.stop()
    bag = _wait_for_bag_line(stderr_log, workspace, 30)
    record["leftover_pids_killed"] = leftover
    record["judge"] = judge(truth.samples, observation.samples)
    record["truth_parse_errors"] = truth.errors
    receipts = pp.resolve_receipts_path(workspace)
    v = subprocess.run([str(rcpd), "--verify-receipts", str(receipts)], capture_output=True, text=True)
    (trial_dir / "verify-receipts.log").write_text(v.stdout + v.stderr, encoding="utf-8")
    record["receipts_ok"] = v.returncode == 0
    record["bag"] = str(bag) if bag else None
    if bag and bag.is_file() and not args.skip_resim:
        report = trial_dir / "resim-report.json"
        r = subprocess.run([str(cli), "bag", "play", str(bag), "--resim", "all", "--verify", "--report", str(report)],
                           cwd=workspace, env=env, capture_output=True, text=True)
        (trial_dir / "resim.log").write_text(r.stdout + r.stderr, encoding="utf-8")
        ok = r.returncode == 0 and report.is_file()
        if ok:
            doc = json.loads(report.read_text(encoding="utf-8"))
            ok = doc.get("passed") is True and not doc.get("violations") and not doc.get("node_failures")
            record["resim_topics_matched"] = doc.get("topics_passed")
        record["resim_ok"] = ok
    else:
        record["resim_ok"] = None
    record["passed"] = bool(record["judge"]["passed"] and record["receipts_ok"] and record["resim_ok"] is not False)
    (trial_dir / "result.json").write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    return record


def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Run RCP trials where a real AI agent does the SO-101 task from one plain request.")
    ap.add_argument("--agent", choices=("claude", "codex", "oracle"), required=True)
    ap.add_argument("--model", default="oracle")
    ap.add_argument("--effort", default=None)
    ap.add_argument("--prompt", default=DEFAULT_PROMPT)
    ap.add_argument("--trials", type=int, default=1)
    ap.add_argument("--timeout-s", type=float, default=1800.0)
    ap.add_argument("--max-turns", type=int, default=200)
    ap.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parent.parent)
    ap.add_argument("--cerulion", default=None)
    ap.add_argument("--rcpd", default=None)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--skip-resim", action="store_true")
    return ap.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    cli, rcpd, _ = pp.resolve_binaries(args.cerulion, args.rcpd)
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    first = 1 + sum(1 for p in out.glob("trial-*") if p.is_dir())
    results = []
    for i in range(first, first + args.trials):
        rec = run_trial(args, i, cli, rcpd, out)
        results.append(rec)
        print(json.dumps({k: rec.get(k) for k in ("trial", "agent", "model", "passed", "wall_s")} | {"failed": rec["judge"].get("failed"), "calls": rec.get("agent_summary", {}).get("tool_call_total")}), flush=True)
    passes = sum(r["passed"] for r in results)
    agg = {"agent": args.agent, "model": args.model, "trials": len(results), "passes": passes, "wilson95": wilson(passes, len(results))}
    print(json.dumps(agg), flush=True)
    return 0 if passes == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
