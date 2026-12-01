#!/usr/bin/env python3
"""End-to-end live verification of the rcp_libero_pro workspace over stdio MCP (RCP 2).

Verifies:
1. Default RGB-only mode via `cerulion rcp --sim --workspace examples/rcp_libero_pro`:
   - Body confirmation (`confirmed_by_release`) in `describe_robot` and `robot://body`
   - 256x256 upright RGB images from `agentview` and `wrist`
   - Scripted pick-and-place (`move_tip`, `grasp`, `release`) flipping unmodified
     LIBERO-PRO `env.check_success()` on `/world/truth` from false to true
   - Mid-motion `estop` during both arm motion and gripper closing (bounded drift,
     advancing post-stop observation, settled velocities)
   - Receipt chain verification (`cerulion-rcpd --verify-receipts`)
   - Deterministic `.mcap` recording replay (`cerulion bag play --resim all --verify --report`)
   - MCP wire-isolation audit (zero `/world/truth` keys or scene object names across MCP)
2. Optional wrist RGB-D mode (`rcp-depth.yaml` + `CERULION_LIBERO_DEPTH=1`):
   - Body confirmation (`confirmed_by_release`) with `wrist.depth == true`
   - `locate` returning accurate 3D surface coordinates in `panda_link0` against the
     tabletop plane and camera optical axis
3. Live negative tamper checks (unpinned cell refusal, 1-byte manifest tamper -> `body_unconfirmed`).
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import hashlib
import json
import math
import os
import re
import shutil
import signal
import socket
import stat
import struct
import subprocess
import sys
import tempfile
import threading
import time
from collections.abc import Sequence
from pathlib import Path
from typing import Any, IO

_O_NOFOLLOW = getattr(os, "O_NOFOLLOW", 0)
_O_CLOEXEC = getattr(os, "O_CLOEXEC", 0)
_O_DIRECTORY = getattr(os, "O_DIRECTORY", 0)

WORKSPACE = Path(__file__).resolve().parent.parent
REPO_ROOT = WORKSPACE.parent.parent
WORKSPACE_RECEIPTS = WORKSPACE / ".cerulion/rcp/receipts.jsonl"
PNG_SIG = b"\x89PNG\r\n\x1a\n"
_ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
_BAG_RE = re.compile(r"recording written to\s+(.+?)\s*$")
_SOUP_CELL_RE = re.compile(r"pro_object_swap_t00_i[0-4][0-9]")
DEFAULT_CELL = "pro_object_swap_t00_i00"
EXPECTED_RESIM_TOPICS = (
    "/libero/rcp/outcome",
    "/libero/rcp/observation",
    "/libero/world/joint_target",
)
TRUTH_SENTINELS = ("/world/truth", "start_state_sha256", "control_step", '"goals"')


def _is_uint(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool) and value >= 0


def _verify_private_dir_fd(fd: int, path: Path) -> None:
    st = os.fstat(fd)
    if not stat.S_ISDIR(st.st_mode):
        raise RuntimeError(f"output path is not a directory: {path}")
    if hasattr(os, "geteuid") and st.st_uid != os.geteuid():
        raise RuntimeError(f"refusing output directory not owned by current user: {path}")
    if st.st_mode & 0o022:
        raise RuntimeError(f"refusing group- or world-writable output directory: {path}")


def prepare_out_dir(raw: str | None, prefix: str) -> Path:
    """Return a private output directory owned by the caller with no unsafe symlinks."""
    if raw is None:
        return Path(tempfile.mkdtemp(prefix=prefix)).resolve()
    candidate = Path(raw)
    if not candidate.is_absolute():
        candidate = Path.cwd() / candidate
    parts = candidate.parts
    if not parts or ".." in parts:
        raise RuntimeError(f"refusing unsafe output directory path: {raw!r}")
    cur = Path(parts[0])
    for idx, part in enumerate(parts[1:], start=1):
        nxt = cur / part
        is_leaf = idx == len(parts) - 1
        try:
            st = os.lstat(nxt)
        except FileNotFoundError:
            # Missing component: create remaining directories privately (0o700).
            if not is_leaf:
                cur_st = os.lstat(cur)
                if stat.S_ISLNK(cur_st.st_mode):
                    raise RuntimeError(f"refusing symbolic link in output directory path: {cur}")
            os.mkdir(nxt, 0o700)
            cur = nxt
            continue
        if stat.S_ISLNK(st.st_mode):
            if is_leaf:
                raise RuntimeError(f"refusing symbolic link output directory: {nxt}")
            parent_st = os.lstat(cur)
            # Only allow OS root-owned aliases inside non-world-writable parents (e.g. /tmp -> /private/tmp).
            if st.st_uid != 0 or (parent_st.st_mode & 0o002) != 0:
                raise RuntimeError(f"refusing symbolic link in output directory path: {nxt}")
            cur = nxt.resolve(strict=True)
            continue
        if not stat.S_ISDIR(st.st_mode):
            raise RuntimeError(f"output path component is not a directory: {nxt}")
        cur = nxt
    fd = os.open(cur, os.O_RDONLY | _O_DIRECTORY | _O_NOFOLLOW | _O_CLOEXEC)
    try:
        _verify_private_dir_fd(fd, cur)
    finally:
        os.close(fd)
    return cur


def ensure_private_subdir(parent: Path, name: str) -> Path:
    if not name or "/" in name or "\\" in name or name in (".", ".."):
        raise RuntimeError(f"invalid subdirectory name: {name!r}")
    sub = parent / name
    try:
        os.mkdir(sub, 0o700)
    except FileExistsError:
        pass
    fd = os.open(sub, os.O_RDONLY | _O_DIRECTORY | _O_NOFOLLOW | _O_CLOEXEC)
    try:
        _verify_private_dir_fd(fd, sub)
    finally:
        os.close(fd)
    return sub


def open_no_follow(path: Path, mode: str = "wb", perms: int = 0o600) -> IO[Any]:
    """Open a regular output file without following symlinks."""
    if mode in ("w", "wb"):
        flags = os.O_WRONLY | os.O_CREAT | os.O_TRUNC | _O_NOFOLLOW | _O_CLOEXEC
    elif mode in ("a", "ab"):
        flags = os.O_WRONLY | os.O_CREAT | os.O_APPEND | _O_NOFOLLOW | _O_CLOEXEC
    else:
        raise ValueError(f"unsupported mode: {mode!r}")
    try:
        fd = os.open(path, flags, perms)
    except OSError as exc:
        raise RuntimeError(f"refusing symbolic link or unsafe output file: {path}") from exc
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise RuntimeError(f"refusing non-regular output file: {path}")
    except BaseException:
        os.close(fd)
        raise
    kwargs: dict[str, Any] = {"encoding": "utf-8"} if "b" not in mode else {}
    return os.fdopen(fd, mode, **kwargs)


def write_bytes_safe(path: Path, data: bytes) -> None:
    with open_no_follow(path, "wb") as handle:
        handle.write(data)


def write_text_safe(path: Path, text: str) -> None:
    with open_no_follow(path, "w") as handle:
        handle.write(text)


def copy_file_safe(src: Path, dst: Path) -> None:
    fd = os.open(src, os.O_RDONLY | _O_NOFOLLOW | _O_CLOEXEC)
    try:
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise RuntimeError(f"refusing non-regular source file: {src}")
        with os.fdopen(fd, "rb") as handle:
            data = handle.read()
    except BaseException:
        try:
            os.close(fd)
        except OSError:
            pass
        raise
    write_bytes_safe(dst, data)


def resolve_bin(name: str, explicit: str | None) -> Path:
    if explicit:
        p = Path(explicit).resolve()
        if p.is_file():
            return p
        raise RuntimeError(f"{name} binary not found at {p}")
    env_var = {"cerulion": "CERULION_BIN", "cerulion-rcpd": "CERULION_RCPD_BIN"}.get(name)
    if env_var and os.environ.get(env_var):
        p = Path(os.environ[env_var]).resolve()
        if p.is_file():
            return p
        raise RuntimeError(f"{env_var} points to missing binary: {p}")
    for profile in ("release", "debug"):
        candidate = REPO_ROOT / "target" / profile / name
        if candidate.is_file():
            return candidate
    found = shutil.which(name)
    if found:
        return Path(found)
    raise RuntimeError(f"cannot find {name} binary; build it with cargo build -p cerulion_cli -p cerulion_rcpd")


def parse_truth_line(line: str) -> dict[str, Any] | None:
    clean = _ANSI_RE.sub("", line).strip()
    if not clean.startswith("data:"):
        return None
    raw = json.loads(clean[5:].strip())
    if not isinstance(raw, str):
        return None
    doc = json.loads(raw)
    return doc if isinstance(doc, dict) else None


def audit_mcp_isolation(blobs: Sequence[str], truth_sample: dict[str, Any]) -> None:
    """Ensure neither truth topic metadata nor scene object names appear in any MCP frame."""
    all_mcp = "\n".join(blobs)
    forbidden = list(TRUTH_SENTINELS)
    objects = truth_sample.get("objects")
    if isinstance(objects, dict):
        forbidden.extend(sorted(str(name) for name in objects))
    for token in forbidden:
        if token and token in all_mcp:
            raise RuntimeError(f"MCP wire-isolation violation: found {token!r} in transcript")


def verify_resim_report(
    report: dict[str, Any],
    expected_topics: Sequence[str] = EXPECTED_RESIM_TOPICS,
) -> dict[str, Any]:
    """Verify `--resim all --verify --report` JSON proved all expected driver outputs matched byte-for-byte."""
    if not isinstance(report, dict):
        raise ValueError("malformed resim report")
    passed, ticks = report.get("passed"), report.get("ticks_replayed")
    checked, topics_passed = report.get("topics_checked"), report.get("topics_passed")
    violations = report.get("violations")
    declined = report.get("declined_frame_comparisons", [])
    driver_inputs = report.get("driver_inputs") if isinstance(report.get("driver_inputs"), dict) else {}
    excluded = set(driver_inputs.get("input_topics", [])) | set(report.get("unmodelled_topics", []))
    health = report.get("record_health") if isinstance(report.get("record_health"), dict) else {}
    recorded = health.get("topics") if health.get("status") == "present" and isinstance(health.get("topics"), dict) else {}
    compared = [
        t for t in expected_topics
        if t not in excluded
        and isinstance(recorded.get(t), dict)
        and _is_uint(recorded[t].get("frames_recorded"))
        and recorded[t]["frames_recorded"] > 0
    ]
    missing = [t for t in expected_topics if t not in compared]
    failed = [
        name for name, ok in (
            ("resim_passed", passed is True and violations == [] and not declined and not report.get("node_failures") and report.get("trace_divergence") is None),
            ("resim_ticks", _is_uint(ticks) and ticks > 0),
            ("resim_topics_count", _is_uint(checked) and _is_uint(topics_passed) and checked >= len(expected_topics) and topics_passed == checked),
            ("resim_missing_topics", not missing),
        ) if not ok
    ]
    if failed:
        raise RuntimeError(f"resim report failed checks {failed}: missing={missing}, report={report}")
    return {
        "ticks_replayed": ticks,
        "topics_checked": checked,
        "topics_passed": topics_passed,
        "verified_topics": compared,
    }


class TruthSubscriber(threading.Thread):
    """External `/world/truth` observer; never connected to the MCP server."""

    def __init__(self, cli: Path, workspace: Path, sink: Path) -> None:
        super().__init__(daemon=True)
        self.cli = cli
        self.workspace = workspace
        self.sink = sink
        self.samples: list[dict[str, Any]] = []
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.proc: subprocess.Popen[str] | None = None

    def run(self) -> None:
        with open_no_follow(self.sink, "w") as out:
            while not self.stop_event.is_set():
                proc = subprocess.Popen(
                    [str(self.cli), "topic", "echo", "/world/truth", "--local"],
                    cwd=self.workspace,
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                )
                with self.lock:
                    self.proc = proc
                assert proc.stdout is not None
                with proc.stdout:
                    for line in proc.stdout:
                        if self.stop_event.is_set():
                            break
                        try:
                            sample = parse_truth_line(line)
                        except (ValueError, json.JSONDecodeError):
                            continue
                        if sample is not None:
                            with self.lock:
                                self.samples.append(sample)
                            out.write(json.dumps(sample) + "\n")
                            out.flush()
                proc.wait()
                if self.stop_event.wait(0.25):
                    return

    def latest(self) -> dict[str, Any] | None:
        with self.lock:
            return self.samples[-1] if self.samples else None

    def all_samples(self) -> list[dict[str, Any]]:
        with self.lock:
            return list(self.samples)

    def stop(self) -> None:
        self.stop_event.set()
        with self.lock:
            proc = self.proc
        if proc is not None and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        self.join(timeout=6)


class McpClient:
    """Minimal newline-delimited JSON-RPC 2.0 client over stdio."""

    def __init__(self, proc: asyncio.subprocess.Process, transcript: Path) -> None:
        self.proc = proc
        self.transcript = open_no_follow(transcript, "w")
        self._next_id = 1
        self._pending: dict[int, asyncio.Future[dict[str, Any]]] = {}
        self._reader_error: BaseException | None = None
        self.raw_text_blobs: list[str] = []
        self.pump = asyncio.create_task(self._read_loop())

    def _redact(self, obj: Any) -> Any:
        if isinstance(obj, dict):
            if obj.get("type") == "image" and isinstance(obj.get("data"), str):
                raw = base64.b64decode(obj["data"])
                return {
                    "type": "image",
                    "mimeType": obj.get("mimeType"),
                    "bytes": len(raw),
                    "sha256": hashlib.sha256(raw).hexdigest(),
                }
            return {k: self._redact(v) for k, v in obj.items()}
        if isinstance(obj, list):
            return [self._redact(v) for v in obj]
        return obj

    def _log(self, direction: str, payload: dict[str, Any]) -> None:
        redacted = self._redact(payload)
        text = json.dumps({"dir": direction, "msg": redacted})
        self.raw_text_blobs.append(text)
        self.transcript.write(text + "\n")
        self.transcript.flush()

    def _fail_pending(self, exc: BaseException) -> None:
        if self._reader_error is None:
            self._reader_error = exc
        for fut in list(self._pending.values()):
            if not fut.done():
                fut.set_exception(exc)

    async def _read_loop(self) -> None:
        assert self.proc.stdout is not None
        try:
            while True:
                line = await self.proc.stdout.readline()
                if not line:
                    self._fail_pending(EOFError("MCP server closed stdout"))
                    return
                msg = json.loads(line.decode("utf-8"))
                self._log("in", msg)
                req_id = msg.get("id")
                if req_id in self._pending:
                    fut = self._pending.pop(req_id)
                    if not fut.done():
                        fut.set_result(msg)
        except Exception as exc:
            self._fail_pending(exc)

    async def request(self, method: str, params: dict[str, Any], *, notify: bool = False, timeout: float = 120.0) -> dict[str, Any]:
        if self._reader_error is not None:
            raise RuntimeError(f"MCP reader terminated before {method}") from self._reader_error
        assert self.proc.stdin is not None
        if notify:
            msg: dict[str, Any] = {"jsonrpc": "2.0", "method": method, "params": params}
            self._log("out", msg)
            self.proc.stdin.write((json.dumps(msg) + "\n").encode("utf-8"))
            await self.proc.stdin.drain()
            return {}
        req_id = self._next_id
        self._next_id += 1
        msg = {"jsonrpc": "2.0", "id": req_id, "method": method, "params": params}
        fut: asyncio.Future[dict[str, Any]] = asyncio.get_running_loop().create_future()
        self._pending[req_id] = fut
        self._log("out", msg)
        self.proc.stdin.write((json.dumps(msg) + "\n").encode("utf-8"))
        await self.proc.stdin.drain()
        resp = await asyncio.wait_for(fut, timeout=timeout)
        if "error" in resp:
            raise RuntimeError(f"MCP error for {method}: {resp['error']}")
        return resp["result"]

    async def call_tool(self, name: str, arguments: dict[str, Any], timeout: float = 120.0) -> tuple[dict[str, Any], dict[str, Any]]:
        result = await self.request("tools/call", {"name": name, "arguments": arguments}, timeout=timeout)
        content = result.get("content") or []
        first = content[0] if content else {}
        text = first.get("text", "{}") if isinstance(first, dict) else "{}"
        return json.loads(text), result

    async def close(self) -> int:
        if self.proc.stdin is not None and not self.proc.stdin.is_closing():
            self.proc.stdin.close()
        try:
            await asyncio.wait_for(self.proc.wait(), timeout=30.0)
        except asyncio.TimeoutExpired:
            self.proc.send_signal(signal.SIGINT)
            try:
                await asyncio.wait_for(self.proc.wait(), timeout=10.0)
            except asyncio.TimeoutExpired:
                self.proc.kill()
                await self.proc.wait()
        self.pump.cancel()
        try:
            await self.pump
        except BaseException:
            pass
        self.transcript.close()
        return -1 if self.proc.returncode is None else int(self.proc.returncode)


def png_dimensions(data: bytes) -> tuple[int, int]:
    if not data.startswith(PNG_SIG) or len(data) < 24:
        raise RuntimeError("invalid PNG image payload")
    return struct.unpack(">II", data[16:24])


def save_look_image(result: dict[str, Any], out_path: Path) -> tuple[int, int]:
    content = result.get("content") or []
    img_block = next((b for b in content if isinstance(b, dict) and b.get("type") == "image"), None)
    if img_block is None:
        raise RuntimeError(f"look result had no image block: {result}")
    raw = base64.b64decode(img_block["data"])
    dims = png_dimensions(raw)
    write_bytes_safe(out_path, raw)
    return dims


async def wait_fresh_state(
    mcp: McpClient,
    timeout: float = 60.0,
    *,
    after_seq: int = -1,
    after_ns: int = -1,
) -> dict[str, Any]:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        body, res = await mcp.call_tool("state", {})
        if (
            not res.get("isError")
            and isinstance(body.get("joints"), dict)
            and len(body["joints"]) == 9
            and int(body.get("seq", -1)) > after_seq
            and int(body.get("observed_at_ns", -1)) > after_ns
        ):
            return body
        await asyncio.sleep(0.1)
    raise RuntimeError(f"timed out waiting for fresh 9-joint state (after_seq={after_seq}, after_ns={after_ns})")


async def clear_estop(mcp: McpClient) -> dict[str, Any]:
    reply, res = await mcp.call_tool("estop_clear", {"reason": "verify_e2e"})
    if res.get("isError") or reply.get("outcome") != "completed" or reply.get("stop", {}).get("latched"):
        raise RuntimeError(f"estop_clear failed: {reply}")
    want_seq = int(reply.get("observation_seq") or 0)
    want_gen = int((reply.get("stop") or {}).get("generation") or 0)
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        st, sres = await mcp.call_tool("state", {})
        if (
            not sres.get("isError")
            and not st.get("estopped")
            and not (st.get("stop") or {}).get("latched")
            and int(st.get("seq") or 0) >= want_seq
            and int((st.get("stop") or {}).get("generation") or 0) == want_gen
        ):
            return reply
        await asyncio.sleep(0.05)
    raise RuntimeError(f"timed out waiting for cleared state after estop_clear: {reply}")


async def _stop_proc(proc: asyncio.subprocess.Process) -> None:
    if proc.returncode is not None:
        return
    proc.send_signal(signal.SIGINT)
    try:
        await asyncio.wait_for(proc.wait(), timeout=15.0)
    except asyncio.TimeoutExpired:
        proc.kill()
        await proc.wait()


async def run_rgb_e2e(cli: Path, rcpd: Path, out_dir: Path, cell: str) -> dict[str, Any]:
    if not _SOUP_CELL_RE.fullmatch(cell):
        raise ValueError(f"verify_e2e scripted pick-and-place supports pro_object_swap_t00_iNN cells; got {cell!r}")
    frames_dir = ensure_private_subdir(out_dir, "frames")
    stderr_log = out_dir / "rgb_sim_stderr.log"
    truth_log = out_dir / "rgb_truth.jsonl"
    transcript = out_dir / "rgb_mcp_transcript.jsonl"

    env = dict(
        os.environ,
        CERULION_RCP="2",
        CERULION_RCPD_BIN=str(rcpd),
        CERULION_LIBERO_CELL=cell,
    )
    env.pop("CERULION_LIBERO_DEPTH", None)

    truth_sub: TruthSubscriber | None = None
    stderr_handle = None
    mcp: McpClient | None = None
    proc: asyncio.subprocess.Process | None = None
    launcher_rc: int | None = None
    frame_idx = 0

    try:
        truth_sub = TruthSubscriber(cli, WORKSPACE, truth_log)
        truth_sub.start()
        stderr_handle = open_no_follow(stderr_log, "wb")
        proc = await asyncio.create_subprocess_exec(
            str(cli), "rcp", "--sim", "--workspace", str(WORKSPACE),
            stdin=asyncio.subprocess.PIPE,
            stdout=asyncio.subprocess.PIPE,
            stderr=stderr_handle,
            env=env,
            limit=16 * 1024 * 1024,
        )
        mcp = McpClient(proc, transcript)

        async def capture_frame(tag: str) -> None:
            nonlocal frame_idx
            assert mcp is not None
            for cam in ("agentview", "wrist"):
                deadline = time.monotonic() + 10.0
                while True:
                    meta, res = await mcp.call_tool("look", {"camera": cam})
                    if not res.get("isError"):
                        break
                    if (meta.get("error") or {}).get("code") == "source_stale" and time.monotonic() < deadline:
                        await asyncio.sleep(0.2)
                        continue
                    raise RuntimeError(f"look({cam}) failed at {tag}: {meta}")
                dims = save_look_image(res, frames_dir / f"{frame_idx:03d}_{cam}_{tag}.png")
                if dims != (256, 256):
                    raise RuntimeError(f"expected 256x256 PNG from {cam}, got {dims}")
                if meta.get("depth") is True:
                    raise RuntimeError(f"default RGB-only look({cam}) unexpectedly reported depth=true")
            frame_idx += 1

        init = await mcp.request(
            "initialize",
            {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "verify_e2e", "version": "1"}},
            timeout=120.0,
        )
        await mcp.request("notifications/initialized", {}, notify=True)
        rcp_exp = ((init.get("capabilities") or {}).get("experimental") or {}).get("cerulion.rcp")
        rcp_ver = rcp_exp.get("number") if isinstance(rcp_exp, dict) else rcp_exp
        if rcp_ver != 2:
            raise RuntimeError(f"expected cerulion.rcp number == 2, got {rcp_exp!r}")

        tools_res = await mcp.request("tools/list", {})
        tool_names = sorted(t["name"] for t in tools_res.get("tools", []))
        loc_rgb, loc_rgb_res = await mcp.call_tool("locate", {"camera": "wrist", "x": 128, "y": 128})
        if not loc_rgb_res.get("isError") or (loc_rgb.get("error") or {}).get("code") != "invalid_args":
            raise RuntimeError(f"RGB-only locate on wrist must refuse with invalid_args, got {loc_rgb}")

        body_tool, res = await mcp.call_tool("describe_robot", {})
        if res.get("isError"):
            raise RuntimeError(f"describe_robot failed: {body_tool}")
        body_res = await mcp.request("resources/read", {"uri": "robot://body"})
        body_resource = json.loads(body_res["contents"][0]["text"])
        for label, doc in (("describe_robot", body_tool), ("robot://body", body_resource)):
            status = (doc.get("confirmation") or {}).get("status")
            if status != "confirmed_by_release":
                raise RuntimeError(f"{label} confirmation.status={status!r}, expected confirmed_by_release")
            if doc.get("frame") != "panda_link0" or len(doc.get("joints") or []) != 9:
                raise RuntimeError(f"{label} unexpected frame or joint count: {doc}")

        st0 = await wait_fresh_state(mcp, timeout=90.0)
        deadline = time.monotonic() + 30.0
        while truth_sub.latest() is None and time.monotonic() < deadline:
            await asyncio.sleep(0.1)
        t0 = truth_sub.latest()
        if t0 is None or t0.get("success") is not False:
            raise RuntimeError(f"expected initial /world/truth with success=false, got {t0}")

        await capture_frame("start")
        copy_file_safe(frames_dir / "000_agentview_start.png", out_dir / "start_agentview.png")
        copy_file_safe(frames_dir / "000_wrist_start.png", out_dir / "start_wrist.png")

        await clear_estop(mcp)

        # Compute base-frame target positions from the known cell geometry (base at [-0.6, 0, 0]).
        soup_world = t0["objects"]["alphabet_soup_1"]["pos"]
        basket_world = t0["objects"]["basket_1"]["pos"]
        soup = [soup_world[0] + 0.6, soup_world[1], soup_world[2]]
        basket = [basket_world[0] + 0.6, basket_world[1], basket_world[2]]

        async def move_tip(label: str, pos: list[float], speed: float, approach: list[float] | None = None) -> dict[str, Any]:
            assert mcp is not None
            args: dict[str, Any] = {
                "position": {"x": pos[0], "y": pos[1], "z": pos[2]},
                "speed": speed,
            }
            if approach is not None:
                args["approach"] = {"x": approach[0], "y": approach[1], "z": approach[2]}
            reply, r = await mcp.call_tool("move_tip", args, timeout=90.0)
            if r.get("isError") or reply.get("outcome") != "completed":
                raise RuntimeError(f"move_tip({label}) failed: {reply}")
            await capture_frame(label)
            return reply

        await move_tip("above_soup", [soup[0], soup[1], 0.22], 0.22, [0.0, 0.0, -1.0])
        await move_tip("grasp_soup", [soup[0], soup[1], soup[2] + 0.015], 0.14)

        grasp_reply, r = await mcp.call_tool("grasp", {"speed": 0.15}, timeout=60.0)
        if r.get("isError") or grasp_reply.get("outcome") != "completed":
            raise RuntimeError(f"grasp failed: {grasp_reply}")
        if grasp_reply.get("holding") is not True:
            raise RuntimeError(f"expected grasp holding=true on soup can, got {grasp_reply}")
        if set((grasp_reply.get("joint_positions") or {}).keys()) != {"panda_finger_joint1", "panda_finger_joint2"}:
            raise RuntimeError(f"expected coupled joint_positions in grasp reply, got {grasp_reply}")
        await capture_frame("grasped")

        await move_tip("lift_soup", [soup[0], soup[1], 0.26], 0.18)
        await move_tip("above_basket", [basket[0], basket[1], 0.26], 0.22)
        await move_tip("lower_basket", [basket[0], basket[1], 0.14], 0.14)

        rel_reply, r = await mcp.call_tool("release", {"speed": 0.15}, timeout=60.0)
        if r.get("isError") or rel_reply.get("outcome") != "completed" or rel_reply.get("holding") is not False:
            raise RuntimeError(f"release failed: {rel_reply}")
        await capture_frame("released")

        await move_tip("retreat", [basket[0], basket[1], 0.28], 0.22)
        copy_file_safe(frames_dir / f"{frame_idx - 1:03d}_agentview_retreat.png", out_dir / "end_agentview.png")
        copy_file_safe(frames_dir / f"{frame_idx - 1:03d}_wrist_retreat.png", out_dir / "end_wrist.png")

        # Wait up to 3s for settling and verify unmodified env.check_success() == True.
        success_seen = False
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            cur = truth_sub.latest()
            if cur is not None and cur.get("success") is True:
                success_seen = True
                break
            await asyncio.sleep(0.1)
        if not success_seen:
            raise RuntimeError(f"unmodified LIBERO-PRO env.check_success() stayed false; latest={truth_sub.latest()}")

        # Mid-motion e-stop check 1: arm move.
        arm_task = asyncio.create_task(
            mcp.call_tool("move_tip", {"position": {"x": 0.40, "y": -0.15, "z": 0.26}, "speed": 0.05}, timeout=60.0)
        )
        await asyncio.sleep(0.5)
        t_stop_arm = time.monotonic()
        stop_arm, sr = await mcp.call_tool("estop", {"reason": "arm_estop_proof"})
        arm_stop_ms = round((time.monotonic() - t_stop_arm) * 1000.0, 1)
        arm_res, _ = await arm_task
        if sr.get("isError") or not stop_arm.get("estopped") or not stop_arm.get("graph_acknowledged"):
            raise RuntimeError(f"arm estop failed: {stop_arm}")
        if arm_res.get("outcome") != "preempted":
            raise RuntimeError(f"expected arm move preempted by estop, got {arm_res}")
        st_arm_1 = await wait_fresh_state(mcp, timeout=10.0)
        await asyncio.sleep(0.4)
        st_arm_2 = await wait_fresh_state(
            mcp,
            timeout=10.0,
            after_seq=int(st_arm_1["seq"]),
            after_ns=int(st_arm_1["observed_at_ns"]),
        )
        arm_drift_rad = max(
            abs(st_arm_2["joints"][f"panda_joint{i}"]["position"] - st_arm_1["joints"][f"panda_joint{i}"]["position"])
            for i in range(1, 8)
        )
        arm_max_vel = max(
            abs(st_arm_2["joints"][f"panda_joint{i}"]["velocity"])
            for i in range(1, 8)
        )
        if arm_drift_rad > 0.01 or arm_max_vel > 0.02:
            raise RuntimeError(
                f"arm estop failed to brake and settle: drift_rad={arm_drift_rad}, max_vel={arm_max_vel}"
            )

        # Mid-motion e-stop check 2: gripper close freeze mid-stroke.
        await clear_estop(mcp)
        grip_task = asyncio.create_task(mcp.call_tool("grasp", {"speed": 0.02}, timeout=60.0))
        await asyncio.sleep(0.5)
        t_stop_grip = time.monotonic()
        stop_grip, gr = await mcp.call_tool("estop", {"reason": "gripper_estop_proof"})
        grip_stop_ms = round((time.monotonic() - t_stop_grip) * 1000.0, 1)
        grip_res, _ = await grip_task
        if gr.get("isError") or not stop_grip.get("estopped") or not stop_grip.get("graph_acknowledged"):
            raise RuntimeError(f"gripper estop failed: {stop_grip}")
        if grip_res.get("outcome") != "preempted":
            raise RuntimeError(f"expected gripper move preempted by estop, got {grip_res}")
        st_grip_1 = await wait_fresh_state(mcp, timeout=10.0)
        await asyncio.sleep(0.5)
        st_grip_2 = await wait_fresh_state(
            mcp,
            timeout=10.0,
            after_seq=int(st_grip_1["seq"]),
            after_ns=int(st_grip_1["observed_at_ns"]),
        )
        f1_mid = st_grip_1["joints"]["panda_finger_joint1"]["position"]
        f2_mid = st_grip_1["joints"]["panda_finger_joint2"]["position"]
        f1_after = st_grip_2["joints"]["panda_finger_joint1"]["position"]
        f2_after = st_grip_2["joints"]["panda_finger_joint2"]["position"]
        grip_drift_m = max(abs(f1_after - f1_mid), abs(f2_after - f2_mid))
        grip_max_vel = max(
            abs(st_grip_2["joints"]["panda_finger_joint1"]["velocity"]),
            abs(st_grip_2["joints"]["panda_finger_joint2"]["velocity"]),
        )
        if (
            not (0.002 < f1_mid < 0.039 and 0.002 < f2_mid < 0.039)
            or grip_drift_m > 0.002
            or grip_max_vel > 0.005
        ):
            raise RuntimeError(
                f"gripper estop failed to freeze mid-stroke: mid=({f1_mid}, {f2_mid}), "
                f"after=({f1_after}, {f2_after}), max_vel={grip_max_vel}"
            )

        audit_mcp_isolation(mcp.raw_text_blobs, t0)

        launcher_rc = await mcp.close()
        mcp = None
        if launcher_rc != 0:
            raise RuntimeError(f"cerulion rcp --sim --workspace exited non-zero: rc={launcher_rc}")

        return {
            "cell": cell,
            "rcp_version": rcp_ver,
            "tools": tool_names,
            "body_confirmation": body_tool["confirmation"],
            "initial_success": t0["success"],
            "final_success": True,
            "grasp_holding": grasp_reply["holding"],
            "grasp_gripper_position_m": grasp_reply["gripper_position"],
            "grasp_joint_positions": grasp_reply["joint_positions"],
            "release_holding": rel_reply["holding"],
            "arm_estop": {
                "preempted": True,
                "drift_rad": round(arm_drift_rad, 6),
                "max_vel_rad_s": round(arm_max_vel, 6),
                "ack_ms": arm_stop_ms,
            },
            "gripper_estop": {
                "preempted": True,
                "frozen_m": round(f1_mid, 5),
                "drift_m": round(grip_drift_m, 6),
                "max_vel_m_s": round(grip_max_vel, 6),
                "ack_ms": grip_stop_ms,
            },
            "frames_captured": frame_idx,
            "truth_samples": len(truth_sub.all_samples()),
            "mcp_wire_isolated": True,
            "launcher_exit_code": launcher_rc,
            "stderr_log": str(stderr_log),
            "receipts_path": str(WORKSPACE_RECEIPTS),
            "initial_state_seq": st0["seq"],
        }
    finally:
        if mcp is not None:
            await mcp.close()
        elif proc is not None:
            await _stop_proc(proc)
        if stderr_handle is not None:
            stderr_handle.close()
        if truth_sub is not None:
            truth_sub.stop()


def verify_receipts_and_resim(
    cli: Path,
    rcpd: Path,
    stderr_log: Path,
    report_path: Path,
) -> dict[str, Any]:
    lines = stderr_log.read_text(encoding="utf-8", errors="replace").splitlines()
    bag_path: Path | None = None
    for line in lines:
        m = _BAG_RE.search(_ANSI_RE.sub("", line).strip())
        if m:
            cand = Path(m.group(1))
            bag_path = cand if cand.is_absolute() else (WORKSPACE / cand).resolve()
    if bag_path is None or not bag_path.is_file():
        raise RuntimeError(f"could not locate recorded .mcap bag in {stderr_log}")

    receipts = WORKSPACE_RECEIPTS
    if not receipts.is_file():
        raise RuntimeError(f"workspace receipts file not found at {receipts}")

    rec_res = subprocess.run(
        [str(rcpd), "--verify-receipts", str(receipts)],
        capture_output=True, text=True, check=False,
    )
    if rec_res.returncode != 0:
        raise RuntimeError(f"--verify-receipts failed (rc={rec_res.returncode}): {rec_res.stderr}\n{rec_res.stdout}")

    if report_path.is_symlink():
        raise RuntimeError(f"refusing symbolic link report path: {report_path}")
    if report_path.exists():
        report_path.unlink()
    resim_res = subprocess.run(
        [str(cli), "bag", "play", str(bag_path), "--resim", "all", "--verify", "--report", str(report_path)],
        cwd=WORKSPACE, capture_output=True, text=True, check=False,
    )
    if resim_res.returncode != 0:
        raise RuntimeError(f"bag resim --verify failed (rc={resim_res.returncode}): {resim_res.stderr}\n{resim_res.stdout}")
    if not report_path.is_file():
        raise RuntimeError(f"bag resim did not write report JSON to {report_path}")
    resim_summary = verify_resim_report(json.loads(report_path.read_text(encoding="utf-8")), EXPECTED_RESIM_TOPICS)
    return {
        "bag": str(bag_path),
        "receipts": str(receipts),
        "receipts_verified": True,
        "resim_verified": True,
        "resim_report": str(report_path),
        **resim_summary,
    }


async def run_depth_e2e(cli: Path, rcpd: Path, out_dir: Path, cell: str) -> dict[str, Any]:
    graph_log = out_dir / "depth_graph_stderr.log"
    rcpd_log = out_dir / "depth_rcpd_stderr.log"
    transcript = out_dir / "depth_mcp_transcript.jsonl"
    receipts = out_dir / "depth_receipts.jsonl"
    env_graph = dict(os.environ, CERULION_LIBERO_CELL=cell, CERULION_LIBERO_DEPTH="1")
    env_rcpd = dict(os.environ, CERULION_RCP="2")

    g_err = None
    r_err = None
    graph_proc: asyncio.subprocess.Process | None = None
    rcpd_proc: asyncio.subprocess.Process | None = None
    mcp: McpClient | None = None
    try:
        g_err = open_no_follow(graph_log, "wb")
        r_err = open_no_follow(rcpd_log, "wb")
        graph_proc = await asyncio.create_subprocess_exec(
            str(cli), "graph", "run", "sim", "--network", "off",
            cwd=WORKSPACE, stdin=asyncio.subprocess.DEVNULL, stdout=g_err, stderr=g_err, env=env_graph,
        )
        # Wait for the graph to own `/libero/rcp/command` and boot the worker before starting rcpd.
        ready_deadline = time.monotonic() + 60.0
        while time.monotonic() < ready_deadline:
            if graph_proc.returncode is not None:
                raise RuntimeError(
                    f"depth graph exited early (rc={graph_proc.returncode}): {graph_log.read_text(errors='replace')}"
                )
            if "LIBERO World ready" in graph_log.read_text(encoding="utf-8", errors="replace"):
                break
            await asyncio.sleep(0.25)
        else:
            raise RuntimeError(f"timed out waiting for LIBERO World ready in {graph_log}")

        rcpd_proc = await asyncio.create_subprocess_exec(
            str(rcpd), "--manifest", str(WORKSPACE / "rcp-depth.yaml"), "--receipts", str(receipts),
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=r_err,
            env=env_rcpd, limit=16 * 1024 * 1024,
        )
        mcp = McpClient(rcpd_proc, transcript)

        await mcp.request(
            "initialize",
            {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "verify_depth", "version": "1"}},
            timeout=60.0,
        )
        await mcp.request("notifications/initialized", {}, notify=True)
        body, res = await mcp.call_tool("describe_robot", {})
        if res.get("isError") or (body.get("confirmation") or {}).get("status") != "confirmed_by_release":
            raise RuntimeError(f"rcp-depth.yaml not confirmed_by_release: {body}")
        sensors = {s["name"]: s for s in body.get("sensors", [])}
        if not sensors.get("wrist", {}).get("depth") or sensors.get("agentview", {}).get("depth"):
            raise RuntimeError(f"unexpected depth flags in rcp-depth.yaml body: {sensors}")

        st = await wait_fresh_state(mcp, timeout=90.0)
        tip_pos = st["tips"]["arm"]["position"]

        locate_reply = None
        deadline = time.monotonic() + 30.0
        while time.monotonic() < deadline:
            look_meta, look_res = await mcp.call_tool("look", {"camera": "wrist"})
            if not look_res.get("isError") and look_meta.get("depth") is True:
                save_look_image(look_res, out_dir / "depth_mode_wrist.png")
                loc, lres = await mcp.call_tool("locate", {"camera": "wrist", "x": 128, "y": 128})
                if not lres.get("isError") and isinstance(loc.get("point"), dict):
                    locate_reply = loc
                    break
            await asyncio.sleep(0.25)
        if locate_reply is None:
            raise RuntimeError("locate on wrist camera failed to return a valid 3D point in rcp-depth.yaml mode")

        pt = locate_reply["point"]
        if not all(isinstance(pt.get(k), (int, float)) and math.isfinite(pt[k]) for k in ("x", "y", "z")):
            raise RuntimeError(f"non-finite locate point: {locate_reply}")
        if locate_reply.get("frame") != "panda_link0":
            raise RuntimeError(f"unexpected locate frame: {locate_reply}")
        # At the cell reset pose, the wrist camera looks nearly straight down at the
        # unobstructed tabletop plane (z = 0.0 m in panda_link0) beneath the gripper.
        table_z_err_m = abs(float(pt["z"]))
        xy_offset_m = math.hypot(float(pt["x"]) - float(tip_pos["x"]), float(pt["y"]) - float(tip_pos["y"]))
        if table_z_err_m > 0.015 or xy_offset_m > 0.08:
            raise RuntimeError(
                f"locate center ray missed tabletop oracle: point={pt}, tip={tip_pos}, "
                f"table_z_err_m={table_z_err_m:.4f}, xy_offset_m={xy_offset_m:.4f}"
            )
        return {
            "confirmation": body["confirmation"]["status"],
            "wrist_depth": True,
            "agentview_depth": False,
            "locate_center": locate_reply,
            "table_z_err_m": round(table_z_err_m, 6),
            "xy_offset_from_tip_m": round(xy_offset_m, 6),
        }
    finally:
        if mcp is not None:
            await mcp.close()
        elif rcpd_proc is not None:
            await _stop_proc(rcpd_proc)
        if graph_proc is not None:
            await _stop_proc(graph_proc)
        if g_err is not None:
            g_err.close()
        if r_err is not None:
            r_err.close()


async def run_negative_tamper_checks(rcpd: Path, out_dir: Path) -> dict[str, Any]:
    # 1. Unpinned cell refused by worker before hello (exit 2, zero bytes on socket).
    worker_py = WORKSPACE / "sim/.venv/bin/python"
    worker_script = WORKSPACE / "nodes/libero_world/worker/world.py"
    parent_sock, child_sock = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        bad_cell = subprocess.run(
            [
                str(worker_py), "-I", "-B", str(worker_script),
                "--cells", str(WORKSPACE / "scene/cells.json"),
                "--sha256", str(WORKSPACE / "scene/LIBERO-PRO-data.sha256"),
                "--urdf", str(WORKSPACE / "body/robot.urdf"),
                "--bx", str(WORKSPACE / "assets/bx"),
                "--cell", "pro_goal_swap_t99_i00",
            ],
            stdin=subprocess.DEVNULL,
            stdout=child_sock,
            stderr=subprocess.PIPE,
            text=True,
            check=False,
        )
        child_sock.close()
        parent_sock.settimeout(1.0)
        wire_bytes = parent_sock.recv(16)
    finally:
        child_sock.close()
        parent_sock.close()
    if bad_cell.returncode != 2 or wire_bytes:
        raise RuntimeError(
            f"expected unpinned cell exit 2 with zero wire bytes, got rc={bad_cell.returncode} "
            f"bytes={wire_bytes!r} stderr={bad_cell.stderr}"
        )

    # 2. 1-byte tamper in rcp.yaml causes cerulion-rcpd to report unconfirmed and deny motion.
    with tempfile.TemporaryDirectory() as tmp:
        dst = Path(tmp) / "ws"
        shutil.copytree(
            WORKSPACE, dst,
            ignore=shutil.ignore_patterns(".cerulion", "recordings", "runs", "target", ".venv", "__pycache__", "bx"),
        )
        manifest = dst / "rcp.yaml"
        manifest.write_text(manifest.read_text(encoding="utf-8") + " ", encoding="utf-8")
        transcript = out_dir / "tamper_mcp_transcript.jsonl"
        env = dict(os.environ, CERULION_RCP="2")
        proc: asyncio.subprocess.Process | None = None
        mcp: McpClient | None = None
        try:
            proc = await asyncio.create_subprocess_exec(
                str(rcpd), "--manifest", str(manifest), "--receipts", str(dst / "receipts.jsonl"),
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL,
                env=env, limit=8 * 1024 * 1024,
            )
            mcp = McpClient(proc, transcript)
            await mcp.request(
                "initialize",
                {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "tamper", "version": "1"}},
                timeout=30.0,
            )
            await mcp.request("notifications/initialized", {}, notify=True)
            body, _ = await mcp.call_tool("describe_robot", {})
            status = (body.get("confirmation") or {}).get("status")
            if status != "unconfirmed":
                raise RuntimeError(f"tampered rcp.yaml unexpectedly reported confirmation={status!r}")
            move, mres = await mcp.call_tool(
                "move_joints",
                {"targets": {"panda_joint1": {"position": 0.1, "speed": 0.2}}},
            )
            if not mres.get("isError") or (move.get("error") or {}).get("code") != "body_unconfirmed":
                raise RuntimeError(f"tampered rcp.yaml move did not return body_unconfirmed: {move}")
        finally:
            if mcp is not None:
                await mcp.close()
            elif proc is not None:
                await _stop_proc(proc)

    return {"unpinned_cell_exit": bad_cell.returncode, "tampered_manifest_refusal": "body_unconfirmed"}


def stitch_video(frames_dir: Path, out_mp4: Path) -> str | None:
    ffmpeg = shutil.which("ffmpeg")
    if not ffmpeg:
        return None
    agent_frames = sorted(frames_dir.glob("*_agentview_*.png"))
    if not agent_frames:
        return None
    if out_mp4.is_symlink():
        raise RuntimeError(f"refusing symbolic link video path: {out_mp4}")
    list_file = frames_dir / "concat.txt"
    lines = []
    for p in agent_frames:
        lines.append(f"file '{p.name}'\n")
        lines.append("duration 1.5\n")
    lines.append(f"file '{agent_frames[-1].name}'\n")
    write_text_safe(list_file, "".join(lines))
    res = subprocess.run(
        [ffmpeg, "-y", "-f", "concat", "-safe", "0", "-i", str(list_file),
         "-vf", "scale=512:512:flags=neighbor,fps=10", "-pix_fmt", "yuv420p", str(out_mp4)],
        cwd=frames_dir, capture_output=True, text=True, check=False,
    )
    return str(out_mp4) if res.returncode == 0 else None


async def async_main(args: argparse.Namespace) -> int:
    cli = resolve_bin("cerulion", args.cerulion)
    rcpd = resolve_bin("cerulion-rcpd", args.rcpd)
    out_dir = prepare_out_dir(args.out_dir, "rcp-libero-pro-e2e-")

    rgb = await run_rgb_e2e(cli, rcpd, out_dir, args.cell)
    replay = verify_receipts_and_resim(cli, rcpd, Path(rgb["stderr_log"]), out_dir / "resim_report.json")
    depth = await run_depth_e2e(cli, rcpd, out_dir, args.cell)
    tamper = await run_negative_tamper_checks(rcpd, out_dir)
    video = stitch_video(out_dir / "frames", out_dir / "rollout.mp4")

    summary = {
        "passed": True,
        "out_dir": str(out_dir),
        "rgb_e2e": rgb,
        "receipts_and_resim": replay,
        "depth_e2e": depth,
        "negative_tamper": tamper,
        "video": video,
    }
    write_text_safe(out_dir / "summary.json", json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cell", default=DEFAULT_CELL, help="pinned pro_object_swap_t00_iNN cell ID")
    parser.add_argument("--out-dir", default=None, help="private output directory (default: fresh temp dir)")
    parser.add_argument("--cerulion", default=None, help="path to cerulion CLI binary")
    parser.add_argument("--rcpd", default=None, help="path to cerulion-rcpd binary")
    args = parser.parse_args(argv)
    return asyncio.run(async_main(args))


if __name__ == "__main__":
    sys.exit(main())
