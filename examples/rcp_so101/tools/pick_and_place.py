#!/usr/bin/env python3
"""Drive the rcp_so101 workspace end to end over stdio MCP (RCP 2)."""

from __future__ import annotations

import argparse, asyncio, base64, hashlib, json, math, os, re, shutil, signal, struct, subprocess, sys, time
from contextlib import ExitStack, suppress
from pathlib import Path
from typing import Any, Mapping, Sequence

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
EXPECTED_RESIM_TOPICS = ("/so101/rcp/outcome", "/so101/rcp/observation", "/so101/world/joint_target")
# Both the URDF and MJCF cap wrist_flex at 1.65806 rad (95 deg to 5 decimals).
WRIST_UPPER_RAD, PICK_SPEED_RAD_S = 1.65806, 0.5
MIN_JAR_RISE_M, MIN_JAR_XY_SHIFT_M, MAX_JAR_TILT_DEG = 0.03, 0.05, 15.0
MAX_TABLE_Z_ERROR_M, MAX_REST_POS_DRIFT_M, MAX_REST_ROT_DRIFT_DEG = 0.005, 0.002, 2.0
POST_RETREAT_WINDOW_NS = 200_000_000
STOP_SPEED_THRESHOLD_RAD_S, MAX_STOP_TIME_MS = 0.01, 500.0
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
HOME_POSE = (0.0, -0.6, 0.0, 1.6, 1.5844, 1.0)
ESTOP_MOVE_POSE = (-0.6, -0.6, 0.0, 1.6, 1.5844, 1.0)
_ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
_BAG_LINE_RE = re.compile(r"^recording written to\s+(.+?)\s*$")
_HEX64_RE = re.compile(r"^[0-9a-f]{64}$")

def _is_finite(v: Any) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)

def _is_uint(v: Any) -> bool:
    return isinstance(v, int) and not isinstance(v, bool) and v >= 0

def _pose(values: Sequence[float], speed: float = PICK_SPEED_RAD_S) -> dict[str, dict[str, float]]:
    return {n: {"position": float(p), "speed": float(speed)} for n, p in zip(JOINTS, values, strict=True)}

def _ensure(cond: Any, msg: str) -> None:
    if not cond:
        raise RuntimeError(msg)

def build_pick_plan(speed: float = PICK_SPEED_RAD_S) -> list[tuple[str, dict[str, dict[str, float]]]]:
    """Return the 9-step SO-101 spice-jar pick-and-place plan as (label, targets)."""
    if not _is_finite(speed) or speed <= 0:
        raise ValueError(f"speed must be positive and finite, got {speed!r}")
    return [
        ("home", _pose(HOME_POSE, speed)),
        ("pre_grasp", _pose((0.0652, -0.11, 0.0174, WRIST_UPPER_RAD, 1.5844, 1.0), speed)),
        ("grasp", _pose((0.0652, -0.0596, 0.4099, 1.2205, 1.5844, 1.0), speed)),
        ("close", {"gripper": {"position": 0.0, "speed": float(speed)}}),
        ("lift", _pose((0.0652, -0.1283, 0.0004, WRIST_UPPER_RAD, 1.5844, 0.0), speed)),
        ("carry", _pose((0.5615, 0.0808, -0.2484, WRIST_UPPER_RAD, 1.5844, 0.0), speed)),
        ("place", _pose((0.5615, 0.1481, 0.1266, 1.2962, 1.5844, 0.0), speed)),
        ("open", {"gripper": {"position": 1.0, "speed": float(speed)}}),
        ("retreat", _pose((0.5615, 0.0808, -0.2484, WRIST_UPPER_RAD, 1.5844, 1.0), speed)),
    ]

def parse_truth_payload(raw_json: str) -> dict[str, Any]:
    """Parse and validate a `/world/truth` JSON payload."""
    try:
        doc = json.loads(raw_json)
    except (TypeError, json.JSONDecodeError) as exc:
        raise ValueError(f"invalid /world/truth JSON: {exc}") from exc
    if not isinstance(doc, dict) or not _is_uint(doc.get("sim_time_ns")) or not isinstance(doc.get("objects"), dict):
        raise ValueError("malformed /world/truth envelope")
    objects: dict[str, dict[str, tuple[float, ...]]] = {}
    for name, pose in doc["objects"].items():
        pos, quat = (pose.get("pos"), pose.get("quat")) if isinstance(pose, dict) else (None, None)
        if not (isinstance(name, str) and isinstance(pos, list) and len(pos) == 3 and all(_is_finite(x) for x in pos)
                and isinstance(quat, list) and len(quat) == 4 and all(_is_finite(x) for x in quat)):
            raise ValueError(f"invalid pose for {name!r}")
        objects[name] = {"pos": tuple(float(x) for x in pos), "quat": tuple(float(x) for x in quat)}
    return {"sim_time_ns": doc["sim_time_ns"], "objects": objects}

def parse_truth_echo_line(line: str) -> dict[str, Any] | None:
    """Parse one line from `cerulion topic echo /world/truth --local`."""
    s = _ANSI_RE.sub("", line).strip()
    if not s.startswith("data:"):
        return None
    try:
        decoded = json.loads(s[5:].strip())
    except json.JSONDecodeError as exc:
        raise ValueError(f"malformed data scalar: {exc}") from exc
    if not isinstance(decoded, str):
        raise ValueError(f"expected quoted JSON string, got {type(decoded).__name__}")
    return parse_truth_payload(decoded)

def quaternion_up_z(quat: Sequence[float]) -> tuple[float, float]:
    """Return (up_z, tilt_deg) from world-frame `[w, x, y, z]`: dot(R(q)*+Z, +Z)."""
    if len(quat) != 4 or not all(_is_finite(v) for v in quat):
        raise ValueError(f"quaternion needs 4 finite numbers, got {quat!r}")
    w, x, y, z = (float(v) for v in quat)
    norm_sq = w * w + x * x + y * y + z * z
    if not math.isfinite(norm_sq) or norm_sq <= 0.0:
        raise ValueError(f"quaternion norm must be positive, got {quat!r}")
    up_z = max(-1.0, min(1.0, (w * w + z * z - x * x - y * y) / norm_sq))
    return up_z, math.degrees(math.acos(up_z))

def quaternion_angle_deg(q1: Sequence[float], q2: Sequence[float]) -> float:
    """Return shortest rotation angle in degrees between two `[w, x, y, z]` quaternions."""
    for q in (q1, q2):
        if len(q) != 4 or not all(_is_finite(v) for v in q):
            raise ValueError(f"quaternion needs 4 finite numbers, got {q!r}")
    a, b = [float(v) for v in q1], [float(v) for v in q2]
    na, nb = math.sqrt(sum(v * v for v in a)), math.sqrt(sum(v * v for v in b))
    if not (math.isfinite(na) and na > 0.0 and math.isfinite(nb) and nb > 0.0):
        raise ValueError("quaternion norm must be positive")
    dot = min(1.0, abs(sum(x * y for x, y in zip(a, b, strict=True)) / (na * nb)))
    return math.degrees(2.0 * math.acos(dot))

def check_jar_motion(samples: Sequence[dict[str, Any]], post_retreat: Sequence[dict[str, Any]]) -> dict[str, Any]:
    """Check spice_jar lift (>3 cm), shift (>5 cm), upright rest (<=15 deg), tabletop height and stillness."""
    if not samples:
        raise ValueError("at least one truth sample is required")
    prev_ts, items = -1, []
    for sample in (*samples, *post_retreat):
        ts, objs = sample.get("sim_time_ns"), sample.get("objects")
        if not _is_uint(ts) or ts < prev_ts or not isinstance(objs, dict) or "spice_jar" not in objs:
            raise ValueError(f"invalid or missing 'spice_jar' sample at {ts!r}")
        prev_ts = ts
        items.append((ts, objs["spice_jar"]))
    motion, rest = items[:len(samples)], items[len(samples):]
    all_poses, rest_poses = [p for _, p in items], [p for _, p in rest]
    s_pos, f_pos, f_quat = motion[0][1]["pos"], all_poses[-1]["pos"], all_poses[-1]["quat"]
    peak_z = max(p["pos"][2] for p in all_poses)
    rise_m, xy_m = peak_z - s_pos[2], math.hypot(f_pos[0] - s_pos[0], f_pos[1] - s_pos[1])
    up_z, tilt_deg = quaternion_up_z(f_quat)
    rest_span_ns = (rest[-1][0] - rest[0][0]) if len(rest) >= 2 else 0
    rest_window_ok = len(rest) >= 2 and rest[0][0] > motion[-1][0] and rest_span_ns >= POST_RETREAT_WINDOW_NS
    z_err_m = max(abs(p["pos"][2] - s_pos[2]) for p in rest_poses) if rest_poses else None
    pos_drift_m = max(math.dist(p["pos"], rest_poses[0]["pos"]) for p in rest_poses[1:]) if len(rest_poses) >= 2 else None
    rot_drift_deg = max(quaternion_angle_deg(p["quat"], rest_poses[0]["quat"]) for p in rest_poses[1:]) if len(rest_poses) >= 2 else None
    checks = [
        ("jar_rise", rise_m > MIN_JAR_RISE_M),
        ("jar_xy_shift", xy_m > MIN_JAR_XY_SHIFT_M),
        ("jar_upright", tilt_deg <= MAX_JAR_TILT_DEG),
        ("jar_rest_window", rest_window_ok),
    ]
    if rest_poses:
        checks.append(("jar_on_table", z_err_m is not None and z_err_m <= MAX_TABLE_Z_ERROR_M))
    if rest_window_ok:
        checks.append(("jar_still", pos_drift_m is not None and rot_drift_deg is not None and pos_drift_m <= MAX_REST_POS_DRIFT_M and rot_drift_deg <= MAX_REST_ROT_DRIFT_DEG))
    failed = [n for n, ok in checks if not ok]
    return {
        "samples": len(items), "jar_start_pos": [round(v, 6) for v in s_pos], "jar_peak_z_m": round(peak_z, 6),
        "jar_rise_m": round(rise_m, 6), "jar_final_pos": [round(v, 6) for v in f_pos], "jar_final_quat": [round(v, 6) for v in f_quat],
        "jar_xy_shift_m": round(xy_m, 6), "jar_up_z": round(up_z, 6), "jar_tilt_deg": round(tilt_deg, 3),
        "jar_upright": tilt_deg <= MAX_JAR_TILT_DEG, "jar_rest_samples": len(rest),
        "jar_rest_span_ms": round(rest_span_ns / 1e6, 3),
        "jar_table_z_err_m": None if z_err_m is None else round(z_err_m, 6),
        "jar_rest_pos_drift_m": None if pos_drift_m is None else round(pos_drift_m, 6),
        "jar_rest_rot_drift_deg": None if rot_drift_deg is None else round(rot_drift_deg, 3),
        "passed": not failed, "failed": failed,
    }

def _parse_obs(obs: dict[str, Any]) -> tuple[int, int, bool, int, dict[str, tuple[float, float]]]:
    seq, ts, stop, raw = (obs.get("seq"), obs.get("observed_at_ns"), obs.get("stop"), obs.get("joints")) if isinstance(obs, dict) else (None,) * 4
    if not (_is_uint(seq) and _is_uint(ts) and isinstance(stop, dict) and isinstance(stop.get("latched"), bool)
            and _is_uint(stop.get("generation")) and isinstance(raw, dict) and raw):
        raise ValueError("malformed observation")
    joints: dict[str, tuple[float, float]] = {}
    for name, r in raw.items():
        if not (isinstance(name, str) and isinstance(r, dict) and _is_finite(r.get("position")) and _is_finite(r.get("velocity"))):
            raise ValueError(f"invalid joint reading for {name!r}")
        joints[name] = (float(r["position"]), float(r["velocity"]))
    return seq, ts, stop["latched"], stop["generation"], joints

def measure_estop_stop(
    observations: Sequence[dict[str, Any]], stop_obs_seq: int, stop_generation: int,
    speed_threshold_rad_s: float = STOP_SPEED_THRESHOLD_RAD_S, max_stop_ms: float = MAX_STOP_TIME_MS,
) -> dict[str, Any]:
    """Compute sim-time stop duration and max post-estop joint drift."""
    if not (_is_uint(stop_obs_seq) and _is_uint(stop_generation) and _is_finite(speed_threshold_rad_s) and speed_threshold_rad_s > 0 and _is_finite(max_stop_ms) and max_stop_ms > 0):
        raise ValueError("invalid stop measurement parameters")
    by_seq: dict[int, tuple[int, int, bool, int, dict[str, tuple[float, float]]]] = {}
    for o in observations:
        p = _parse_obs(o)
        if p[0] in by_seq and by_seq[p[0]] != p:
            raise ValueError(f"conflicting duplicate observation for seq {p[0]}")
        by_seq[p[0]] = p
    ordered = [by_seq[s] for s in sorted(by_seq)]
    latched = [o for o in ordered if o[0] >= stop_obs_seq and o[2] and o[3] >= stop_generation]
    if not latched:
        raise ValueError(f"no latched observation at or after seq {stop_obs_seq} (gen {stop_generation})")
    exact = stop_obs_seq in by_seq and by_seq[stop_obs_seq][2] and by_seq[stop_obs_seq][3] >= stop_generation
    if exact:
        t0_ns, ref = by_seq[stop_obs_seq][1], by_seq[stop_obs_seq][4]
    else:
        pre = [o for o in ordered if o[0] < stop_obs_seq]
        if not pre:
            raise ValueError(f"missing observation at or before stop seq {stop_obs_seq}")
        # Conservative upper bound if the exact stop frame was overwritten between polls.
        t0_ns, ref = pre[-1][1], latched[0][4]
    settled, settled_spd, window = None, 0.0, []
    for item in latched:
        window.append(item)
        if (spd := max(abs(vel) for _, vel in item[4].values())) < speed_threshold_rad_s:
            settled, settled_spd = item, spd
            break
    if settled is None or settled[1] < t0_ns:
        raise ValueError("arm did not settle cleanly with non-regressing timestamps")
    max_drift = 0.0
    for _, _, _, _, joints in window:
        if set(joints) != set(ref):
            raise ValueError("joint set changed across e-stop observations")
        max_drift = max(max_drift, *(abs(pos - ref[n][0]) for n, (pos, _) in joints.items()))
    stop_ms = (settled[1] - t0_ns) / 1e6
    failed = [] if stop_ms <= max_stop_ms else ["estop_stop_time"]
    return {
        "stop_obs_exact": exact, "stop_obs_seq": stop_obs_seq, "settled_obs_seq": settled[0],
        "stop_time_ms": round(stop_ms, 3), "max_joint_drift_rad": round(max_drift, 6),
        "settled_max_speed_rad_s": round(settled_spd, 6), "passed": not failed, "failed": failed,
    }

def verify_body_document(body: dict[str, Any]) -> dict[str, tuple[float, float, float]]:
    """Validate `robot://body` release confirmation, 6 joints and complete limits."""
    conf = body.get("confirmation") if isinstance(body, dict) else None
    if not isinstance(conf, dict) or conf.get("status") != "confirmed_by_release":
        raise ValueError("Body confirmation status is not 'confirmed_by_release'")
    joints, lim, diffs = body.get("joints"), body.get("limits"), body.get("differences", [])
    if not (isinstance(joints, list) and len(joints) == len(JOINTS) and isinstance(lim, dict) and lim.get("complete") is True and isinstance(diffs, list)):
        raise ValueError("Body must list 6 joints with complete limits")
    if any(isinstance(d, dict) and "joint" in d for d in diffs):
        raise ValueError(f"Body has joint differences: {diffs!r}")
    limits: dict[str, tuple[float, float, float]] = {}
    for j in joints:
        pos = j.get("position") if isinstance(j, dict) else None
        spd_obj = j.get("speed") if isinstance(j, dict) else None
        lo, hi = (pos.get("lower"), pos.get("upper")) if isinstance(pos, dict) else (None, None)
        spd = spd_obj.get("max") if isinstance(spd_obj, dict) else None
        if not (isinstance(j, dict) and isinstance(j.get("name"), str) and _is_finite(lo) and _is_finite(hi) and _is_finite(spd) and lo < hi and spd > 0):
            raise ValueError(f"joint missing or non-finite limits: {j!r}")
        if j["name"] in limits:
            raise ValueError(f"duplicate joint {j['name']!r}")
        limits[j["name"]] = (float(lo), float(hi), float(spd))
    if set(limits) != set(JOINTS):
        raise ValueError(f"Body joints {sorted(limits)} do not match {sorted(JOINTS)}")
    return limits

def verify_look_response(result: dict[str, Any], expected_camera: str = "front") -> tuple[dict[str, Any], bytes]:
    """Validate an MCP `look` response and return (metadata, png_bytes)."""
    content = result.get("content") if isinstance(result, dict) and not result.get("isError") else None
    if not isinstance(content, list) or len(content) < 2:
        raise ValueError(f"invalid look response: {result!r}")
    tb, ib = content[0], content[1]
    if not (isinstance(tb, dict) and tb.get("type") == "text" and isinstance(tb.get("text"), str)
            and isinstance(ib, dict) and ib.get("type") == "image" and ib.get("mimeType") == "image/png" and isinstance(ib.get("data"), str)):
        raise ValueError("look response must contain text JSON then image/png block")
    try:
        meta, png = json.loads(tb["text"]), base64.b64decode(ib["data"], validate=True)
    except Exception as exc:
        raise ValueError(f"invalid look payload: {exc}") from exc
    if not (isinstance(meta, dict) and meta.get("camera") == expected_camera and meta.get("mime_type") == "image/png"
            and _is_uint(meta.get("width")) and meta["width"] > 0 and _is_uint(meta.get("height")) and meta["height"] > 0
            and isinstance(meta.get("sha256"), str) and _HEX64_RE.match(meta["sha256"])):
        raise ValueError(f"unexpected look metadata: {meta!r}")
    if not png.startswith(PNG_SIGNATURE) or hashlib.sha256(png).hexdigest() != meta["sha256"]:
        raise ValueError("look PNG bytes failed signature or sha256 check")
    if len(png) < 24 or png[8:16] != b"\x00\x00\x00\x0dIHDR" or struct.unpack(">II", png[16:24]) != (meta["width"], meta["height"]):
        raise ValueError("look PNG IHDR dimensions do not match metadata")
    return meta, png

def extract_bag_path(stderr_lines: Sequence[str], workspace: Path) -> Path:
    """Extract the finalized `.mcap` bag path printed by `graph run --record`."""
    found = [m.group(1) for line in stderr_lines if (m := _BAG_LINE_RE.match(_ANSI_RE.sub("", line).strip()))]
    if not found:
        raise ValueError("launcher stderr did not report `recording written to <path>`")
    p = Path(found[-1])
    return p if p.is_absolute() else (workspace / p)

def resolve_receipts_path(workspace: Path) -> Path:
    """Return the manifest-relative default receipt log path under `workspace`."""
    return workspace / ".cerulion/rcp/receipts.jsonl"

def _ps_table() -> dict[int, tuple[int, str]]:
    try:
        out = subprocess.check_output(["ps", "-axo", "pid=,ppid=,command="], text=True)
    except OSError:
        return {}
    return {int(c[0]): (int(c[1]), c[2]) for line in out.splitlines() if len(c := line.strip().split(None, 2)) == 3 and c[0].isdigit() and c[1].isdigit()}

def _track_tree(root_pid: int, tracked: dict[int, str]) -> None:
    table, frontier = _ps_table(), {root_pid}
    while frontier:
        children = {pid: cmd for pid, (ppid, cmd) in table.items() if ppid in frontier}
        tracked.update(children)
        frontier = set(children)

async def _stop_proc(proc: asyncio.subprocess.Process, tracked: dict[int, str], close_stdin: bool = False, stdin_wait: float = 20.0) -> int | None:
    _track_tree(proc.pid, tracked)
    if close_stdin and proc.stdin is not None and not proc.stdin.is_closing():
        proc.stdin.close()
        with suppress(asyncio.TimeoutError):
            await asyncio.wait_for(proc.wait(), stdin_wait)
    for sig, timeout in ((signal.SIGINT, 10.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
        if proc.returncode is not None:
            break
        _track_tree(proc.pid, tracked)
        with suppress(ProcessLookupError, asyncio.TimeoutError):
            proc.send_signal(sig)
            await asyncio.wait_for(proc.wait(), timeout)
    for sig in (signal.SIGTERM, signal.SIGKILL):
        table = _ps_table()
        living = [pid for pid, cmd in tracked.items() if table.get(pid, (None, None))[1] == cmd]
        if not living:
            break
        for pid in living:
            with suppress(ProcessLookupError):
                os.kill(pid, sig)
        await asyncio.sleep(0.25)
    return proc.returncode

async def _cancel(tasks: Sequence[asyncio.Task[Any] | None]) -> None:
    for task in tasks:
        if task is not None and not task.done():
            task.cancel()
            with suppress(asyncio.CancelledError, Exception):
                await task

def _redact_result(res: Any) -> Any:
    if not (isinstance(res, dict) and isinstance(res.get("content"), list)):
        return res
    blocks = [{**b, "data": f"<image/png {len(b.get('data', ''))} b64 chars>"} if isinstance(b, dict) and b.get("type") == "image" else b for b in res["content"]]
    return {**res, "content": blocks}

def check_rcp_number(init: dict[str, Any]) -> int:
    """Validate that MCP `initialize` advertises RCP 2."""
    rcp_num = (((init.get("capabilities") or {}).get("experimental") or {}).get("cerulion.rcp") or {}).get("number")
    _ensure(rcp_num == 2 and not isinstance(rcp_num, bool), f"expected cerulion.rcp number 2, got {rcp_num!r}")
    return rcp_num

def verify_resim_report(report: dict[str, Any], expected_topics: Sequence[str] = EXPECTED_RESIM_TOPICS) -> dict[str, Any]:
    """Verify `--resim all --verify --report` JSON proved all expected driver outputs matched byte-for-byte."""
    if not isinstance(report, dict):
        raise ValueError("malformed resim report")
    passed, ticks = report.get("passed"), report.get("ticks_replayed")
    checked, topics_passed = report.get("topics_checked"), report.get("topics_passed")
    violations, declined = report.get("violations"), report.get("declined_frame_comparisons", [])
    driver_inputs = report.get("driver_inputs") if isinstance(report.get("driver_inputs"), dict) else {}
    excluded = set(driver_inputs.get("input_topics", [])) | set(report.get("unmodelled_topics", []))
    health = report.get("record_health") if isinstance(report.get("record_health"), dict) else {}
    recorded = health.get("topics") if health.get("status") == "present" and isinstance(health.get("topics"), dict) else {}
    compared = [
        t for t in expected_topics
        if t not in excluded and isinstance(recorded.get(t), dict) and _is_uint(recorded[t].get("frames_recorded")) and recorded[t]["frames_recorded"] > 0
    ]
    missing = [t for t in expected_topics if t not in compared]
    failed = [
        n for n, ok in (
            ("resim_passed", passed is True and violations == [] and not declined and not report.get("node_failures") and report.get("trace_divergence") is None),
            ("resim_ticks", _is_uint(ticks) and ticks > 0),
            ("resim_topics_count", _is_uint(checked) and _is_uint(topics_passed) and checked >= len(expected_topics) and topics_passed == checked),
            ("resim_missing_topics", not missing),
        ) if not ok
    ]
    return {
        "ticks_replayed": ticks, "topics_checked": checked, "topics_passed": topics_passed,
        "verified_topics": compared, "missing_topics": missing, "passed": not failed, "failed": failed,
    }

def assemble_summary(fields: dict[str, Any]) -> tuple[int, dict[str, Any]]:
    """Compute failed_checks, passed flag, and process exit code from run fields."""
    pick, stop = fields["pick_and_place"], fields["estop"]
    resim = fields.get("resim") or {}
    failed = list(pick["failed"]) + list(stop["failed"])
    for flag, ok in (
        ("estop_preempted", stop.get("move_outcome") == "preempted"),
        ("launcher_exit_code", fields.get("launcher_exit_code") == 0),
        ("verify_receipts", (fields.get("receipts") or {}).get("exit_code") == 0),
        ("resim_verify", resim.get("exit_code") == 0 and resim.get("passed") is True),
    ):
        if not ok:
            failed.append(flag)
    return (0 if not failed else 1), {**fields, "passed": not failed, "failed_checks": failed}

def fail_summary(summary: dict[str, Any], check: str, exc: Exception, stderr_lines: Sequence[str]) -> tuple[int, dict[str, Any]]:
    """Attach an aborting check error and optional stderr tail to a partial summary."""
    failed = list(summary.get("failed_checks", []))
    if check not in failed:
        failed.append(check)
    err_tail = next((l for l in reversed(stderr_lines) if "Error:" in l), "")
    return 1, {**summary, "passed": False, "failed_checks": failed, "error": f"{check}: {exc}" + (f" ({err_tail})" if err_tail else "")}

class McpClient:
    """Stdio JSON-RPC 2.0 client supporting concurrent overlapping MCP calls."""
    def __init__(self, proc: asyncio.subprocess.Process, transcript: Any) -> None:
        self.proc, self.transcript, self.pending, self.req_id = proc, transcript, {}, 0
        self.pump = asyncio.create_task(self._read_loop())

    def log(self, event: str, **fields: Any) -> None:
        print(json.dumps({"time_ns": time.monotonic_ns(), "event": event, **fields}), file=self.transcript, flush=True)

    async def _read_loop(self) -> None:
        assert self.proc.stdout is not None
        try:
            while line := await self.proc.stdout.readline():
                frame = json.loads(line)
                if (fut := self.pending.get(frame.get("id"))) is not None and not fut.done():
                    fut.set_result(frame)
        finally:
            for fut in self.pending.values():
                if not fut.done():
                    fut.set_exception(RuntimeError("MCP stdout closed"))

    async def request(self, method: str, params: dict[str, Any], notify: bool = False, timeout: float = 30.0) -> Any:
        assert self.proc.stdin is not None
        self.req_id += 1
        rid, msg = self.req_id, {"jsonrpc": "2.0", "method": method, "params": params}
        if not notify:
            msg["id"], self.pending[rid] = rid, asyncio.get_running_loop().create_future()
        self.log("request", request_id=rid, method=method, params=params)
        self.proc.stdin.write(json.dumps(msg).encode("utf-8") + b"\n")
        await self.proc.stdin.drain()
        if notify:
            return None
        try:
            frame = await asyncio.wait_for(self.pending[rid], timeout)
        finally:
            self.pending.pop(rid, None)
        if "error" in frame:
            self.log("rpc_error", request_id=rid, error=frame["error"])
            raise RuntimeError(f"MCP error on {method}: {frame['error']}")
        res = frame["result"]
        self.log("response", request_id=rid, result=_redact_result(res))
        return res

    async def call_tool(self, name: str, arguments: dict[str, Any] | None = None, timeout: float = 30.0) -> tuple[dict[str, Any], dict[str, Any]]:
        res = await self.request("tools/call", {"name": name, "arguments": arguments or {}}, timeout=timeout)
        return json.loads(res["content"][0]["text"]), res

    async def wait_tool(self, name: str, arguments: dict[str, Any], ready: Any, timeout: float = 45.0) -> tuple[dict[str, Any], dict[str, Any]]:
        deadline, last = time.monotonic() + timeout, None
        while time.monotonic() < deadline:
            data, res = await self.call_tool(name, arguments, timeout=min(15.0, max(2.0, deadline - time.monotonic())))
            last = data
            if not res.get("isError") and ready(data):
                return data, res
            _ensure(not res.get("isError") or (data.get("error") or {}).get("code") == "source_stale", f"{name} failed: {data}")
            await asyncio.sleep(0.05)
        raise TimeoutError(f"{name} timed out after {timeout:.1f}s (last={last})")

def resolve_binaries(
    cerulion_arg: str | None, rcpd_arg: str | None,
    environ: Mapping[str, str] | None = None, which: Any = shutil.which,
) -> tuple[Path, Path, bool]:
    """Resolve (cerulion, cerulion-rcpd, pass_rcpd_env) in CLI -> env -> sibling -> PATH order."""
    env = os.environ if environ is None else environ
    raw_cli = cerulion_arg or env.get("CERULION_BIN") or which("cerulion")
    if not raw_cli or not (cli := Path(raw_cli).resolve()).is_file():
        raise FileNotFoundError("`cerulion` not found; pass --cerulion or add it to PATH")
    raw_rcpd = rcpd_arg or env.get("CERULION_RCPD_BIN")
    if raw_rcpd:
        rcpd = Path(raw_rcpd).resolve()
        pass_env = bool(rcpd_arg) or not Path(raw_rcpd).is_absolute()
    else:
        sibling = cli.parent / "cerulion-rcpd"
        if sibling.is_file():
            rcpd, pass_env = sibling, False
        elif found := which("cerulion-rcpd"):
            rcpd, pass_env = Path(found).resolve(), True
        else:
            rcpd, pass_env = sibling, False
    if not rcpd.is_file():
        raise FileNotFoundError(f"cerulion-rcpd binary not found: {rcpd}")
    return cli, rcpd, pass_env

def build_launcher_env(base_env: Mapping[str, str], rcpd: Path, pass_rcpd_env: bool) -> dict[str, str]:
    """Build the launcher env, passing an absolute CERULION_RCPD_BIN when rcpd is not a sibling."""
    return {**base_env, "CERULION_RCP": "2", **({"CERULION_RCPD_BIN": str(rcpd)} if pass_rcpd_env else {})}

async def _start_truth_echo(cli: Path, workspace: Path, env: dict[str, str], samples: list[dict[str, Any]], errors: list[str], err_log: Any, timeout: float):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        ready, tracked = asyncio.Event(), {}
        proc = await asyncio.create_subprocess_exec(
            str(cli), "topic", "echo", "/world/truth", "--local", cwd=str(workspace), env=env,
            stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE, stderr=err_log, limit=4 * 1024 * 1024,
        )
        _track_tree(proc.pid, tracked)

        async def _pump() -> None:
            assert proc.stdout is not None
            while raw := await proc.stdout.readline():
                try:
                    parsed = parse_truth_echo_line(raw.decode("utf-8", errors="replace"))
                except ValueError as exc:
                    errors.append(str(exc))
                    continue
                if parsed is not None and "spice_jar" in parsed["objects"]:
                    samples.append(parsed)
                    ready.set()

        pump = asyncio.create_task(_pump())
        for wait_s in (min(3.0, max(0.5, deadline - time.monotonic())), max(0.5, deadline - time.monotonic())):
            with suppress(asyncio.TimeoutError):
                await asyncio.wait_for(ready.wait(), wait_s)
                return proc, pump, tracked
            if proc.returncode is not None:
                break
        await _stop_proc(proc, tracked)
        await _cancel((pump,))
        await asyncio.sleep(0.25)
    raise TimeoutError("cerulion topic echo /world/truth --local produced no samples")

async def _run_check(argv: Sequence[str], log_path: Path, cwd: Path | None = None, env: dict[str, str] | None = None) -> tuple[int, str]:
    proc = await asyncio.create_subprocess_exec(*argv, cwd=str(cwd) if cwd else None, env=env, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
    out, _ = await proc.communicate()
    log_path.write_bytes(out)
    assert proc.returncode is not None
    return proc.returncode, out.decode("utf-8", errors="replace").strip()

def _has_joints(frame: Any) -> bool:
    return isinstance(frame, dict) and isinstance(frame.get("joints"), dict) and set(JOINTS) <= set(frame["joints"]) and isinstance(frame.get("stop"), dict)

async def _poll_state(mcp: McpClient, obs: list[dict[str, Any]], stop_cond: Any, timeout: float, interval: float, abort_if: Any = None) -> bool:
    until = time.monotonic() + timeout
    while time.monotonic() < until and not (abort_if and abort_if()):
        st, st_res = await mcp.call_tool("state", {})
        _ensure(not st_res.get("isError") and _has_joints(st), f"state failed: {st}")
        obs.append(st)
        if stop_cond(st):
            return True
        await asyncio.sleep(interval)
    return False

async def run_e2e(args: argparse.Namespace) -> tuple[int, dict[str, Any]]:
    summary: dict[str, Any] = {"passed": False, "failed_checks": []}
    stderr_lines, launcher_tracked, echo_tracked, pending, check = [], {}, {}, [], "startup"
    launcher = echo_proc = stderr_task = echo_pump = mcp = None
    with ExitStack() as stack:
        try:
            workspace = args.workspace.resolve()
            cli, rcpd, pass_rcpd_env = resolve_binaries(args.cerulion, args.rcpd)
            out_dir = args.out_dir.resolve() if args.out_dir else (workspace / ".cerulion/rcp/e2e")
            out_dir.mkdir(parents=True, exist_ok=True)
            env = build_launcher_env(os.environ, rcpd, pass_rcpd_env)
            transcript = stack.enter_context((out_dir / "transcript.jsonl").open("w", encoding="utf-8"))
            stderr_log = stack.enter_context((out_dir / "launcher.stderr.log").open("w", encoding="utf-8"))
            echo_err = stack.enter_context((out_dir / "truth-echo.stderr.log").open("wb"))
            launcher = await asyncio.create_subprocess_exec(
                str(cli), "rcp", "--sim", "--workspace", str(args.workspace),
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE, env=env, limit=16 * 1024 * 1024,
            )
            _track_tree(launcher.pid, launcher_tracked)

            async def _drain() -> None:
                assert launcher is not None and launcher.stderr is not None
                while raw := await launcher.stderr.readline():
                    text = raw.decode("utf-8", errors="replace").rstrip("\r\n")
                    stderr_lines.append(text)
                    stderr_log.write(text + "\n")
                    stderr_log.flush()

            stderr_task, mcp = asyncio.create_task(_drain()), McpClient(launcher, transcript)
            mcp.log("launcher_started", pid=launcher.pid, workspace=str(workspace))

            check = "initialize"
            init = await mcp.request("initialize", {"protocolVersion": "2025-06-18", "capabilities": {}, "clientInfo": {"name": "rcp-so101-e2e", "version": "1"}}, timeout=max(60.0, args.startup_timeout))
            rcp_num = summary["rcp_number"] = check_rcp_number(init)
            await mcp.request("notifications/initialized", {}, notify=True)

            check = "body"
            body = json.loads((await mcp.request("resources/read", {"uri": "robot://body"}))["contents"][0]["text"])
            (out_dir / "body.json").write_text(json.dumps(body, indent=2) + "\n", encoding="utf-8")
            joint_limits = verify_body_document(body)
            summary["body_confirmation"], summary["body_joints"] = body["confirmation"]["status"], len(body["joints"])

            check = "look_front"
            _, look_reply = await mcp.wait_tool("look", {"camera": "front"}, lambda _: True, timeout=args.startup_timeout)
            look_meta, png_bytes = verify_look_response(look_reply, "front")
            (png_path := out_dir / "front.png").write_bytes(png_bytes)
            summary["front_image"] = {"path": str(png_path), "width": look_meta["width"], "height": look_meta["height"], "bytes": len(png_bytes), "sha256": look_meta["sha256"]}
            _track_tree(launcher.pid, launcher_tracked)

            check = "estop_clear"
            obs, _ = await mcp.wait_tool("state", {}, _has_joints, timeout=args.startup_timeout)
            gen = obs["stop"]["generation"]
            if not obs["stop"]["latched"]:
                sync, sres = await mcp.call_tool("estop", {"reason": "synchronize driver latch at start"})
                _ensure(not sres.get("isError") and sync.get("outcome") == "completed" and sync["stop"]["latched"], f"startup estop failed: {sync}")
                gen = sync["stop"]["generation"]
                await mcp.wait_tool("state", {}, lambda f: f.get("stop") == {"latched": True, "generation": gen}, timeout=10.0)
            clr, cres = await mcp.call_tool("estop_clear", {"reason": "start pick and place"})
            _ensure(not cres.get("isError") and clr.get("outcome") == "completed" and not clr["stop"]["latched"], f"estop_clear failed: {clr}")
            await mcp.wait_tool("state", {}, lambda f: f.get("stop") == {"latched": False, "generation": gen}, timeout=10.0)

            check = "truth_stream"
            truth_samples, truth_errors = [], []
            echo_proc, echo_pump, echo_tracked = await _start_truth_echo(cli, workspace, env, truth_samples, truth_errors, echo_err, args.startup_timeout)

            check = "pick_and_place"
            plan = build_pick_plan(PICK_SPEED_RAD_S)
            for label, targets in (*plan, ("estop_move", _pose(ESTOP_MOVE_POSE, PICK_SPEED_RAD_S))):
                for jname, g in targets.items():
                    lo, hi, max_spd = joint_limits[jname]
                    _ensure(lo <= g["position"] <= hi and 0 < g["speed"] <= max_spd, f"step {label!r} joint {jname!r} outside Body limits")
            start_idx = len(truth_samples) - 1
            for label, targets in plan:
                reply, res = await mcp.call_tool("move_joints", {"targets": targets}, timeout=30.0)
                _ensure(not res.get("isError") and reply.get("outcome") == "completed", f"pick step {label!r} failed: {reply}")
            retreat_idx, until = len(truth_samples), time.monotonic() + 5.0
            while time.monotonic() < until:
                fresh = truth_samples[retreat_idx:]
                if len(fresh) >= 2 and (fresh[-1]["sim_time_ns"] - fresh[0]["sim_time_ns"]) >= POST_RETREAT_WINDOW_NS:
                    break
                if echo_proc.returncode is not None:
                    break
                await asyncio.sleep(0.05)
            _ensure(not truth_errors, f"malformed /world/truth lines: {truth_errors[:1]}")
            pick_report = {**check_jar_motion(truth_samples[start_idx:retreat_idx], truth_samples[retreat_idx:]), "steps_completed": len(plan)}
            summary["pick_and_place"] = pick_report
            summary["failed_checks"].extend(pick_report["failed"])

            check = "estop_mid_motion"
            estop_obs, moving_at = [], None
            long_move = asyncio.create_task(mcp.call_tool("move_joints", {"targets": _pose(ESTOP_MOVE_POSE, PICK_SPEED_RAD_S)}, timeout=30.0))
            pending.append(long_move)

            def _is_moving(st: dict[str, Any]) -> bool:
                nonlocal moving_at
                if st.get("motion") == "moving" and st.get("operation") is not None and max(abs(j["velocity"]) for j in st["joints"].values()) >= 0.2:
                    moving_at = moving_at or time.monotonic()
                    return time.monotonic() - moving_at >= 0.15
                return False

            await _poll_state(mcp, estop_obs, _is_moving, 5.0, 0.01, long_move.done)
            _ensure(moving_at is not None, "arm did not enter moving state before e-stop")
            estop_task = asyncio.create_task(mcp.call_tool("estop", {"reason": "mid-motion stop check"}))
            pending.append(estop_task)
            await _poll_state(mcp, estop_obs, lambda s: s["stop"]["latched"] and s["stop"]["generation"] > gen and max(abs(j["velocity"]) for j in s["joints"].values()) < STOP_SPEED_THRESHOLD_RAD_S, 5.0, 0.005)
            mrep, mres = await long_move
            erep, eres = await estop_task
            _ensure(not mres.get("isError") and mrep.get("outcome") == "preempted", f"interrupted move did not answer preempted: {mrep}")
            _ensure(not eres.get("isError") and erep.get("outcome") == "completed" and erep["stop"]["latched"], f"mid-motion estop failed: {erep}")
            stop_report = {**measure_estop_stop(estop_obs, mrep["observation_seq"], erep["stop"]["generation"]), "move_outcome": mrep["outcome"], "move_reason": mrep.get("reason")}
            summary["estop"] = stop_report
            summary["failed_checks"].extend(stop_report["failed"])

            check = "shutdown"
            await _stop_proc(echo_proc, echo_tracked)
            await _cancel((echo_pump,))
            echo_proc = echo_pump = None
            rc = await _stop_proc(launcher, launcher_tracked, close_stdin=True, stdin_wait=60.0)
            launcher = None
            await stderr_task
            stderr_task = None
            await mcp.pump
            mcp.log("launcher_stopped", status=rc)
            summary["launcher_exit_code"] = rc
            _ensure(rc == 0, f"launcher exited with status {rc}")

            check = "verify_receipts"
            receipts_path = resolve_receipts_path(workspace)
            vcode, vtext = await _run_check([str(rcpd), "--verify-receipts", str(receipts_path)], out_dir / "verify-receipts.log")
            summary["receipts"] = {"path": str(receipts_path), "exit_code": vcode, "output": vtext}

            check = "resim_verify"
            bag_path = extract_bag_path(stderr_lines, workspace)
            _ensure(bag_path.is_file(), f"recorded bag file does not exist: {bag_path}")
            resim_report_path = out_dir / "resim-report.json"
            rcode, rtext = await _run_check(
                [str(cli), "bag", "play", str(bag_path), "--resim", "all", "--verify", "--report", str(resim_report_path)],
                out_dir / "resim.log", cwd=workspace, env=env,
            )
            resim_info: dict[str, Any] = {"bag": str(bag_path), "report": str(resim_report_path), "exit_code": rcode, "last_line": rtext.splitlines()[-1] if rtext else ""}
            if rcode == 0:
                _ensure(resim_report_path.is_file(), f"resim did not write report: {resim_report_path}")
                resim_info.update(verify_resim_report(json.loads(resim_report_path.read_text(encoding="utf-8"))))
            else:
                resim_info["passed"] = False
            summary["resim"] = resim_info

            return assemble_summary(summary)
        except Exception as exc:
            if stderr_task is not None and not stderr_task.done():
                await asyncio.sleep(0.05)
            return fail_summary(summary, check, exc, stderr_lines)
        finally:
            await _cancel(pending)
            if echo_proc is not None:
                await _stop_proc(echo_proc, echo_tracked)
            if launcher is not None:
                await _stop_proc(launcher, launcher_tracked, close_stdin=True, stdin_wait=10.0)
            await _cancel((echo_pump, stderr_task, mcp.pump if mcp is not None else None))

def parse_args(argv: Sequence[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Run the rcp_so101 end-to-end RCP 2 check.")
    ap.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parent.parent)
    ap.add_argument("--cerulion", default=None, help="Path to cerulion (default: CERULION_BIN or PATH).")
    ap.add_argument("--rcpd", default=None, help="Path to cerulion-rcpd (default: CERULION_RCPD_BIN or beside cerulion).")
    ap.add_argument("--out-dir", type=Path, default=None, help="Directory for the saved PNG and logs.")
    ap.add_argument("--startup-timeout", type=float, default=45.0, help="Seconds to wait for startup frames.")
    return ap.parse_args(argv)

def main(argv: Sequence[str] | None = None) -> int:
    code, summary = asyncio.run(run_e2e(parse_args(sys.argv[1:] if argv is None else argv)))
    print(json.dumps(summary, separators=(",", ":")), flush=True)
    if code != 0:
        failed = ", ".join(summary.get("failed_checks", [])) or "unknown"
        print(f"pick_and_place failed checks: {failed}" + (f" ({summary['error']})" if "error" in summary else ""), file=sys.stderr, flush=True)
    return code

if __name__ == "__main__":
    raise SystemExit(main())
