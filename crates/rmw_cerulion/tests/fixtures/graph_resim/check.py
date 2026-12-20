#!/usr/bin/env python3
"""Record a real ROS graph and run the installed Cerulion CLI against its observations."""

import argparse
import contextlib
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import struct
import subprocess
import tempfile
import time

import native_capture

TOPICS = ("/samples", "/clock", "/tf", "/tf_static", "/stage", "/plan")
MAGIC = b"\x89MCAP0\r\n"


def messages(path, raw=False, topics=TOPICS):
    data = path.read_bytes()
    assert data.startswith(MAGIC) and data.endswith(MAGIC), f"unfinalized bag {path}"
    channels = {}
    result = {}

    def records(buf):
        i = 0
        while i < len(buf):
            op, size = struct.unpack_from("<BQ", buf, i)
            body = buf[i + 9:i + 9 + size]
            assert len(body) == size
            i += size + 9
            if op == 4:
                cid, _, length = struct.unpack_from("<HHI", body)
                channels[cid] = body[8:8 + length].decode()
            elif op == 6:
                length, = struct.unpack_from("<I", body, 28)
                assert length == 0, "fixture expects uncompressed MCAP chunks"
                span, = struct.unpack_from("<Q", body, 32)
                assert 40 + span == len(body)
                records(body[40:])
            elif op == 5:
                cid, = struct.unpack_from("<H", body)
                name = channels[cid]
                if raw and name in topics:
                    result.setdefault(name, []).append(body[22:])
                elif not raw and name in ("/samples", "/stage", "/plan", "/native"):
                    frame = body[22:]
                    total, = struct.unpack_from("<I", frame, 8)
                    assert total == len(frame) == 44
                    result.setdefault(name, []).append(struct.unpack_from("<i", frame, 40)[0])
    records(data[8:-8])
    return result


def wait_for(pred, procs, reason):
    end = time.monotonic() + 32
    while not pred():
        for p in procs:
            if p.poll() is not None:
                raise RuntimeError(f"{p.args} exited {p.returncode} before {reason}")
        if time.monotonic() > end:
            raise TimeoutError(reason)
        time.sleep(0.025)


def capture(root, cli, binary, mode, listener, mixed, stale, timer=False):
    root.mkdir(parents=True)
    sync = root / "sync"
    sync.mkdir()
    live = {**os.environ, "GRAPH_FIXTURE_SYNC": str(sync)}
    if mixed:
        live["GRAPH_FIXTURE_NATIVE"] = "1"
    if mode == "sum":
        live["GRAPH_FIXTURE_CUT"] = "1"
    if stale:
        live["GRAPH_FIXTURE_STALE"] = "1"
    bag = root / "inputs.mcap"
    with contextlib.ExitStack() as scope:
        def spawn(name, command, env):
            logfile = scope.enter_context((root / f"{name}.log").open("w"))
            p = subprocess.Popen(command, env=env, stdout=logfile, stderr=subprocess.STDOUT)
            def stop():
                if p.poll() is None:
                    p.kill()
                p.wait()
            scope.callback(stop)
            return p

        procs = {}
        for node, opts in (("a", ["2", "normal"]), ("b", [mode, listener])):
            procs[node] = spawn(node, [binary, node, *opts], {
                **live, "CERULION_RMW_ANCHOR_EVERY": "0.001", "CERULION_RMW_DELIVERY_LOG": str(root / (node + "-log"))})
        if timer:
            procs["timer"] = spawn("timer", [binary.parent / "timer_probe"], {
                **live, "CERULION_RMW_DELIVERY_LOG": str(root / "timer-log")})
        source = spawn("source", [binary, "source"], live)
        workers = list(procs.values()) + [source]
        wait_for(lambda: all((sync / (s + "-ready")).exists() for s in (*procs, "source")),
                 workers, "ROS endpoint creation")
        recorder = spawn("recorder", [cli, "bag", "record", *TOPICS, "-o", bag,
                                      "--schema-wait-ms", "10000"], os.environ)
        wait_for(lambda: (root / "recorder.log").read_text().count("bagd tap armed") == len(TOPICS),
                 workers + [recorder], "all requested recorder taps armed")
        with native_capture.native_record(root, cli, workers + [recorder], wait_for) if mixed else contextlib.nullcontext() as native:
            (sync / "recorder-ready").touch()
            done = "native-43" if mixed else "plan-43"
            wait_for(lambda: (sync / done).exists(), workers + [recorder] + ([native] if native else []),
                     "three downstream outputs")
        wait_for(lambda: bag.exists() and bag.stat().st_size > 0, workers + [recorder],
                 "recorder learned the topics and opened the bag")
        recorder.send_signal(signal.SIGINT)
        assert recorder.wait(timeout=15) == 0
        (sync / "captured").touch()
        assert source.wait(timeout=8) == 0
        for p in procs.values():
            p.send_signal(signal.SIGINT)
            assert p.wait(timeout=10) == 0
    captured = messages(bag)
    want = [14, 34, 62] if mode == "sum" else [14, 18 if stale else 20, 28]
    assert captured == {"/samples": [2, 4, 6], "/stage": [4, 8, 12], "/plan": want}, captured
    if mixed:
        native_capture.verify_recording(root, messages, want)
    idx = {node: str(next((root / (node+"-log")).glob("*.rdl.mcap")).relative_to(root))
           for node in procs}
    if timer:
        lines = (root / "timer.log").read_text().splitlines()
        effects = [line for line in lines if line.startswith("timer-effect ")]
        assert any(line.startswith("timer-effect 42000000000 ") for line in effects), lines
        print("recorded ROS timer effects:", *effects, sep="\n", flush=True)
    (root / "index.yaml").write_text("version: 1\nros_logs:\n" +
        "".join(f"  {n}: {v}\n" for n, v in idx.items()))
    (root / "b.sha256").write_text(hashlib.sha256(binary.read_bytes()).hexdigest())
    print("recorded", captured, flush=True)


def run(root, cli, binary, mode, listener, fault, policy, repeats, resume, mixed, stale,
        ws=None, env=None, unchanged=False, timer=False):
    assert (root / "b.sha256").read_text() == hashlib.sha256(binary.read_bytes()).hexdigest()
    ws = ws or root / "workspace"
    graph_dir = ws / "graphs"
    graph_dir.mkdir(parents=True, exist_ok=True)
    if not (ws / "Cargo.toml").exists():
        (ws / "Cargo.toml").write_text('[workspace]\nresolver = "2"\nmembers = []\n')
    graph = ["name: pipeline", "nodes:"]
    for node, opts in (("a", ["2" if unchanged else "3", fault]), ("b", [mode, listener])):
        graph.extend((f"  - id: {node}", "    ros2:", "      package: graph_resim_fixture",
                      "      executable: pipeline", f"      args: {json.dumps([node] + opts)}"))
    if mixed:
        graph.extend(("  - id: increment", "    type: test_node_resim_increment", "    inputs:",
                      "      - {name: value, source: /plan}", "    outputs:",
                      "      - {name: next, topic: /native, schema: std_msgs/Int32}"))
    if timer:
        graph.extend(("  - id: timer", "    ros2:", "      package: graph_resim_fixture",
                      "      executable: timer_probe"))
    (graph_dir / "pipeline.yaml").write_text("\n".join(graph) + "\n")
    bag = root / ("mixed.mcap" if mixed else "inputs.mcap")
    expected = [16, 24, 34]
    if fault == "extra" and policy == "rederive":
        expected.insert(2, 25)
    if resume:
        expected = [38, 72] if mode == "sum" else expected[1:]
    elif mode == "sum":
        expected = [16, 40, 74]
    equal = None
    if unchanged:
        assert fault == "normal" and mode == "plain" and not resume and not stale
        expected = [14, 20, 28]
    outputs = Path(tempfile.mkdtemp(prefix="runs-", dir=root))
    for i in range(repeats):
        dest = outputs / f"{mode}-{fault}-{policy}-{mixed}-{resume}-{i}.mcap"
        cmd = [cli, "ros2", "resim", "pipeline", "--replay-deliveries", root / "index.yaml",
               "--input-bag", bag, "--record-out", dest, "--schedule", policy]
        if resume:
            cmd.extend(("--resume-at", resume))
        p = subprocess.run(cmd, cwd=ws, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
        logfile = Path(str(dest) + ".log")
        logfile.write_bytes(p.stdout)
        report_path = Path(str(dest) + ".edit.json")
        if timer:
            diagnostic = p.stdout.decode(errors="replace")
            assert p.returncode != 0 and not dest.exists(), diagnostic
            failed = json.loads(report_path.read_bytes())
            assert failed["status"] == "failed", failed
            assert "process timer" in failed["reason"] and "/stage" in failed["reason"], failed
            assert ("cannot exclude a timer" in failed["reason"]
                    or "/clock triggered a guard" in failed["reason"]), failed
            assert not any(line.startswith("timer-effect ") for line in diagnostic.splitlines()), diagnostic
            print("timer refused before effects:", failed["reason"], flush=True)
            return
        if fault in ("crash", "stall") or mode == "refuse" or (stale and policy == "pinned"):
            print("refusal", fault, mode, p.returncode, flush=True)
            assert p.returncode != 0, logfile
            diagnostic = p.stdout.decode(errors="replace")
            failed = json.loads(report_path.read_bytes())
            assert failed["status"] == "failed" and failed["reason"] in diagnostic, failed
            why = failed["reason"]
            if fault in ("crash", "stall"):
                assert "process a, topic /samples, epoch 42000000000" in why, why
                assert "result 41000000000 41 6 16" in diagnostic, diagnostic
                if fault == "crash":
                    assert re.search(r"process a (?:exited|disconnected)", why), why
                else:
                    assert "quiescence deadline expired" in why, why
            if mode == "refuse":
                assert "process b" in why and "restore" in why.lower(), why
            if stale:
                assert "recorded order conflicts" in why, why
            assert not dest.exists()
            return
        assert p.returncode == 0, f"command failed: {logfile}\n{p.stdout.decode(errors='replace')}"
        actual = messages(dest)
        assert actual["/plan"] == expected, actual
        stage = [12,18] if resume else [6,12] + ([13] if fault=="extra" else []) + [18]
        assert actual["/stage"] == ([4, 8, 12] if unchanged else stage), actual
        if mixed:
            assert actual["/native"] == [n + 1 for n in expected], actual
        observations = []
        for line in p.stdout.decode().splitlines():
            if line.startswith("result "):
                _, clock, tf, value, result = line.split()
                assert int(clock) == int(tf) * 1_000_000_000, line
                observations.append(int(result))
        assert observations[-len(expected):] == expected, observations
        report = report_path.read_bytes()
        decoded = json.loads(report)
        assert decoded["status"] == "complete", decoded
        assert decoded["verdict"] == ("identical" if unchanged else "diverged"), decoded
        if unchanged:
            assert not decoded["differences"] and decoded["first_difference"] is None
        else:
            assert decoded["first_difference"] == decoded["differences"][0]
        receipts = [r for r in decoded["deliveries"] if r["node"] == "b" and r["topic"] == "/stage"]
        assert len(receipts) == len(expected) and all(r["producer"] is not None for r in receipts), receipts
        if resume and mode == "sum":
            assert all(decoded["warmup"][n]["kind"] == "restored" for n in ("a", "b")), decoded
        if fault == "extra":
            assert decoded["counts"]["extra"] >= 1, decoded
        if stale:
            assert decoded["counts"]["reordered"] >= 1, decoded
        for log in root.glob("*-log/*.rdl.mcap"):
            assert not Path(str(log) + ".edit.json").exists()
            assert not Path(str(log) + ".verdict.json").exists()
        this = tuple(hashlib.sha256(b).hexdigest() for b in (dest.read_bytes(), report))
        if equal:
            assert equal == this, (equal, this)
        equal = this
    print("verified", os.environ["ROS_DISTRO"], policy, fault, "mixed", mixed, "runs", repeats,
          "expected", expected, "sha256", equal, flush=True)


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("action", choices=["capture","run","isolation"])
    args.add_argument("root", type=Path)
    args.add_argument("--cli", type=Path, required=True)
    args.add_argument("--binary", type=Path, required=True)
    args.add_argument("--mode", choices=["plain","sum","refuse"], default="plain")
    args.add_argument("--listener", choices=["explicit","implicit"], default="explicit")
    args.add_argument("--policy", choices=["pinned","rederive"], default="rederive")
    args.add_argument("--fault", choices=["normal","crash","stall","extra"], default="normal")
    args.add_argument("--runs", type=int, default=5)
    args.add_argument("--resume-at")
    args.add_argument("--mixed", action="store_true")
    args.add_argument("--stale", action="store_true")
    args.add_argument("--unchanged", action="store_true")
    args.add_argument("--timer-probe", action="store_true")
    a = args.parse_args()
    root, cli, binary = (p.resolve() for p in (a.root, a.cli, a.binary))
    if a.action == "capture":
        capture(root, cli, binary, a.mode, a.listener, a.mixed, a.stale, a.timer_probe)
    elif a.action == "isolation":
        from isolation import exercise
        exercise(root, cli, binary, run)
    else:
        run(root, cli, binary, a.mode, a.listener, a.fault, a.policy, a.runs, a.resume_at,
            a.mixed, a.stale, unchanged=a.unchanged, timer=a.timer_probe)


if __name__ == "__main__":
    main()
