#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Build HEAD and prove the basic timer's local delivery and replay."""
import argparse
import hashlib
import os
import re
import shlex
import signal
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from pathlib import Path

TOPIC = "/basic_timer/timer/count"
STEP = 5
TIMER_WORKSPACE = "examples/basic_timer"
CLI_CARGO_ARGS = ("--locked", "-p", "cerulion_cli")
TIMER_CARGO_ARGS = ("--locked", "-p", "timer", "-p", "printer")


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as artifact:
        for block in iter(lambda: artifact.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def stop(process):
    if process.poll() is None:
        process.terminate()
    try:
        return process.wait(timeout=15)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()
        raise RuntimeError(f"Process {process.pid} ignored TERM and was killed")


def reap_session(leader):
    # The recorder has its own process group, but inherits the graph's session.
    deadline = time.monotonic() + 5
    killed = set()
    empty_scans = 0
    while empty_scans < 2:
        members = []
        for row in subprocess.check_output(["ps", "-axo", "pid=,state="], text=True).splitlines():
            pid, state = row.split(maxsplit=1)
            if state.startswith("Z"):
                continue
            try:
                if os.getsid(int(pid)) == leader:
                    os.kill(int(pid), signal.SIGKILL)
                    members.append(int(pid))
            except (ProcessLookupError, PermissionError):
                continue
        killed.update(members)
        empty_scans = 0 if members else empty_scans + 1
        require(time.monotonic() < deadline, f"Could not clear process session {leader}: {members}")
        if empty_scans < 2:
            time.sleep(0.01)
    require(not killed, f"Process {leader} left descendants in its session: {sorted(killed)}")


class Cancellation:
    def __init__(self):
        self.signum = None

    def request(self, signum, _frame):
        self.signum = signum

    def check(self):
        if self.signum is not None:
            raise KeyboardInterrupt(f"signal {self.signum}")


@contextmanager
def cancel_on_signal():
    cancellation = Cancellation()
    previous = {}
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous[signum] = signal.signal(signum, cancellation.request)
        yield cancellation
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


@contextmanager
def owned_process(name, args, cwd, env, proof, record, cancellation):
    cancellation.check()
    record(f"{name}: {shlex.join(map(str, args))}")
    process = None
    try:
        with (proof / f"{name}.log").open("wb") as log:
            process = subprocess.Popen(
                args, cwd=cwd, env=env, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        record(f"{name}: pid {process.pid}")
        cancellation.check()
        yield process
    finally:
        if process is not None:
            try:
                status = stop(process)
            finally:
                reap_session(process.pid)
            record(f"{name}: exit {status}")
    cancellation.check()


def wait_for_exit(process, timeout, cancellation):
    deadline = time.monotonic() + timeout
    while True:
        cancellation.check()
        remaining = max(0, deadline - time.monotonic())
        try:
            return process.wait(timeout=min(0.2, remaining))
        except subprocess.TimeoutExpired:
            if time.monotonic() >= deadline:
                raise subprocess.TimeoutExpired(process.args, timeout) from None


def wait_for(process, ready, description, cancellation):
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        cancellation.check()
        require(process.poll() is None, f"{description}: exited {process.returncode}")
        if ready():
            return
        time.sleep(0.1)
    raise RuntimeError(f"Timed out waiting for {description}")


def steps_observed(log):
    values = [int(value) for value in re.findall(r"^data: (-?\d+)$", log, re.MULTILINE)]
    consecutive = 0
    for left, right in zip(values, values[1:]):
        consecutive = consecutive + 1 if right - left == STEP else 0
        if consecutive == 3:
            return True
    return False


def verify(repo, work, proof, cancellation):
    def head():
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=repo, text=True).strip()

    sha = head()
    (proof / "head.txt").write_text(sha + "\n")
    target = work / "target"
    env = {
        **os.environ,
        "CARGO_TARGET_DIR": str(target),
        "CARGO_BUILD_BUILD_DIR": str(target),
        "CERULION_HOME": str(work / "state"),
        "CERULION_SHM_DIR": str(work / "shm"),
        "CERULION_NETWORK": "off",
        "CERULION_NETD_NETWORK": "off",
        "CERULION_TELEMETRY": "off",
        "CERULION_RECORD_DISCOVERY": "off",
        "IOX2_LOG_LEVEL": "error",
    }
    env.pop("CERULION_LOGIN_GATE", None)

    def record(message):
        with (proof / "commands.log").open("a") as log:
            print(message, file=log)

    def launch(name, args, cwd, **process_env):
        return owned_process(name, args, cwd, {**env, **process_env}, proof, record, cancellation)

    def read(name):
        return (proof / f"{name}.log").read_text(errors="replace")

    def run(name, args, cwd=work, expected=0, deadline=30):
        with launch(name, args, cwd) as process:
            status = wait_for_exit(process, deadline, cancellation)
        require(status == expected, f"{name}: expected exit {expected}, got {status}")
        return read(name)

    archive = work / "source.tar"
    run("archive", ["git", "archive", "-o", archive, sha], repo)
    run("extract", ["tar", "-xf", archive])
    archive.unlink()
    for key in ("CERULION_HOME", "CERULION_SHM_DIR"):
        Path(env[key]).mkdir()

    run("build", ["cargo", "build", *CLI_CARGO_ARGS, "--bin", "cerulion"],
        deadline=20 * 60)
    cli = target / "debug" / "cerulion"
    example = work / TIMER_WORKSPACE
    prefix = f"proof_{work.suffix[1:]}_"
    config = example / "config"
    config.mkdir(exist_ok=True)
    (config / "iceoryx2.toml").write_text(
        f'[global]\nroot-path = "{work / "iox2"}"\nprefix = "{prefix}"\n'
    )

    run("version", [cli, "--version"], example)
    doctor = run("doctor", [cli, "doctor", "--local", "--check", "iceoryx2.cwd-config",
                            "--check", "limits.open-files", "--json"], example)
    require(str(work / "iox2") in doctor and prefix in doctor,
            "Doctor did not report the private shared-memory namespace")
    run("workspace", [cli, "workspace", "create", "authoring_probe"])
    probe = work / "authoring_probe"
    run("graph-create", [cli, "graph", "create", "probe", "--prefix", "probe"], probe)
    for name in ("Cargo.toml", "graphs/probe.yaml"):
        require((probe / name).stat().st_size > 0, f"Scaffold did not write {name}")

    run("node-build", ["cargo", "build", *TIMER_CARGO_ARGS],
        example, deadline=20 * 60)
    suffix = "dylib" if sys.platform == "darwin" else "so"
    artifacts = [cli, *(target / "debug" / f"lib{name}.{suffix}" for name in ("timer", "printer"))]
    digests = {path: digest(path) for path in artifacts}
    (proof / "artifacts.sha256").write_text(
        "".join(f"{value}  {path}\n" for path, value in digests.items())
    )

    report = run("validate", [cli, "graph", "validate", "basic_timer"], example)
    require(f"{TOPIC}: std_msgs/Int32" in report, "Validation did not confirm the timer connection")
    refusal = run("refusal", [cli, "graph", "run", "basic_timer", "--network", "off", "unknown:=5"],
                  example, expected=1)
    require("'unknown' is not declared" in refusal, "Run did not refuse the undeclared argument")

    list_topics = [cli, "topic", "list", "--local"]
    require(TOPIC not in run("topics-before", list_topics, example), "Timer was already visible")
    with launch("graph", [cli, "graph", "run", "basic_timer", "--single-process", "--network", "off",
                          f"--record={proof}", "--record-env", "none", f"step:={STEP}"],
                example, RUST_LOG="info") as graph:
        wait_for(graph, lambda: "count received" in read("graph"), "printer delivery", cancellation)
        live = run("topics-live", [*list_topics, "-t"], example)
        require(any(TOPIC in row and "[std_msgs/Int32]" in row for row in live.splitlines()),
                "Timer topic was not visible with its expected schema")
        with launch("echo", [cli, "topic", "echo", "--local", TOPIC], example) as echo:
            wait_for(echo, lambda: steps_observed(read("echo")), "four consecutive timer values", cancellation)
    require(graph.returncode == 0, f"Graph shutdown exited {graph.returncode}")
    require("recording written to " in read("graph"), "Graph did not report finalizing a recording")
    require(TOPIC not in run("topics-after", list_topics, example), "Timer topic survived shutdown")

    bags = list(proof.glob("*.mcap"))
    require(len(bags) == 1, f"Expected one finalized bag, found {len(bags)}")
    info = run("bag-info", [cli, "bag", "info", bags[0]], example)
    require(re.search(rf"^{re.escape(TOPIC)}\s+[1-9]\d*\s+\d+\s+std_msgs/Int32$",
                      info, re.MULTILINE), "Bag inventory did not show recorded timer frames")
    replay = run("replay", [cli, "bag", "play", bags[0], "--resim", "all", "--verify"], example)
    verdict = next((line for line in replay.splitlines() if line.startswith("replay PASS:")), "")
    require("1/1 topic(s) matched byte-for-byte" in verdict, "Replay did not credit the data topic")
    require(head() == sha, "HEAD changed during verification")
    require(all(digest(path) == value for path, value in digests.items()), "Built artifacts changed")
    cancellation.check()
    print(f"PASS {sha}: timer delivered four consecutive values with step {STEP}, stopped, "
          "and replay matched 1/1 data topics byte-for-byte.", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--proof-parent", type=Path, help="Existing directory for retained evidence")
    args = parser.parse_args()
    repo = Path(__file__).resolve().parents[2]
    proof = Path(tempfile.mkdtemp(prefix="cerulion-proof.", dir=args.proof_parent)).resolve()
    print(f"Verifier evidence: {proof}", flush=True)
    try:
        with cancel_on_signal() as cancellation:
            with tempfile.TemporaryDirectory(prefix="cer-proof.", dir="/tmp") as work:
                verify(repo, Path(work), proof, cancellation)
            cancellation.check()
    except (RuntimeError, OSError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        print(f"Verifier failed: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
