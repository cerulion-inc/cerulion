# SPDX-License-Identifier: AGPL-3.0-only
"""Collect unit-level fleet evidence from an explicit, trusted CI test command."""
from collections import deque
from concurrent.futures import FIRST_COMPLETED, ThreadPoolExecutor, wait
from contextlib import ExitStack, closing, contextmanager, suppress
import fcntl
import hashlib
import heapq
import json
import os
from pathlib import Path
import re
import secrets
import select
import signal
import stat
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace


def valid_decisions(values):
    return (isinstance(values, list) and 1 <= len(values) <= 64
            and all(isinstance(v, str) and re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,63}", v)
                    for v in values))


def record(*, unit, model, firmware, status, commands, decisions=None):
    """Call after checking the actual observations in a launch test."""
    result = dict(job=os.environ["FLEET_JOB"], observed_unit=unit,
                  observed_model=model, observed_firmware=firmware,
                  status=status, commands=commands)
    if decisions is not None:
        if status != "pass" or not valid_decisions(decisions):
            raise ValueError("Only passing observations can record 1-64 public decision labels")
        result["decisions"] = decisions
    with Path(os.environ["FLEET_RESULT"]).open("x") as f:
        json.dump(result, f, allow_nan=False)


def compare_fields(report, expected):
    """Match selected JSON observations without coercing numbers or booleans."""
    if (not isinstance(expected, dict) or not expected or not isinstance(report, dict)
            or not all(isinstance(k, str) and re.fullmatch(r"[A-Za-z_][A-Za-z0-9_.-]{0,63}", k)
                       for k in expected)):
        raise ValueError("Supply a nonempty mapping of public field names to approved values")

    def same(a, b):
        return json.dumps(a, allow_nan=False, sort_keys=True) == json.dumps(b, allow_nan=False, sort_keys=True)

    differences = []
    for key, wanted in expected.items():
        if key not in report:
            differences.append(key + " missing")
        elif not same(report[key], wanted):
            actual = report[key]
            if isinstance(actual, list) and isinstance(wanted, list):
                positions = [str(i+1) for i in range(max(len(wanted), len(actual)))
                             if not same(actual[i:i+1], wanted[i:i+1])]
                differences.append(key + " positions: " + ", ".join(positions[:64])
                                   + (" ..." if len(positions) > 64 else ""))
            else:
                differences.append(key)
    if differences:
        raise ValueError("Report differs from approved fields: " + "; ".join(differences))


_NO_REFERENCE = object()


def run_json_test(command, *, unit_env, session_env, report_env, session_field,
                  identity_fields, check, report_dir=None, decisions_field=None,
                  expected_fields=_NO_REFERENCE):
    """Run a trusted vendor test and record its independently checked JSON output.

    check(report) must validate the application outcome and return (status, commands).
    The fleet collector supervises the whole process group, including this child.
    """
    names = (unit_env, session_env, report_env)
    if (not all(isinstance(k, str) and re.fullmatch(r"[A-Z_][A-Z0-9_]*", k)
                and k not in os.environ for k in names) or len(set(names)) != 3):
        raise ValueError("Supply three distinct, unused vendor environment names")
    if not isinstance(identity_fields, (list, tuple)) or len(identity_fields) != 3:
        raise ValueError("Map the observed unit, model and firmware fields")
    fields = (session_field, *identity_fields)
    if not all(isinstance(k, str) and k for k in fields) or len(set(fields)) != 4:
        raise ValueError("Supply separate session and identity fields")
    if decisions_field is not None and (not isinstance(decisions_field, str)
                                        or not decisions_field or decisions_field in fields):
        raise ValueError("Supply a separate public decisions field")
    if not isinstance(command, (list, tuple)) or not command or not callable(check):
        raise ValueError("Supply an argument list and an application check")

    job = os.environ["FLEET_JOB"]
    parent = Path(os.environ["FLEET_RESULT"]).parent if report_dir is None else Path(report_dir)
    report = parent.absolute() / f"{job}.json"
    if not parent.is_dir() or report.is_symlink() or report.exists():
        raise ValueError(f"Expected a fresh report path: {report}")
    env = dict(os.environ)
    # Only the adapter may write the collector's result. Pass the vendor its
    # own report path and session instead of the collector's recording API.
    del env["FLEET_RESULT"]
    env.update({unit_env: env["FLEET_UNIT"], session_env: job, report_env: str(report)})
    subprocess.run(command, env=env, check=True)
    data = load(report)
    if not isinstance(data, dict) or data.get(session_field) != job:
        raise ValueError("Vendor report does not match this session")
    unit, model, firmware = (data[k] for k in identity_fields)
    if expected_fields is not _NO_REFERENCE:
        compare_fields(data, expected_fields)
    decisions = None
    if decisions_field is not None and decisions_field in data:
        if not valid_decisions(data[decisions_field]):
            raise ValueError("Invalid decision labels")
        decisions = data[decisions_field].copy()
    status, commands = check(data)
    if status == "pass" and decisions_field is not None and decisions is None:
        raise ValueError("No decisions reported by passing test")
    record(unit=unit, model=model, firmware=firmware, status=status, commands=commands,
           decisions=decisions)


def sync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def save(path, value):
    tmp = path.with_suffix(".tmp")
    with tmp.open("x") as f:
        json.dump(value, f, allow_nan=False, indent=2)
        f.flush()
        os.fsync(f.fileno())
    tmp.replace(path)
    sync_directory(path.parent)


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()


def file_version(info):
    return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns


@contextmanager
def public_file(path, versions):
    # Open each component without following links. Never block opening a FIFO.
    with ExitStack() as stack:
        if re.search(r"(^|/)(\.env|\.ssh|credentials?|secrets?|id_rsa|id_ed25519)([./]|$)|\.(key|pem|p12)$",
                     path.as_posix(), re.IGNORECASE):
            raise ValueError(f"Use only public source or fixture files: {path}")
        parent = None
        for part in path.parts[:-1]:
            try:
                parent = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=parent)
            except OSError as exc:
                raise ValueError(f"Invalid input directory or link: {path}") from exc
            stack.callback(os.close, parent)
        info = os.stat(path.name, dir_fd=parent, follow_symlinks=False)
        if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
            raise ValueError(f"Expected a regular input file without links: {path}")
        flags = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
        with open(path, "rb", opener=lambda _, mode: os.open(path.name, flags, dir_fd=parent)) as f:
            if file_version(os.fstat(f.fileno())) != file_version(info):
                raise ValueError(f"Input changed while opening: {path}")
            versions[path] = file_version(info)
            yield f


def declared_inputs(args, previous=None):
    if not args.runtime_id.strip() or not args.runtime_id.isprintable():
        raise ValueError("Supply a nonempty, nonsecret --runtime-id")
    versions = {}
    with public_file(args.inventory, versions) as f:
        inventory = f.read()
    with public_file(args.inputs, versions) as f:
        names = json.load(f)
    if not isinstance(names, list) or not names:
        raise ValueError("--inputs must list one or more public source or fixture files")
    files = {}
    for name in names:
        if (not isinstance(name, str) or not name.strip() or not name.isprintable()
                or any(c in name for c in "*?[]\\") or name.startswith("/")
                or any(not part or part.startswith((".", "~")) for part in name.split("/"))):
            raise ValueError("List only explicit, relative public files in --inputs")
        if name in files:
            raise ValueError(f"Duplicate input: {name}")
        files[name] = None
    if previous is not None and files.keys() != previous["files"].keys():
        changed = sorted(files.keys() ^ previous["files"].keys())
        raise ValueError(f"Input list changed: {changed[0]}. Start a fresh run.")
    seen = set()
    for name in files:
        path = args.inputs.parent / name
        with public_file(path, versions) as f:
            key = versions[path][:2]
            if key in seen:
                raise ValueError(f"Duplicate input: {name}")
            seen.add(key)
            content = hashlib.sha256()
            for block in iter(lambda: f.read(1024 * 1024), b""):
                content.update(block)
            files[name] = content.hexdigest()
    identity = dict(files=files, inventory=hashlib.sha256(inventory).hexdigest(),
                    runtime=digest(args.runtime_id), command=digest(args.command),
                    collector=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    return inventory, identity, versions


def compare_inputs(expected, current):
    if expected == current:
        return
    if isinstance(current, dict):
        old, new = expected["files"], current["files"]
        for name in sorted(old.keys() | new.keys()):
            if old.get(name) != new.get(name):
                raise ValueError(f"Input changed: {name}. Start a fresh run.")
        for key in ("inventory", "runtime", "command", "collector"):
            if expected.get(key) != current[key]:
                raise ValueError(f"Changed {key}. Start a fresh run.")
    raise ValueError("Test command or saved inputs changed. Start a fresh run.")


def check(args, folder):
    cmd = [args.cli, "fleet", "check", "--json",
           "--inventory", str(folder / "fleet.json"),
           "--evidence", str(folder / "fleet-results.json"),
           "--run-id=" + args.run_id, "--build-id", args.build_id]
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    if p.returncode not in (0, 1) or not p.stdout.strip():
        raise ValueError(p.stderr.strip() or "Fleet check did not return a report")
    report = json.loads(p.stdout)
    if (report["version"] != 2 or report["run_id"] != args.run_id
            or report["build_id"] != args.build_id
            or report["ok"] is not (p.returncode == 0)):
        raise ValueError("Unexpected fleet check report")
    return report


def wait_for_exit(pid, args, deadline):
    # Leave the leader unreaped so its group ID cannot be reused during cleanup.
    if hasattr(os, "waitid"):
        while not args.interrupted and time.monotonic() < deadline:
            status = os.waitid(os.P_PID, pid, os.WEXITED | os.WNOWAIT | os.WNOHANG)
            if status and status.si_pid == pid:
                return True
            time.sleep(0.01)
        return False
    # Older macOS Python lacks waitid. NOTE_EXIT also leaves the child waitable.
    with closing(select.kqueue()) as queue:
        event = select.kevent(pid, filter=select.KQ_FILTER_PROC, flags=select.KQ_EV_ADD,
                              fflags=select.KQ_NOTE_EXIT)
        try:
            queue.control([event], 0, 0)
        except ProcessLookupError:
            return True
        while not args.interrupted and time.monotonic() < deadline:
            if queue.control(None, 1, 0.05):
                return True
        return False


def signal_group(pid, sig):
    try:
        os.killpg(pid, sig)
    except ProcessLookupError:
        pass
    except PermissionError:
        # Darwin returns EPERM for a group containing only the zombie leader.
        # The bounded wait below still requires its exit.
        if sys.platform != "darwin":
            raise


def finish_group(process, graceful):
    if graceful:
        signal_group(process.pid, signal.SIGTERM)
        time.sleep(0.25)
    signal_group(process.pid, signal.SIGKILL)
    process.wait(timeout=2)
    # On Linux we inherit orphans from the isolated group, even under a CI
    # container's non-reaping PID 1. Other Unix systems reparent them to init.
    deadline = time.monotonic() + 2
    with suppress(ChildProcessError):
        while time.monotonic() < deadline:
            if os.waitpid(-process.pid, os.WNOHANG)[0] == 0:
                time.sleep(0.01)
        raise ValueError("Timed out reaping test descendants. Inspect the job log.")


def run_test(args, row, stamp):
    if args.interrupted:
        return None
    job = secrets.token_hex(16)
    attempt = args.out / job
    attempt.mkdir()
    sync_directory(args.out)
    result = attempt / "result.json"
    request = {key: row[key] for key in ("unit", "model", "firmware")}
    save(attempt / "request.json", request)
    env = dict(os.environ, FLEET_JOB=job, FLEET_RESULT=str(result),
               **{"FLEET_" + k.upper(): v for k, v in request.items()})
    if not env.get("ROS_LOG_DIR"):
        logs = attempt / "ros-logs"
        logs.mkdir()
        env["ROS_LOG_DIR"] = str(logs)
    env["PYTHONPATH"] = os.pathsep.join(
        filter(None, [str(Path(__file__).parent), env.get("PYTHONPATH")]))
    print(f"Testing {row['unit']} {row['model']} {row['firmware']}: {attempt / 'test.log'}",
          file=sys.stderr, flush=True)
    with (attempt / "test.log").open("x") as log:
        if args.interrupted:
            return None
        deadline = time.monotonic() + args.timeout_seconds
        p = subprocess.Popen(args.command, env=env, stdout=log, stderr=subprocess.STDOUT,
                             start_new_session=True)
        exited = False
        try:
            exited = wait_for_exit(p.pid, args, deadline) and time.monotonic() < deadline
        finally:
            finish_group(p, graceful=not exited)
        if args.interrupted:
            print("\nFleet test interrupted.", file=log)
            return None
        if not exited:
            message = f"Timeout after {args.timeout_seconds}s for {row['unit']}"
            print("\n" + message, file=log)
            print(message, file=sys.stderr)
            log.flush()
            os.fsync(log.fileno())
    save(attempt / "exit.json", p.returncode if exited else 124)
    receipt = dict(outcome(attempt), **stamp)
    save(attempt / "receipt.json", receipt)
    return receipt, not exited


def load(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"Expected a regular file: {path}")
    return json.loads(path.read_text(), object_pairs_hook=unique_fields)


def valid_observation(data):
    if "decisions" in data and (data["status"] != "pass" or not valid_decisions(data["decisions"])):
        return False
    if data["status"] not in ("pass", "refuse", "fail", "unverified"):
        return False
    if not (data["status"] == "unverified" and data["commands"] is None) and (
            type(data["commands"]) is not int or not 0 <= data["commands"] < 2**64):
        return False
    for key in ("observed_unit", "observed_model", "observed_firmware"):
        value = data[key]
        if value is None and data["status"] == "unverified":
            continue
        if not isinstance(value, str) or not re.fullmatch(r"[A-Za-z0-9_.-]{1,128}", value):
            return False
    return True


def outcome(attempt):
    request = load(attempt / "request.json")
    if request.keys() != {"unit", "model", "firmware"}:
        raise ValueError("Invalid job request")
    job = attempt.name
    result = attempt / "result.json"
    exit_code = load(attempt / "exit.json")
    invalid = dict(job=job, observed_unit=None, observed_model=None, observed_firmware=None,
                   status="unverified", commands=None)
    if type(exit_code) is int and exit_code == 0 and result.is_file():
        try:
            data = load(result)
            if (data.keys() - {"decisions"} == invalid.keys()
                    and data["job"] == job and valid_observation(data)):
                if data["status"] == "unverified":
                    data["commands"] = None
                return dict(request, **data)
        except (ValueError, AttributeError):
            pass
    print(f"Unverified {request['unit']}: inspect {attempt / 'test.log'}", file=sys.stderr)
    return dict(request, **invalid)


def unique_fields(items):
    obj = dict(items)
    if len(obj) != len(items):
        raise ValueError("Repeated field in test output")
    return obj


def blocked(report):
    return report["errors"] or any(
        row["state"] in ("failed", "unverified") for row in report["checks"])


def can_continue_unit(row, receipt):
    if "expected_decisions" in row and row["expected_decisions"] != receipt.get("decisions"):
        return False
    if any(receipt["observed_" + key] != row[key] for key in ("unit", "model", "firmware")):
        return False
    return (receipt["status"] == row["expect"]
            and (receipt["commands"] > 0) == (row["expect"] == "pass"))


def run_cases(args, checks, stamp, evidence, in_progress):
    selected = set(args.unit)
    pending = {}
    for index, row in enumerate(checks):
        if row["state"] == "missing" and (not selected or row["unit"] in selected):
            pending.setdefault(row["unit"], deque()).append(index)
    if not pending:
        return False

    # Individual receipts cannot show an interruption during the final check.
    in_progress.touch(exist_ok=False)
    sync_directory(args.out)

    # Only the head of each unit is eligible. The earliest eligible inventory
    # position wins, preserving serial order with the default of one job.
    ready = [queue.popleft() for queue in pending.values()]
    heapq.heapify(ready)
    running = {}
    completed = {}
    previous = len(evidence["receipts"])

    def publish():
        # Copies may omit the marker. Keep completed jobs visible without
        # claiming success until the private candidate has been validated.
        receipts = evidence["receipts"][:previous]
        for index in sorted(completed):
            receipt = completed[index]
            if can_continue_unit(checks[index], receipt):
                receipt = dict(receipt, status="unverified", commands=None)
                receipt.pop("decisions", None)
            receipts.append(receipt)
        save(args.out / "fleet-results.json", dict(evidence, receipts=receipts))

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        try:
            while running or (ready and not args.interrupted):
                while ready and len(running) < args.jobs and not args.interrupted:
                    index = heapq.heappop(ready)
                    running[pool.submit(run_test, args, checks[index], stamp)] = index
                if not running:
                    break
                done, _ = wait(running, return_when=FIRST_COMPLETED)
                for future in done:
                    index = running.pop(future)
                    result = future.result()
                    if result is None:
                        continue
                    receipt, timed_out = result
                    completed[index] = receipt
                    if timed_out:
                        publish()
                    row = checks[index]
                    queue = pending[row["unit"]]
                    if queue and can_continue_unit(row, receipt):
                        heapq.heappush(ready, queue.popleft())
        except BaseException:
            # A collector error must stop active groups before the pool joins.
            args.interrupted = True
            raise
        finally:
            if completed:
                publish()
    evidence["receipts"].extend(completed[i] for i in sorted(completed))
    return bool(completed)


def lock_output(stack, out, mode):
    if mode == "r+" and (out.is_symlink() or (out / ".lock").is_symlink()
                        or not (out / ".lock").is_file()):
        raise ValueError("Missing or invalid run lock. Start a fresh run.")
    lock = stack.enter_context((out / ".lock").open(mode))
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)


def finalize(args, inventory, evidence, identity, versions):
    # Stage on the destination filesystem so the checked bytes can be
    # published with a single rename, without modifying the public inventory.
    with tempfile.TemporaryDirectory(dir=args.out) as folder:
        candidate = Path(folder)
        (candidate / "fleet.json").write_bytes(inventory)
        results = candidate / "fleet-results.json"
        save(results, evidence)
        report = check(args, candidate)
        if args.inputs is not None:
            _, current, after = declared_inputs(args, identity)
            compare_inputs(identity, current)
            for path, version in versions.items():
                if after.get(path) != version or file_version(path.lstat()) != version:
                    raise ValueError(
                        f"Input changed during testing: {path}. File metadata changed. "
                        "Stage stable copies inside CI before qualifying. Start a fresh run.")
        if args.interrupted:
            raise KeyboardInterrupt
        results.replace(args.out / results.name)
        sync_directory(args.out)
    return report


def collect(args, stack):
    out = args.out
    logs = os.environ.get("ROS_LOG_DIR")
    if logs and out.resolve() in (Path(logs).resolve(), *Path(logs).resolve().parents):
        raise ValueError("Set ROS_LOG_DIR outside --out or unset it for private per-job logs.")
    results = out / "fleet-results.json"
    in_progress = out / ".in-progress"
    if args.resume:
        lock_output(stack, out, "r+")
        if in_progress.exists() or in_progress.is_symlink():
            raise ValueError("Unresolved run. Inspect the job logs before starting a new run.")
        run = load(out / "fleet-run.json")
        previous = load(out / "command.json")
        if isinstance(previous, dict) != (args.inputs is not None):
            raise ValueError("Cannot switch between --inputs and --build-id. Start a fresh run.")
    else:
        run = previous = None
    if args.inputs is not None:
        inventory, identity, versions = declared_inputs(args, previous if args.resume else None)
        args.build_id = digest(identity)
        if args.run_id is None:
            args.run_id = run["run_id"] if args.resume else secrets.token_hex(16)
        print(f"run_id={args.run_id} build_id={args.build_id}", file=sys.stderr, flush=True)
    else:
        if not args.inventory.is_file():
            raise ValueError(f"Expected a regular inventory file: {args.inventory}")
        inventory = args.inventory.read_bytes()
        identity, versions = digest(args.command), None
    stamp = dict(run_id=args.run_id, build_id=args.build_id)
    manifest = dict(version=2, **stamp)
    if args.resume:
        saved = out / "fleet.json"
        compare_inputs(previous, identity)
        if (saved.is_symlink() or not saved.is_file() or saved.read_bytes() != inventory
                or run != manifest or type(run["version"]) is not int):
            raise ValueError("Inventory, run, build or test changed. Start a fresh run.")
        evidence = load(results)
        report = check(args, out)
        recorded = {r["job"] for r in evidence["receipts"]}
        attempts = {p.name for p in out.iterdir() if p.is_dir()}
        if any((out / name).is_symlink() for name in attempts):
            raise ValueError("Linked attempt directory. Start a fresh run.")
        if recorded != attempts:
            raise ValueError("Unresolved attempt. Inspect its log before starting a new run.")
        for receipt in evidence["receipts"]:
            attempt = out / receipt["job"]
            checkpoint = load(attempt / "receipt.json")
            rebuilt = dict(outcome(attempt), **stamp)
            if not (json.dumps(rebuilt, sort_keys=True) == json.dumps(checkpoint, sort_keys=True)
                    == json.dumps(receipt, sort_keys=True)):
                raise ValueError("Saved receipts disagree with job results. Start a fresh run.")
    else:
        evidence = dict(version=2, receipts=[])
        staging = Path(__file__).parent
        (staging / "fleet.json").write_bytes(inventory)
        save(staging / "fleet-results.json", evidence)
        report = check(args, staging)
    unknown = set(args.unit) - {r["unit"] for r in report["checks"]}
    if unknown:
        raise ValueError(f"Unknown unit: {', '.join(sorted(unknown))}. Check the inventory.")
    if not args.resume:
        try:
            out.mkdir(mode=0o700, parents=True)
        except FileExistsError:
            raise ValueError(f"{out} already exists. Use a new --out or --resume for missing cases.") from None
        lock_output(stack, out, "x")
        (out / "fleet.json").write_bytes(inventory)
        save(out / "fleet-run.json", manifest)
        save(out / "command.json", identity)
        save(results, evidence)

    # The checker validated these same bytes. Keep references private to
    # scheduling, not in the request passed to each test.
    for row, pair in zip(report["checks"], json.loads(inventory)["pairs"]):
        if "expected_decisions" in pair:
            row["expected_decisions"] = pair["expected_decisions"]
    changed = not blocked(report) and run_cases(args, report["checks"], stamp, evidence, in_progress)
    if args.interrupted:
        raise KeyboardInterrupt
    if changed:
        report = finalize(args, inventory, evidence, identity, versions)
        in_progress.unlink()
        sync_directory(out)
    for row in report["checks"]:
        print("{unit} {model} {firmware}: {state}. {reason}".format(**row))
    for error in report["errors"]:
        print(error, file=sys.stderr)
    if blocked(report):
        print(f"Inspect failed jobs in {out}. Start a fresh run after correction.", file=sys.stderr)
    elif not report["ok"]:
        print("Repeat with --resume and no --unit filter to run missing cases.", file=sys.stderr)
    return 0 if report["ok"] else 1


def main():
    cli, inventory, out, inputs, options, *command = sys.argv[1:]
    args = SimpleNamespace(cli=cli, inventory=Path(inventory), out=Path(out).absolute(),
                           inputs=Path(inputs) if inputs else None,
                           command=command, interrupted=False, **json.loads(options))

    def interrupt(signum, frame):
        args.interrupted = True

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    signal.signal(signal.SIGCHLD, signal.SIG_DFL)
    try:
        if sys.platform.startswith("linux"):
            import ctypes
            # PR_SET_CHILD_SUBREAPER applies only to this collector.
            if ctypes.CDLL(None).prctl(36, 1, 0, 0, 0) != 0:
                raise ValueError("Cannot supervise test descendants")
        if not command or not command[0]:
            raise ValueError("Supply -- followed by a trusted test command")
        with ExitStack() as stack:
            return collect(args, stack)
    except KeyboardInterrupt:
        print("Fleet test interrupted. Inspect the job log and reconcile unfinished attempts before retrying.", file=sys.stderr)
        return 130
    except (OSError, ValueError, KeyError, TypeError, AttributeError, subprocess.SubprocessError) as exc:
        print(f"Cannot collect fleet evidence: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
