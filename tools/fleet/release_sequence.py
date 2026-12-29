# SPDX-License-Identifier: AGPL-3.0-only
"""CI example: review a staged correction, exact rollback and fresh restoration."""
from dataclasses import dataclass
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import subprocess

from recovery_handoff import _digest, _fingerprint

STAGES = ("reference", "submitted", "proposal", "rollback", "restored")


@dataclass(frozen=True)
class Stage:
    """Producer record, kept outside the exported evidence under trusted control."""
    ordinal: int
    run_id: str
    build_id: str
    jobs: tuple[str, ...]
    digest: str


def _package(folder):
    root = Path(folder)
    if root.is_symlink() or not root.is_dir():
        raise ValueError("Missing or linked release")
    files, directories = _fingerprint(root)
    if any((root / name).stat().st_nlink != 1 for name in files):
        raise ValueError("Linked release member")
    return files, directories


def fingerprint(folder):
    """Record this at collection, including the rejected run's full evidence."""
    return _digest(_package(folder))


def unique(items):
    result = dict(items)
    if len(items) != len(result):
        raise ValueError("Repeated JSON key")
    return result


def _verify(cli, folder, requirements, stage, pin):
    proc = subprocess.run(
        [cli, "fleet", "verify", "--release", folder, "--requirements", requirements, "--json"],
        capture_output=True, timeout=30,
    )
    passed = stage != "submitted"
    if proc.returncode != (0 if passed else 1) or proc.stderr:
        raise ValueError(f"{stage}: unexpected verdict or incomplete release")
    doc = json.loads(proc.stdout, object_pairs_hook=unique)
    if (doc["version"] != 1 or doc["ok"] is not passed
            or (doc["run_id"], doc["build_id"]) != (pin.run_id, pin.build_id)):
        raise ValueError(f"{stage}: wrong run, build or verdict")
    # A release-wide error can block verification before the first job.
    # Only a complete per-job comparison can establish a submitted rejection.
    if doc["errors"] or len(doc["checks"]) != len(pin.jobs):
        raise ValueError(f"{stage}: incomplete coverage")
    mismatches = any(row["mismatches"] for row in doc["checks"])
    if passed and mismatches:
        raise ValueError(f"{stage}: unexpected discrepancies")
    if not passed and not mismatches:
        raise ValueError("submitted: no rejection evidence")
    return doc


def _closed_failures(folder, ci, report, expected):
    """Reconcile explicit failed observations and independently pinned exits."""
    failure_fields = {"exit.json", "result.json", "receipt.json",
                      "missing or invalid vendor report", "fleet-results.json"}
    if expected is None:
        expected = {}
    if not isinstance(expected, dict):
        raise ValueError("Expected a mapping of supervised exits")

    def read(path):
        return json.loads(path.read_bytes(), object_pairs_hook=unique)

    root = folder / "qualification"
    receipts = read(root / "fleet-results.json")["receipts"]
    cases = {(c["unit"], c["model"], c["firmware"]): c["job"] for c in ci["cases"]}
    if len(receipts) != len(cases) or len(report["checks"]) != len(cases):
        raise ValueError("Incomplete submitted coverage")
    pending = dict(expected)
    for row in report["checks"]:
        # The project assesses public report values after coverage is checked.
        if all(key.startswith("report.") for key in row["mismatches"]):
            continue
        target = {k: row[k] for k in ("unit", "model", "firmware")}
        job = cases[tuple(target.values())]
        attempt = root / job
        actual = read(attempt / "exit.json")
        if type(actual) is not int or read(attempt / "request.json") != target:
            raise ValueError("Invalid submitted launch")
        result = attempt / "result.json"
        vendor = folder / "reports" / (job + ".json")
        receipt = read(attempt / "receipt.json")
        if not isinstance(receipt, dict):
            raise ValueError("Invalid submitted receipt")
        if actual == 0:
            # The verifier compares against success, so even a complete fail
            # differs in all three documents. Require one consistent observation.
            differences = {k for k in row["mismatches"] if not k.startswith("report.")}
            if differences != {"result.json", "receipt.json", "fleet-results.json"}:
                raise ValueError("Incomplete submitted failure")
            data, observation = read(result), read(vendor)
            if not isinstance(data, dict) or not isinstance(observation, dict):
                raise ValueError("Missing submitted observation")
            count = data.get("commands")
            claim = dict(job=job, status="fail", commands=count)
            for key in target:
                claim["observed_" + key] = observation.get(ci[key + "_field"])
            closed = dict(target, **claim, run_id=ci["run_id"], build_id=ci["build_id"])
            if (observation.get(ci["session_field"]) != job or data != claim
                    or type(count) is not int or not 0 <= count < 2**64
                    or type(receipt.get("commands")) is not int
                    or receipt != closed or receipts.count(closed) != 1):
                raise ValueError("Inconsistent submitted failure")
            continue
        code = pending.pop(job, None)
        if (type(code) is not int or not 1 <= code < 124 or actual != code
                or set(row["mismatches"]) != failure_fields
                or result.exists() or vendor.exists()):
            raise ValueError("Expected a closed failure without an observation")
        unknown = dict(target, job=job, run_id=ci["run_id"], build_id=ci["build_id"],
                       observed_unit=None, observed_model=None, observed_firmware=None,
                       status="unverified", commands=receipt.get("commands"))
        # Historic zero is a placeholder, never proof of inactivity.
        count = unknown["commands"]
        if ((count is not None and (type(count) is not int or count != 0))
                or receipt != unknown or receipts.count(receipt) != 1):
            raise ValueError("Missing or inconsistent unverified receipt")
    if pending:
        raise ValueError("Unmatched supervised exit")


def _ordered(pins):
    if set(pins) != set(STAGES):
        raise ValueError("Missing or extra stage")
    ids = set()
    last = -1
    for stage in STAGES:
        pin = pins[stage]
        if (type(pin.ordinal) is not int or pin.ordinal <= last
                or not re.fullmatch(r"[A-Za-z0-9_.-]{1,128}", pin.run_id)
                or not re.fullmatch(r"[a-f0-9]{64}", pin.build_id)
                or not pin.jobs or any(not re.fullmatch(r"[a-f0-9]{32}", j) for j in pin.jobs)):
            raise ValueError(f"{stage}: invalid or unordered producer record")
        last = pin.ordinal
        for key in (pin.run_id, *pin.jobs):
            if key in ids:
                raise ValueError(f"{stage}: reused run or job")
            ids.add(key)
    for previous, current in (("reference", "rollback"), ("proposal", "restored")):
        if pins[previous].build_id != pins[current].build_id:
            raise ValueError(f"{current}: did not restore {previous}")


def review_sequence(evidence, trusted, pins, *, check_project, submitted_exits=None, cli="cerulion"):
    """Return a deterministic handoff only after verifying all five stages.

    The trusted project callback must check CI closure, the reason for holding
    submitted, domain behavior and active inputs. Only a literal True passes.
    Neither the executable nor the callback may come from the evidence tree.
    """
    root, policy = Path(evidence), Path(trusted)
    _ordered(pins)
    if root.is_symlink() or set(p.name for p in root.iterdir()) != set(STAGES):
        raise ValueError("Expected only the five release folders")
    if policy.resolve().is_relative_to(root.resolve()):
        raise ValueError("Keep CI requirements outside the evidence tree")
    lines = ["# Staging recovery", "", "Submitted held. Exact rollback and fresh restoration verified.", "",
             "| Stage | Verdict | Run | Build | Jobs |", "|---|---|---|---|---:|"]
    results = {}

    for stage in STAGES:
        folder, pin = root / stage, pins[stage]
        requirements = policy / (stage + ".json")
        if fingerprint(folder) != pin.digest or requirements.resolve().is_relative_to(root.resolve()):
            raise ValueError(f"{stage}: changed release or untrusted requirements path")
        ci = json.loads(requirements.read_bytes(), object_pairs_hook=unique)
        if (ci["run_id"] != pin.run_id or sorted(c["job"] for c in ci["cases"]) != sorted(pin.jobs)):
            raise ValueError(f"{stage}: CI assignments differ")
        doc = _verify(cli, folder, requirements, stage, pin)
        if stage == "submitted":
            _closed_failures(folder, ci, doc, submitted_exits)
        results[stage] = doc
        verdict = "verified" if doc["ok"] else "held"
        lines.append(f"| {stage} | {verdict} | `{pin.run_id}` | `{pin.build_id}` | {len(pin.jobs)} |")
    if check_project(root, results) is not True:
        raise ValueError("Project checks did not pass")
    if any(fingerprint(root / stage) != pins[stage].digest for stage in STAGES):
        raise ValueError("Evidence changed during review")
    lines.extend(["", "Record cause, decision and residual risks separately. No deployment authorization.", ""])
    return "\n".join(lines)


def _active_state(inputs, inventory):
    if (inventory.is_symlink() or not inventory.is_file()
            or inventory.stat().st_nlink != 1):
        raise ValueError("Expected an ordinary inventory file")
    files, directories = _package(inputs)
    return files, directories, sha256(inventory.read_bytes()).digest()


def _drift(active, expected, inventory, requirements):
    """Describe both differences using only names from the verified release."""
    details = []
    actual, dirs, targets = active
    approved, tree, digest = expected
    changed = [json.dumps(k) for k in sorted(approved) if actual.get(k) != approved[k]]
    if changed:
        details.append("changed or missing inputs (up to 8): " + ", ".join(changed[:8]))
    if dirs != tree or actual.keys() - approved.keys():
        details.append("input tree membership differs")
    if targets != digest:
        details.append("active inventory differs")
        try:
            pairs = json.loads(inventory.read_bytes(), object_pairs_hook=unique)["pairs"]
        except (KeyError, TypeError, ValueError, RecursionError):
            pairs = None
        if isinstance(pairs, list):
            keys = ("unit", "model", "firmware")
            rows = {tuple(p[k] for k in keys) for p in pairs if isinstance(p, dict)
                    and all(isinstance(p.get(k), str) for k in keys)}
            ci = json.loads(requirements.read_bytes(), object_pairs_hook=unique)
            missing = ["/".join(c[k] for k in keys) for c in ci["cases"]
                       if tuple(c[k] for k in keys) not in rows]
            if missing:
                details.append("missing approved unit/model/firmware (up to 8): "
                               + ", ".join(missing[:8]))
    return "Active copy differs from restoration: " + "; ".join(details)


def _workspace_exports(folder, policy):
    """Require a closed set of CI records and declared report fields."""
    if {p.name for p in policy.iterdir()} != {s + ".json" for s in STAGES}:
        raise ValueError("Expected only the five CI requirements files")
    for stage in STAGES:
        lock = folder / stage / "qualification" / ".lock"
        if lock.exists() and (not lock.is_file() or lock.stat().st_size):
            raise ValueError(f"{stage}: unexpected collector lock contents")
        ci = json.loads((policy / (stage + ".json")).read_bytes(), object_pairs_hook=unique)
        mapped = {ci[k] for k in ("unit_field", "model_field", "firmware_field", "session_field")}
        if "decisions_field" in ci:
            mapped.add(ci["decisions_field"])
        allowed = {row["job"]: mapped.union(row["fields"]) for row in ci["cases"]}
        for path in (folder / stage / "reports").iterdir():
            report = json.loads(path.read_bytes(), object_pairs_hook=unique)
            if not isinstance(report, dict) or report.keys() - allowed[path.stem]:
                raise ValueError(f"{stage}: undeclared vendor report fields")


def review_workspace(evidence, trusted, records, *, active_inputs, active_inventory,
                     check_project, submitted_exits=None, cli="cerulion"):
    """Review a staged sequence and compare a separate, immutable active copy.

    records is a trusted JSON file mapping stage names to Stage fields.
    The project still confirms application behavior and the rejection cause.
    """
    root, record = Path(evidence), Path(records)
    inputs, inventory = Path(active_inputs), Path(active_inventory)
    for path in (record, inputs, inventory):
        if path.is_symlink() or path.resolve().is_relative_to(root.resolve()):
            raise ValueError("Keep producer records and active files outside the evidence")
    before = _active_state(inputs, inventory)
    raw = record.read_bytes()
    rows = json.loads(raw, object_pairs_hook=unique)
    pins = {name: Stage(**row) for name, row in rows.items()}
    affected = []

    def confirm(folder, results):
        _workspace_exports(folder, Path(trusted))
        restored = folder / "restored"
        expected = _active_state(restored / "inputs", restored / "inventory.json")
        if before != expected:
            raise ValueError(_drift(before, expected, inventory, Path(trusted) / "restored.json"))
        affected.extend(row["unit"] for row in results["submitted"]["checks"]
                        if row["mismatches"])
        return check_project(folder, results)

    note = review_sequence(root, trusted, pins, check_project=confirm,
                           submitted_exits=submitted_exits, cli=cli)
    if record.read_bytes() != raw or _active_state(inputs, inventory) != before:
        raise ValueError("Producer record or active files changed during review")
    lines = ["Active inputs and inventory match the restored release."]
    if affected:
        lines.append("Submitted discrepancies by unit: " + ", ".join(sorted(set(affected))))
    return note + "\n" + "\n".join(lines) + "\n"


def prepare_recovery(source, destination, trusted, records, *, evidence, active_inputs,
                     active_inventory, check_project, submitted_exits=None, cli="cerulion"):
    """Stage a complete copy in a new private directory. Never update the source.

    The three layout names are distinct top-level entries. This operation
    corrects file contents only. Membership changes require separate review.
    Use immutable ordinary files and an exclusive destination parent.
    """
    src, dest = Path(source), Path(destination)
    names = (evidence, active_inputs, active_inventory)
    if len(set(names)) != 3 or any(not name or name == ".." or Path(name).name != name
                                   for name in names):
        raise ValueError("Expected three distinct top-level names")
    if dest.resolve().is_relative_to(src.resolve()):
        raise ValueError("Choose a new destination outside the original")
    original, directories = _package(src)
    expected = original.copy()
    restored = src / evidence / "restored"
    current, folders, _ = _active_state(src / active_inputs, src / active_inventory)
    desired, layout, _ = _active_state(restored / "inputs", restored / "inventory.json")
    if current.keys() != desired.keys() or folders != layout:
        raise ValueError("Review changed input membership before copying")
    replacements = {f"{active_inputs}/{k}": restored / "inputs" / k for k in desired}
    replacements[active_inventory] = restored / "inventory.json"
    changes = {}
    for name, path in replacements.items():
        expected[name] = original[path.relative_to(src).as_posix()]
        if expected[name] != original[name]:
            changes[name] = dict(before=original[name], after=expected[name])
    if not changes:
        raise ValueError("No active differences to recover")

    dest.mkdir(mode=0o700)
    try:
        # Do not inherit read-only source modes: correction and cleanup both
        # require a writable private copy. Parents precede their children.
        for name in directories:
            (dest / name).mkdir(mode=0o700)
        for name in original:
            shutil.copyfile(src / name, dest / name, follow_symlinks=False)
            if (dest / name).is_symlink():
                raise ValueError("Linked source during copy")
            (dest / name).chmod(0o600 | ((src / name).stat().st_mode & 0o100))
        if _package(dest) != (original, directories):
            raise ValueError("Incomplete source copy")
        for name in changes:
            shutil.copyfile(replacements[name], dest / name)
        note = review_workspace(dest / evidence, trusted, records,
                                active_inputs=dest / active_inputs,
                                active_inventory=dest / active_inventory,
                                check_project=check_project, submitted_exits=submitted_exits,
                                cli=cli)
        if (_package(src) != (original, directories)
                or _package(dest) != (expected, directories)):
            raise ValueError("Original or recovery copy changed during review")
    except BaseException:
        shutil.rmtree(dest)
        raise
    return dict(files=len(expected), changes=changes, note=note)
