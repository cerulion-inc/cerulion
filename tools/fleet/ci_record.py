# SPDX-License-Identifier: AGPL-3.0-only
"""CI example. Keep the approved plan and launch events outside the release."""
from hashlib import sha256
import json
import os
import re
import subprocess


_TARGET = ("unit", "model", "firmware")


def prepare(run_id, ci_build, *, inventory, inputs, runtime_id, command, cli="cerulion"):
    """Fingerprint a stable, independently approved tree before running tests."""
    if not re.fullmatch(r"[A-Za-z0-9_.-]{1,128}", run_id):
        raise ValueError("Invalid run ID")
    if not re.fullmatch("[0-9a-f]{64}", ci_build):
        raise ValueError("Expected the CI build SHA256")
    query = [cli, "fleet", "fingerprint", "--inventory", inventory, "--inputs", inputs,
             "--runtime-id", runtime_id, "--", *command]
    doc = json.loads(subprocess.check_output(query, timeout=60))
    manifest = doc["manifest"]
    if manifest["files"].get("ci-build.sha256") != sha256(ci_build.encode("ascii")).hexdigest():
        raise ValueError("Declare ci-build.sha256 with the exact approved build ID and no newline")
    return dict(run_id=run_id, build_id=doc["build_id"], files=manifest["files"],
                inventory_sha256=manifest["inventory"])


def assignment(run_id):
    """Record at entry to the trusted fixture, before the station test starts."""
    event = {k: os.environ["FLEET_" + k.upper()] for k in (*_TARGET, "job")}
    return dict(event, run_id=run_id)


def requirements(plan, expected, events):
    """Join protected launch events to the reviewed cases. Never read a receipt."""
    jobs = set()
    assigned = {}
    for event in events:
        key = tuple(event[k] for k in _TARGET)
        job = event["job"]
        if (event["run_id"] != plan["run_id"] or key in assigned or job in jobs
                or not re.fullmatch("[0-9a-f]{32}", job)):
            raise ValueError("Wrong run or ambiguous job assignment")
        assigned[key] = job
        jobs.add(job)
    if set(expected) & set(plan) or not assigned:
        raise ValueError("Keep build pins separate from project expectations")
    cases = []
    for row in expected["cases"]:
        key = tuple(row[k] for k in _TARGET)
        if "job" in row or key not in assigned:
            raise ValueError("Missing, repeated or preassigned case")
        cases.append(dict(row, job=assigned.pop(key)))
    if assigned:
        raise ValueError("Unexpected assignment")
    return dict(expected, **plan, cases=cases)


def delivery_stage(name, ordinal, export, requirements, *, same_build_as=None):
    """Seal an immutable, already verified producer export before transport."""
    from pathlib import Path
    if (not re.fullmatch("[a-z0-9_-]{1,64}", name) or type(ordinal) is not int
            or not 0 <= ordinal < 2**64):
        raise ValueError("Invalid stage name or ordinal")
    tree = sha256(b"cerulion-fleet-tree-v2\0")

    def visit(folder, depth):
        if folder.is_symlink() or not folder.is_dir() or depth > 64:
            raise ValueError("Expected ordinary staged directories")
        for path in sorted(folder.iterdir(), key=lambda p: p.name):
            if path.is_symlink() or path.name == ".in-progress":
                raise ValueError("Linked or incomplete export")
            name = path.name.encode("utf-8") + b"\0"
            if path.is_dir():
                tree.update(b"D" + name)
                visit(path, depth + 1)
                tree.update(b"E")
            elif path.is_file() and path.stat().st_nlink == 1:
                digest = sha256()
                with path.open("rb") as stream:
                    for block in iter(lambda: stream.read(1024 * 1024), b""):
                        digest.update(block)
                tree.update(b"F" + name + digest.digest())
            else:
                raise ValueError("Expected ordinary export files")

    visit(Path(export), 0)
    row = dict(name=name, ordinal=ordinal, sha256=tree.hexdigest(), requirements=requirements)
    if same_build_as is not None:
        row["same_build_as"] = same_build_as
    return row
