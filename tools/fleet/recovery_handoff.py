# SPDX-License-Identifier: AGPL-3.0-only
"""Example CI adapter. The project owns the independent verifier and release gate."""

from dataclasses import dataclass
from hashlib import sha256
from html import escape
import json
from pathlib import Path
import re
import subprocess
from urllib.parse import quote


@dataclass(frozen=True)
class Observation:
    unit: str
    model: str
    firmware: str
    commands: int
    status: str
    decisions: tuple = ()


def _recovery_note(baseline, candidate, recovery, *, verify, cli):
    """Return Markdown only if the archived receipts and independent traces agree.

    verify(folder, run_id) must check that exact run and return a mapping from
    requested (unit, model, firmware) to independently observed Observation.
    Raise on an incomplete trace, unexpected behavior or any uncertainty.
    """
    folders = dict(baseline=Path(baseline), candidate=Path(candidate), recovery=Path(recovery))

    def compare():
        argv = [cli, "fleet", "diff", "--json"]
        for name, folder in folders.items():
            argv.extend(["--" + name, folder])
        return subprocess.run(argv, check=True, stdout=subprocess.PIPE, timeout=30).stdout

    raw = compare()
    diff = json.loads(raw)
    if diff["version"] != 1 or diff["recovery"]["restored"] is not True:
        raise ValueError("Expected a verified return to the baseline build")
    rows = diff["recovery"]["cases"]
    cases = {(r["unit"], r["model"], r["firmware"]): r for r in rows}
    if not cases or len(cases) != len(rows):
        raise ValueError("Empty or repeated case")

    lines = [
        "# Fleet recovery evidence",
        "",
        "The saved candidate was blocked. The recovered run verified the exact baseline build.",
        "The project verifier checked independent traces against each receipt below.",
        "The original CI gate and the release decision remain separate.",
        "",
        "## Changes from the baseline to the candidate",
        "",
    ]
    changes = [f"{entry['change']}: {entry['path']}" for entry in diff["files"]]
    changes.extend("changed: " + field for field in diff["changed"])
    for change in changes or ["No declared input differences."]:
        lines.append("- <code>" + escape(change) + "</code>")

    for name, folder in folders.items():
        run = diff[name]
        lines.extend([
            "", "## " + name.title(), "",
            f"Run: `{run['run_id']}`  ",
            f"Build: `{run['build_id']}`", "",
            "| Requested unit / model / firmware | Observed unit / model / firmware | Commands | Result |",
            "|---|---|---:|---|",
        ])
        observations = verify(folder, run["run_id"])
        expected = {key for key, row in cases.items() if row[name] is not None}
        if not isinstance(observations, dict) or observations.keys() != expected:
            raise ValueError(f"{name}: trace coverage differs from inventory")
        for key in sorted(expected):
            case = cases[key][name]
            claim = case["receipt"]
            if claim is None or claim["reported_commands"] is None:
                raise ValueError(f"{name}: missing or unverified receipt for {key}")
            actual = observations[key]
            if (type(actual) is not Observation or type(actual.commands) is not int
                    or actual != Observation(claim["observed_unit"], claim["observed_model"],
                                             claim["observed_firmware"], claim["reported_commands"],
                                             claim["status"], tuple(claim.get("decisions", ())))):
                raise ValueError(f"{name}: trace does not match receipt for {key}")
            address = " / ".join((actual.unit, actual.model, actual.firmware))
            lines.append(f"| {' / '.join(key)} | {address} | {actual.commands} | {case['state']} |")
        for key in sorted(expected):
            labels = observations[key].decisions
            if labels:
                lines.append(f"\nReported decisions for `{' / '.join(key)}`: `{', '.join(labels)}`")

    if compare() != raw:
        raise ValueError("Saved comparison changed during trace verification")
    return "\n".join(lines), diff


def _fingerprint(root):
    """Cover only the curated evidence directory, never an entire workspace."""
    files = {}
    directories = []
    for path in sorted(root.rglob("*")):
        if path.is_symlink() or not (path.is_dir() or path.is_file()):
            raise ValueError("Expected ordinary files in the evidence directory")
        name = path.relative_to(root).as_posix()
        if path.is_dir():
            directories.append(name)
        else:
            files[name] = sha256(path.read_bytes()).hexdigest()
    if not files:
        raise ValueError("Missing evidence")
    return files, directories


def _digest(tree):
    return sha256(json.dumps(tree, sort_keys=True).encode()).hexdigest()


_PUBLISH = object()


def handoff(root, *, verify, check_ci, cli="cerulion", expected_digest=_PUBLISH):
    """Publish REVIEW.md or reproduce it against a digest from trusted CI.

    Stage only public test artifacts under evidence/{baseline,candidate,recovery}.
    check_ci(evidence) checks original gate outcomes and input provenance and
    returns the relative names of files the reviewer should be able to open.
    Neither callback nor the CLI is loaded from the supplied artifact.
    """
    return _handoff(Path(root), verify, check_ci, cli, expected_digest)[0]


def _handoff(root, verify, check_ci, cli, expected_digest):
    evidence = root / "evidence"
    report = root / "REVIEW.md"
    if root.is_symlink() or evidence.is_symlink() or report.is_symlink():
        raise ValueError("Linked handoff path")
    tree = _fingerprint(evidence)
    files, _ = tree
    fingerprint = _digest(tree)
    if expected_digest is not _PUBLISH and fingerprint != expected_digest:
        raise ValueError("Evidence differs from CI")

    stages = ("baseline", "candidate", "recovery")
    paths = [evidence / stage / "qualification" for stage in stages]
    links = sorted(check_ci(evidence))
    if not links or any(name not in files for name in links):
        raise ValueError("Missing CI evidence link")
    body, diff = _recovery_note(*paths, verify=verify, cli=cli)
    lines = [body, "", "## Project CI", "",
             "The project checked the archived CI results and input provenance.", ""]
    for name in links:
        lines.append(f"- [{quote(name)}](evidence/{quote(name)})")
    lines.extend(["", "## Reviewer decision", "",
                  "Record cause, decision and residual risk separately. This snapshot does not cover later edits or authorize deployment.", ""])
    data = "\n".join(lines).encode()
    if _fingerprint(evidence) != tree:
        raise ValueError("Evidence changed during review")
    if expected_digest is _PUBLISH:
        with report.open("xb") as output:
            output.write(data)
    else:
        if not report.is_file():
            raise ValueError("Missing REVIEW.md. Obtain a fresh CI export")
        supplied = report.read_bytes()
        if supplied != data:
            # Explain a mismatched export only after rejecting it. Never print
            # supplied Markdown or use it to determine a successful result.
            different = []
            for stage in stages:
                header = f"## {stage.title()}\n\nRun: ".encode()
                if supplied.count(header) == 1:
                    line = supplied.split(header, 1)[1].partition(b"\n")[0]
                    if line.strip() != f"`{diff[stage]['run_id']}`".encode():
                        different.append(stage)
            reason = "Run ID line differs for " + ", ".join(different) if different else "Content differs"
            raise ValueError(f"Review does not reproduce. {reason}. Obtain a matched CI export")
    return fingerprint, diff


def review_queue(root, pins, *, verify, check_ci, cli="cerulion"):
    """Return one result per expected attachment. Never infer the list from disk.

    Supply a mapping of distinct ticket labels to digests from the trusted CI
    job. A blocked attachment has only an error, never a partial report.
    """
    if not isinstance(pins, dict) or not pins:
        raise ValueError("Missing trusted ticket list")
    for label, pin in pins.items():
        if not isinstance(label, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,127}", label):
            raise ValueError("Invalid ticket label")
        if not isinstance(pin, str) or not re.fullmatch(r"[a-f0-9]{64}", pin):
            raise ValueError(f"{label}: missing trusted CI digest")
    if len(set(pins.values())) != len(pins):
        raise ValueError("Repeated CI evidence digest")

    results = {}
    for label, pin in pins.items():
        try:
            _, diff = _handoff(Path(root) / label, verify, check_ci, cli, pin)
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            results[label] = {"blocked": str(exc) or type(exc).__name__}
        else:
            results[label] = {"comparison": diff, "report": f"{label}/REVIEW.md"}
    return results
