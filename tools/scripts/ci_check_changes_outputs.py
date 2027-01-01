#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Validate changed-path classifier outputs before publishing them to GitHub."""

import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

REQUIRED = ("packaging", "code", "docs", "pkgs", "python_macos", "android", "timer")
OPTIONAL = ("full_workspace",)
CLASSES = REQUIRED + OPTIONAL
PACKAGE = re.compile(r"[A-Za-z0-9_-]+")
# The classifier keeps these three human-readable diagnostics on stdout.
DIAGNOSTIC = re.compile(r"selection: (?:reason=|python-macos |android ).*")


class InvalidOutputs(ValueError):
    """The classifier did not produce its promised outputs."""


def read_classes(path):
    values = {}
    contents = path.read_bytes().decode("utf-8")
    if "\r" in contents:
        raise InvalidOutputs("classifier output must not contain carriage returns")
    for number, line in enumerate(contents.removesuffix("\n").split("\n"), 1):
        if DIAGNOSTIC.fullmatch(line):
            continue
        key, equals, value = line.partition("=")
        if not equals or key not in CLASSES:
            raise InvalidOutputs(f"line {number}: expected a known key=value output")
        if key in values:
            raise InvalidOutputs(f"line {number}: duplicate {key} output")
        values[key] = value
    return values


def validate(values):
    missing = [key for key in REQUIRED if key not in values]
    if missing:
        raise InvalidOutputs(f"missing required output(s): {', '.join(missing)}")
    for key, value in values.items():
        if key != "pkgs" and value not in ("true", "false"):
            raise InvalidOutputs(f"{key} must be literally true or false")
    try:
        packages = json.loads(values["pkgs"])
    except ValueError as error:
        raise InvalidOutputs("pkgs must be a JSON array") from error
    if not isinstance(packages, list) or any(
        not isinstance(name, str) or not PACKAGE.fullmatch(name) for name in packages
    ):
        raise InvalidOutputs("pkgs must be a JSON array of non-empty Cargo package names")
    if len(packages) != len(set(packages)):
        raise InvalidOutputs("pkgs must not repeat package names")
    if packages != sorted(packages):
        raise InvalidOutputs("pkgs must be sorted by package name")
    # The selector uses standard JSON spacing. Also accept the compact form.
    if values["pkgs"] not in (json.dumps(packages), json.dumps(packages, separators=(",", ":"))):
        raise InvalidOutputs("pkgs must be canonical single-line JSON")
    if (values["code"] == "true") != bool(packages):
        raise InvalidOutputs("code must be true exactly when pkgs is non-empty")
    if values.get("full_workspace") == "true" and (values["code"] != "true" or not packages):
        raise InvalidOutputs("full_workspace=true requires code=true and non-empty pkgs")


def self_test():
    def serialized(code="true", pkgs='["alpha","beta"]'):
        return (f"selection: reason=workspace\npackaging=false\ncode={code}\ndocs=false\n"
                f"pkgs={pkgs}\npython_macos=true\nandroid=false\ntimer=false\n")

    valid = serialized()
    cases = [
        ("compact packages", valid, 0),
        ("standard packages", serialized(pkgs='["alpha", "beta"]'), 0),
        ("no code", serialized("false", "[]"), 0),
        ("no code with packages", serialized("false"), 1),
        ("no code with full workspace", serialized("false", "[]") + "full_workspace=true\n", 1),
        ("full workspace", valid + "full_workspace=true\n", 0),
        ("optional false", valid + "full_workspace=false\n", 0),
        *((f"bad boolean {bad!r}", serialized(bad), 1)
          for bad in ("maybe", "", "True", "1", "true ")),
        *((f"bad packages {bad!r}", serialized(pkgs=bad), 1)
          for bad in ("[", "[]", "[3]", "[true]", "null", "{}", '[""]', '[" "]',
                      '["a","a"]', '["b", "a"]', '["a.b"]', '["a",  "b"]',
                      ' ["a"] ', '["a"]\r', '["a",\n"b"]', '["a",\t"b"]', '["a\x00"]')),
        ("carriage return in diagnostic", valid.replace("reason=workspace", "reason=workspace\r"), 1),
        ("missing key", valid.replace("docs=false\n", ""), 1),
        ("duplicate key", valid + "code=true\n", 1),
        ("malformed line", valid + "code\n", 1),
        ("unknown key", valid + "other=true\n", 1),
    ]
    producer_cases = (
        ("pull_request", (), []),
        ("push", ("alpha",), ["alpha"]),
        ("push", ("beta", "alpha"), ["alpha", "beta"]),
    )
    with tempfile.TemporaryDirectory() as tmp:
        classes, output, metadata = (Path(tmp) / name for name in ("classes.txt", "output.txt", "metadata.json"))
        producer = Path(__file__).with_name("ci_changed_paths.sh")
        for event, members, expected in producer_cases:
            # Use the producer's metadata input to exercise the real shell and
            # selector without requiring a Cargo toolchain for the self-test.
            metadata.write_text(json.dumps({
                "version": 1, "workspace_members": list(members),
                "packages": [{"id": name, "name": name} for name in members],
            }), encoding="utf-8")
            env = dict(os.environ, GITHUB_EVENT_NAME=event, CI_SELECTION="on",
                       CI_CHANGED_PATHS_METADATA_FILE=str(metadata))
            result = subprocess.run([str(producer.resolve())], env=env, input="", capture_output=True, text=True)
            if result.returncode or f"pkgs={json.dumps(expected)}" not in result.stdout.splitlines():
                print(f"{event}: expected packages {expected!r}, producer exited {result.returncode}\n"
                      f"{result.stdout}{result.stderr}", file=sys.stderr)
                return 1
            cases.append((f"{event} producer with {len(expected)} packages", result.stdout, 0))
        cases.append(("missing file", None, 2))
        cmd = [sys.executable, "-B", __file__, "--github-output", str(output)]
        for label, contents, expected in cases:
            if contents is None:
                classes.unlink()
            else:
                classes.write_text(contents, encoding="utf-8")
            output.write_text("existing=entry\n", encoding="utf-8")
            result = subprocess.run([*cmd, "--classes-file", str(classes)], capture_output=True, text=True)
            written = output.read_text(encoding="utf-8")
            want = "existing=entry\n"
            if expected == 0 and contents is not None:
                want += "".join(line + "\n" for line in contents.splitlines() if not line.startswith("selection:"))
            if result.returncode != expected or written != want:
                print(f"{label}: expected exit {expected} and {want!r}, got exit {result.returncode} "
                      f"and {written!r}\n{result.stderr}", file=sys.stderr)
                return 1
    print(f"ci_check_changes_outputs: self-test passed ({len(cases)} cases)")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--classes-file", type=Path, help="classifier stdout")
    parser.add_argument("--github-output", type=Path, help="append only after every class validates")
    parser.add_argument("--self-test", action="store_true")
    for key in CLASSES:
        parser.add_argument("--" + key.replace("_", "-"), help=f"overrides the {key.upper()} environment value")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    try:
        if args.classes_file is not None:
            values = read_classes(args.classes_file)
        else:
            values = {}
            for key in CLASSES:
                value = getattr(args, key)
                if value is None:
                    value = os.environ.get(key.upper())
                if value is not None:
                    values[key] = value
        validate(values)
        if args.github_output is not None:
            with args.github_output.open("a", encoding="utf-8") as output:
                output.write("".join(f"{key}={value}\n" for key, value in values.items()))
    except (InvalidOutputs, UnicodeError) as error:
        print(f"ci_check_changes_outputs: {error}", file=sys.stderr)
        return 1
    except OSError as error:
        print(f"ci_check_changes_outputs: {error}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
