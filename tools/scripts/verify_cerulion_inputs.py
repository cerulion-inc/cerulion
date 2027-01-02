#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Generate or check the timer verifier's resolved CI build inputs."""
import argparse
import difflib
import re
import subprocess
import sys
from pathlib import Path

from verify_cerulion import CLI_CARGO_ARGS, TIMER_CARGO_ARGS, TIMER_WORKSPACE

ROOT = Path(__file__).resolve().parents[2]
INPUTS_FILE = "tools/ci/verify_cerulion_inputs.txt"
REGENERATE = f"python3 -B tools/scripts/verify_cerulion_inputs.py > {INPUTS_FILE}"
LOCAL_PACKAGE = re.compile(r" \((/[^\n]+?)\)(?: \(\*\))?$")


def rendered_inputs(offline):
    paths = set()
    tree = ["cargo", "tree", "--target", "x86_64-unknown-linux-gnu", "--edges", "normal,build",
            "--prefix", "none", "--format", "{p}", "--color", "never"]
    if offline:
        tree.append("--offline")
    for cwd, packages in ((ROOT, CLI_CARGO_ARGS), (ROOT / TIMER_WORKSPACE, TIMER_CARGO_ARGS)):
        output = subprocess.check_output([*tree, *packages], cwd=cwd, text=True)
        for line in output.splitlines():
            match = LOCAL_PACKAGE.search(line)
            if match:
                package = Path(match[1]).resolve()
                if not (package / "Cargo.toml").is_file():
                    raise RuntimeError(f"Cargo returned a local package without a manifest: {package}")
                paths.add(package.relative_to(ROOT).as_posix())
    expected = {"crates/cerulion_cli", f"{TIMER_WORKSPACE}/nodes/timer", f"{TIMER_WORKSPACE}/nodes/printer"}
    if not expected <= paths:
        raise RuntimeError("Cargo did not report all three verifier build roots")
    return "\n".join([f"# Regenerate with: {REGENERATE}", *sorted(paths)]) + "\n"


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--offline", action="store_true", help="resolve with the local Cargo cache")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    try:
        actual = rendered_inputs(args.offline)
        if not args.check:
            print(actual, end="")
            return 0
        committed = (ROOT / INPUTS_FILE).read_text()
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        print(f"Could not resolve verifier build inputs: {error}", file=sys.stderr)
        return 1
    if actual != committed:
        sys.stderr.writelines(difflib.unified_diff(committed.splitlines(keepends=True),
                                                  actual.splitlines(keepends=True),
                                                  INPUTS_FILE, "Cargo build inputs"))
        print(f"Refresh the timer inputs: {REGENERATE}", file=sys.stderr)
        return 1
    print("Timer inputs match the locked CLI and example builds.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
