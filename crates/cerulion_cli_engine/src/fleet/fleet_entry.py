# SPDX-License-Identifier: AGPL-3.0-only
"""Isolated entry point. Keep the collector bytes identical for resumable runs."""
import json
import pathlib
import runpy
import sys
import tempfile
from types import SimpleNamespace


def fingerprint(module):
    collector = runpy.run_path(str(module))
    inventory, inputs, runtime_id, *command = sys.argv[1:]
    args = SimpleNamespace(inventory=pathlib.Path(inventory), inputs=pathlib.Path(inputs),
                           runtime_id=runtime_id, command=command)
    try:
        if not command or not command[0]:
            raise ValueError("Supply -- followed by a test command")
        _, identity, versions = collector["declared_inputs"](args)
        for path, version in versions.items():
            if collector["file_version"](path.lstat()) != version:
                raise ValueError(f"Input changed during fingerprinting: {path}")
        print(json.dumps(dict(build_id=collector["digest"](identity), manifest=identity)))
    except (OSError, ValueError) as exc:
        print(f"Cannot fingerprint fleet inputs: {exc}", file=sys.stderr)
        sys.exit(2)


with tempfile.TemporaryDirectory(prefix="cerulion-fleet-") as folder:
    module = pathlib.Path(folder).absolute() / "cerulion_fleet.py"
    module.write_text(sys.argv.pop(1), encoding="utf-8")
    mode = sys.argv.pop(1)
    if mode == "fingerprint":
        fingerprint(module)
    elif mode == "test":
        runpy.run_path(str(module), run_name="__main__")
    else:
        sys.exit("Unknown fleet operation")
