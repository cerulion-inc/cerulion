#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only

import argparse
import importlib.util
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
PROTECTED = ("measured", "provenance")


def tracked_tests(harness):
    if not harness.is_dir():
        raise NotADirectoryError(f"missing harness directory: {harness}")
    globs = [":(glob)**/test_*.py", *(f":(exclude,glob){name}/**" for name in PROTECTED)]
    listed = subprocess.run(["git", "ls-files", "-z", "--", *globs],
                            cwd=harness, check=True, capture_output=True)
    return [harness / os.fsdecode(path) for path in listed.stdout.split(b"\0") if path]


def run_tests(harness):
    if hasattr(signal, "SIGHUP") and signal.getsignal(signal.SIGHUP) == signal.SIG_IGN:
        signal.signal(signal.SIGHUP, signal.SIG_DFL)
    try:
        paths = tracked_tests(harness)
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"run_harness_tests: cannot list tests: {error}", file=sys.stderr)
        return 2
    if not paths:
        print(f"run_harness_tests: no tracked tests under {harness}", file=sys.stderr)
        return 1

    suite = unittest.TestSuite()
    empty = []
    for index, path in enumerate(paths):
        relative = path.relative_to(harness)
        if path.resolve() != path:
            print(f"run_harness_tests: refusing symlinked test {relative}", file=sys.stderr)
            return 1
        name = f"_harness_test_{index}"
        spec = importlib.util.spec_from_file_location(name, path)
        if spec is None or spec.loader is None:
            print(f"run_harness_tests: cannot load {relative}", file=sys.stderr)
            return 1
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        sys.path.insert(0, str(path.parent))
        try:
            spec.loader.exec_module(module)
            found = unittest.defaultTestLoader.loadTestsFromModule(module)
        except (Exception, SystemExit) as error:
            print(f"run_harness_tests: cannot load {relative}: {error}", file=sys.stderr)
            return 1
        count = found.countTestCases()
        print(f"harness: {relative} holds {count} test(s)")
        if not count:
            empty.append(relative.as_posix())
        suite.addTests(found)
    if empty:
        print("::error::tracked test file(s) holding no test: " + ", ".join(empty))
        return 1
    expected = suite.countTestCases()
    result = unittest.TextTestRunner(stream=sys.stdout, verbosity=2).run(suite)
    if result.testsRun != expected:
        print(f"::error::collected {expected} test(s) and ran {result.testsRun}")
        return 1
    return 0 if result.wasSuccessful() else 1


def self_test():
    guide = (ROOT / "harness/AGENTS.md").read_text(encoding="utf-8")
    commands = [shlex.split(span) for span in guide.split("`")[1::2]
                if span.startswith("python3 ") and span.endswith(" tools/scripts/run_harness_tests.py")]
    if len(commands) != 1:
        print("harness/AGENTS.md must document one direct invocation of the harness runner", file=sys.stderr)
        return 1
    documented = [sys.executable, *commands[0][1:-1], __file__]
    baseline = "import unittest\nclass Check(unittest.TestCase):\n    def test_check(self):\n        "
    cases = (
        ("documented invocation", "test_planted.py", "import sys\n" + baseline +
         "self.assertEqual((sys.flags.isolated, sys.flags.dont_write_bytecode), (1, 1))\n", 0, "Ran 1 test"),
        ("restores sighup", "test_sighup.py", "import signal\n" + baseline +
         "if hasattr(signal, 'SIGHUP'): self.assertNotEqual(signal.getsignal(signal.SIGHUP), signal.SIG_IGN)\n",
         0, "Ran 1 test"),
        ("failing", "test_planted.py", baseline + "self.fail('planted failure')\n", 1, "planted failure"),
        ("empty", "test_empty.py", "# No tests here.\n", 1, "holding no test: test_empty.py"),
        ("import exits", "test_exit.py", "raise SystemExit(0)\n", 1, "cannot load test_exit.py"),
        ("missing", None, "", 2, "missing harness directory"),
    )
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        subprocess.run(["git", "init", "-q", str(root)], check=True, capture_output=True)
        harness = root / "harness"
        harness.mkdir()
        untracked = harness / "test_untracked.py"
        untracked.write_text("raise RuntimeError('untracked test ran')\n", encoding="utf-8")
        for label, name, source, expected, diagnostic in cases:
            if name is not None:
                path = harness / name
                path.write_text(source, encoding="utf-8")
                subprocess.run(["git", "add", "--", f"harness/{name}"], cwd=root, check=True)
            folder = harness if name is not None else root / "absent"
            def ignore_sighup():
                signal.signal(signal.SIGHUP, signal.SIG_IGN)
            preexec = ignore_sighup if label == "restores sighup" and hasattr(signal, "SIGHUP") else None
            run = subprocess.run([*documented, "--harness-dir", str(folder)],
                                 capture_output=True, text=True, preexec_fn=preexec)
            if run.returncode != expected or diagnostic not in run.stdout + run.stderr:
                print(f"{label}: expected exit {expected}, got {run.returncode}\n{run.stdout}{run.stderr}",
                      file=sys.stderr)
                return 1
            if name is not None:
                subprocess.run(["git", "rm", "-qf", "--", f"harness/{name}"], cwd=root, check=True)
    print(f"run_harness_tests: self-test passed ({len(cases)} cases)")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description='Run offline harness unit tests')
    parser.add_argument("--harness-dir", type=Path, default=ROOT / "harness")
    parser.add_argument("--python", help="relaunch in an isolated process under this Python")
    parser.add_argument("--self-test", action="store_true")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    sys.dont_write_bytecode = True
    try:
        if args.python:
            extra = ["--self-test"] if args.self_test else ["--harness-dir", str(args.harness_dir)]
            code = subprocess.run([args.python, "-I", "-B", __file__, *extra], check=False).returncode
            return code if code in (0, 1, 2) else 2
        return self_test() if args.self_test else run_tests(args.harness_dir.resolve())
    except (OSError, subprocess.CalledProcessError) as error:
        print(f"run_harness_tests: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
