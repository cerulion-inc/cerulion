#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Exercise verifier cleanup through real subprocesses."""
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from verify_cerulion import owned_process


class ProcessCleanupTest(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)

    def test_interrupt_and_log_failure_during_launch_reap_the_child(self):
        command = [sys.executable, "-c", "import time; time.sleep(60)"]
        original_popen = subprocess.Popen
        for mode, error in (("interrupt", KeyboardInterrupt), ("log", OSError)):
            spawned = []

            def spawn(args, *positional, **keywords):
                process = original_popen(args, *positional, **keywords)
                if args == command:
                    spawned.append(process)
                    self.addCleanup(self.reap, process)
                    if mode == "interrupt":
                        signal.raise_signal(signal.SIGTERM)
                return process

            def record(message):
                if mode == "log" and ": pid " in message:
                    raise OSError("log write failed")

            with self.subTest(mode=mode), patch.object(subprocess, "Popen", spawn):
                with self.assertRaises(error):
                    with owned_process(mode, command, self.root, None, self.root, record):
                        self.fail("launch continued after failure")
                self.assertEqual(len(spawned), 1)
                self.assertIsNotNone(spawned[0].returncode, "the child was not reaped")

    def test_exited_leader_does_not_hide_an_owned_descendant(self):
        command = [
            sys.executable, "-c",
            "import subprocess, sys; "
            "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)']); "
            "print(child.pid, flush=True); sys.exit(7)",
        ]
        with self.assertRaisesRegex(RuntimeError, "left descendants in its session"):
            with owned_process("parent", command, self.root, None, self.root, lambda _: None) as parent:
                self.assertEqual(parent.wait(timeout=5), 7)
                pid = int((self.root / "parent.log").read_text())
                self.addCleanup(self.kill_if_owned, pid, parent.pid)
                self.assertEqual(os.getsid(pid), parent.pid)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            state = subprocess.run(["ps", "-p", str(pid), "-o", "state="],
                                   capture_output=True, text=True).stdout.strip()
            if not state or state.startswith("Z"):
                break
            time.sleep(0.01)
        else:
            self.fail("the owned descendant is still running")

    @staticmethod
    def reap(process):
        if process.poll() is None:
            process.kill()
        process.wait(timeout=5)

    @staticmethod
    def kill_if_owned(pid, leader):
        try:
            if os.getsid(pid) == leader:
                os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


if __name__ == "__main__":
    unittest.main()
