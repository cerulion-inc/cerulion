#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Exercise verifier cleanup through real subprocesses."""
import inspect
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from verify_cerulion import cancel_on_signal, owned_process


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
                with cancel_on_signal() as cancellation, self.assertRaises(error):
                    with owned_process(mode, command, self.root, None, self.root, record, cancellation):
                        self.fail("launch continued after failure")
                self.assertEqual(len(spawned), 1)
                self.assertIsNotNone(spawned[0].returncode, "the child was not reaped")

    def test_interrupt_at_cleanup_entry_reaps_the_child(self):
        command = [sys.executable, "-c", "import time; time.sleep(60)"]
        owner = owned_process.__wrapped__
        source, start = inspect.getsourcelines(owner)
        cleanup_line, = (start + n for n, line in enumerate(source)
                         if line.strip() == "if process is not None:")

        def interrupt_at_cleanup(frame, event, _argument):
            if frame.f_code is owner.__code__ and event == "line" and frame.f_lineno == cleanup_line:
                signal.raise_signal(signal.SIGINT)
            return interrupt_at_cleanup

        with cancel_on_signal() as cancellation:
            previous_trace = sys.gettrace()
            sys.settrace(interrupt_at_cleanup)
            try:
                with self.assertRaises(KeyboardInterrupt):
                    with owned_process("interrupted", command, self.root, None, self.root,
                                       lambda _: None, cancellation) as child:
                        self.addCleanup(self.reap, child)
            finally:
                sys.settrace(previous_trace)
            self.assertIsNotNone(child.returncode, "interrupted cleanup skipped the child")

    def test_exited_leader_does_not_hide_an_owned_descendant(self):
        ready = self.root / "fork"
        child_pid_file = self.root / "late.pid"
        wait_until_fork = (
            "import subprocess, sys, time\n"
            "from pathlib import Path\n"
            "while not Path(sys.argv[1]).exists(): time.sleep(0.01)\n"
            "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)'])\n"
            "Path(sys.argv[2]).write_text(str(child.pid))\n"
            "time.sleep(60)\n"
        )
        command = [
            sys.executable, "-c",
            "import subprocess, sys; "
            "child = subprocess.Popen([sys.executable, '-c', *sys.argv[1:]]); "
            "print(child.pid, flush=True); sys.exit(7)",
            wait_until_fork, str(ready), str(child_pid_file),
        ]
        original_output = subprocess.check_output
        descendants = []

        def trigger_fork_after_snapshot(args, *positional, **keywords):
            snapshot = original_output(args, *positional, **keywords)
            if args[0] == "ps" and not ready.exists():
                ready.touch()
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline:
                    if child_pid_file.exists() and (pid_text := child_pid_file.read_text()):
                        pid = int(pid_text)
                        descendants.append(pid)
                        self.addCleanup(self.kill_if_owned, pid, parent.pid)
                        self.assertEqual(os.getsid(pid), parent.pid)
                        break
                    time.sleep(0.01)
                else:
                    self.fail("descendant did not fork after the initial process snapshot")
            return snapshot

        with cancel_on_signal() as cancellation, patch.object(subprocess, "check_output", trigger_fork_after_snapshot):
            with self.assertRaisesRegex(RuntimeError, "left descendants in its session"):
                with owned_process("parent", command, self.root, None, self.root,
                                   lambda _: None, cancellation) as parent:
                    self.assertEqual(parent.wait(timeout=5), 7)
                    pid = int((self.root / "parent.log").read_text())
                    descendants.append(pid)
                    self.addCleanup(self.kill_if_owned, pid, parent.pid)
                    self.assertEqual(os.getsid(pid), parent.pid)
        self.assertEqual(len(descendants), 2)
        for pid in descendants:
            self.assert_stopped(pid)

    def assert_stopped(self, pid):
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
