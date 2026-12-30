#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Exercise verifier cleanup through real subprocesses."""
import inspect
import os
import signal
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from verify_cerulion import SUPERVISION_FAILURE, cancel_on_signal, owned_process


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
                if args[-len(command):] == command:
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
        ready = self.root / "child.ready"
        command = [sys.executable, "-c",
                   "import os, time; from pathlib import Path; "
                   "Path('child.ready').write_text(str(os.getpid())); time.sleep(60)"]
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
                        deadline = time.monotonic() + 5
                        while time.monotonic() < deadline:
                            if ready.exists() and ready.read_text():
                                break
                            time.sleep(0.01)
                        else:
                            self.fail("the supervised command did not start")
            finally:
                sys.settrace(previous_trace)
            self.assertIsNotNone(child.returncode, "interrupted cleanup skipped the child")
            self.assert_stopped(int(ready.read_text()))

    def test_exited_leader_does_not_hide_an_owned_descendant(self):
        halt = self.root / "halt"
        self.addCleanup(halt.touch)
        unrelated = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"],
                                     start_new_session=True)
        self.addCleanup(self.reap, unrelated)

        wait_for_halt = textwrap.dedent("""
            import sys, time
            from pathlib import Path
            until = time.monotonic() + 15
            while time.monotonic() < until and not Path(sys.argv[1]).exists():
                time.sleep(0.01)
        """)
        first = textwrap.dedent("""
            import os, subprocess, sys, time
            from pathlib import Path
            until = time.monotonic() + 15
            while time.monotonic() < until and not Path("halt").exists():
                if Path("fork").exists():
                    child = subprocess.Popen([sys.executable, "-c", sys.argv[1], "halt"],
                                             preexec_fn=os.setpgrp)
                    Path("late.pid").write_text(str(child.pid))
                    break
                time.sleep(0.01)
            while time.monotonic() < until and not Path("halt").exists():
                time.sleep(0.01)
        """)
        command = textwrap.dedent("""
            import os, subprocess, sys
            from pathlib import Path
            child = subprocess.Popen([sys.executable, "-c", *sys.argv[1:]],
                                     preexec_fn=os.setpgrp)
            Path("first.pid").write_text(str(child.pid))
            sys.exit(7)
        """)
        supervisor = textwrap.dedent("""
            import os, subprocess, sys, time
            from pathlib import Path
            sys.path.insert(0, sys.argv[1])
            from verify_cerulion import supervise
            original_output = subprocess.check_output

            def capture(args, *positional, **keywords):
                snapshot = original_output(args, *positional, **keywords)
                if args[0] == "ps" and not Path("fork").exists():
                    Path("fork").touch()
                    until = time.monotonic() + 4
                    while time.monotonic() < until:
                        if Path("late.pid").exists() and Path("late.pid").read_text():
                            break
                        time.sleep(0.01)
                    else:
                        raise RuntimeError("descendant did not fork after the initial process snapshot")
                    # Simulate a stale census assigning an owned PID to a group
                    # that is now in another session. The kernel must refuse it.
                    snapshot += f"{Path('first.pid').read_text()} {sys.argv[2]} S\\n"
                return snapshot

            subprocess.check_output = capture
            sys.exit(supervise([sys.executable, "-c", *sys.argv[3:]]))
        """)
        result = subprocess.run(
            [sys.executable, "-B", "-c", supervisor, str(Path(__file__).resolve().parent),
             str(unrelated.pid), command, first, wait_for_halt, "halt"],
            cwd=self.root, start_new_session=True, capture_output=True, text=True, timeout=10,
        )
        self.assertEqual(result.returncode, SUPERVISION_FAILURE, result.stderr)
        self.assertIn("left descendants in its session", result.stderr)
        self.assertIsNone(unrelated.poll(), "cleanup signaled a different session")
        for filename in ("first.pid", "late.pid"):
            self.assert_stopped(int((self.root / filename).read_text()))

    def test_descendant_joining_supervisor_group_is_stopped(self):
        stop_file = self.root / "stop"
        self.addCleanup(stop_file.touch)
        sleeper = textwrap.dedent("""
            import os, signal, sys, time
            from pathlib import Path
            os.setpgid(0, os.getsid(0))
            if sys.argv[1] == "ignore":
                signal.signal(signal.SIGTERM, signal.SIG_IGN)
            Path("member.pid").write_text(str(os.getpid()))
            until = time.monotonic() + 12
            while time.monotonic() < until and not Path("stop").exists():
                time.sleep(0.01)
        """)
        launcher = textwrap.dedent("""
            import subprocess, sys, time
            from pathlib import Path
            subprocess.Popen([sys.executable, "-c", *sys.argv[1:]])
            until = time.monotonic() + 5
            while time.monotonic() < until:
                if Path("member.pid").exists() and Path("member.pid").read_text():
                    sys.exit(0)
                time.sleep(0.01)
            sys.exit(1)
        """)
        for mode in ("term", "ignore"):
            with self.subTest(mode=mode):
                marker = self.root / "member.pid"
                marker.unlink(missing_ok=True)
                with cancel_on_signal() as cancellation:
                    with self.assertRaisesRegex(RuntimeError, "supervision failed"):
                        with owned_process(mode, [sys.executable, "-c", launcher, sleeper, mode],
                                           self.root, None, self.root, lambda _: None, cancellation) as child:
                            child.wait(timeout=10)
                self.assert_stopped(int(marker.read_text()))

        # Once the first census finds a member, losing the next census must
        # still stop the group. The child ignores TERM to require the fallback.
        marker.unlink()
        probe = textwrap.dedent("""
            import subprocess, sys
            sys.path.insert(0, sys.argv[1])
            from verify_cerulion import supervise
            original = subprocess.check_output
            seen = False

            def scan(args, *positional, **keywords):
                global seen
                if args[0] == "ps":
                    if seen:
                        raise subprocess.TimeoutExpired(args, keywords["timeout"])
                    seen = True
                return original(args, *positional, **keywords)

            subprocess.check_output = scan
            sys.exit(supervise([sys.executable, "-c", *sys.argv[2:]]))
        """)
        logfile = self.root / "timeout.log"
        with logfile.open("wb") as out:
            result = subprocess.run(
                [sys.executable, "-B", "-c", probe, str(Path(__file__).resolve().parent),
                 launcher, sleeper, "ignore"],
                cwd=self.root, start_new_session=True, stdout=out, stderr=subprocess.STDOUT, timeout=10,
            )
        self.assertEqual(result.returncode, -signal.SIGKILL, logfile.read_text())
        self.assert_stopped(int(marker.read_text()))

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

if __name__ == "__main__":
    unittest.main()
