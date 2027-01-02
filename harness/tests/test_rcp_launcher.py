# SPDX-License-Identifier: AGPL-3.0-only
"""rcp.sh, the program `cerulion rcp --sim` and `cerulion rcp bench` run.

Each test copies rcp.sh into a scratch harness folder whose install.sh and
venv/bin/python are stand-ins that write down how they were run, then runs the
launcher the way cerulion does (`bash rcp.sh --home DIR [--packaged] <verb>
[flags]`) and checks what ran, with which words, from which folder, and what
reached stdout. No simulator, no network.
"""

import fcntl
import hashlib
import os
import pathlib
import pty
import re
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import termios
import threading
import time
import unittest

LAUNCHER = pathlib.Path(__file__).resolve().parent.parent / "rcp.sh"

# install.sh: `--check` answers from the file `installed`; a run writes it,
# prints a progress line and exits with the code in `install-exit` (0 when
# there is none). Every run appends its words to install-runs.txt and the
# folder it runs in to install-cwd.txt.
INSTALL = """#!/usr/bin/env bash
here=$(cd "$(dirname "$0")" && pwd -P)
printf '%s\\n' "${*:-<none>}" >> "$here/install-runs.txt"
pwd -P >> "$here/install-cwd.txt"
if [ "${1:-}" = --check ]; then [ -f "$here/installed" ]; exit $?; fi
echo "INSTALL-PROGRESS"
code=0
[ -f "$here/install-exit" ] && code=$(cat "$here/install-exit")
[ "$code" = 0 ] && : > "$here/installed"
exit "$code"
"""

# venv/bin/python: writes the folder it ran from and its words, and the
# directory it ran in to python-cwd.txt, prints PY-OUT and exits 0.
PYTHON = """#!/usr/bin/env bash
here=$(cd "$(dirname "$0")/../.." && pwd -P)
{ echo "$here"; printf '%s\\n' "$@"; } > "$here/python-ran.txt"
pwd -P > "$here/python-cwd.txt"
echo "PY-OUT"
"""

# src/cerulion_harness/verify.py: verify(home) reports one problem when
# home/tampered exists, and writes the folder it was given to home/verified.txt.
VERIFY = """def verify(home):
    import os
    with open(os.path.join(home, "verified.txt"), "w") as f:
        f.write(home)
    problems = ["rcp: rcpx/x.py differs from the ledger"] if os.path.exists(os.path.join(home, "tampered")) else []
    return problems, {"rcp": {"snapshot": "sha256:ab", "shipped_files": 3}}
"""


# A step the install runs in the foreground, as it runs uv, git and curl: it
# writes its pid to step.pid and sleeps. A stop must end it.
STEP = 'bash -c \'echo $$ > "$1/step.pid"; exec sleep 30\' _ "$here"'

# install.sh whose run is one such step; its check finds the install missing.
INSTALL_WITH_A_STEP = """#!/usr/bin/env bash
here=$(cd "$(dirname "$0")" && pwd -P)
printf '%s\\n' "${*:-<none>}" >> "$here/install-runs.txt"
if [ "${1:-}" = --check ]; then exit 1; fi
""" + STEP + """
: > "$here/installed"
"""

# install.sh whose check is one such step.
CHECK_WITH_A_STEP = """#!/usr/bin/env bash
here=$(cd "$(dirname "$0")" && pwd -P)
printf '%s\\n' "${*:-<none>}" >> "$here/install-runs.txt"
if [ "${1:-}" = --check ]; then """ + STEP + """; exit 1; fi
: > "$here/installed"
"""

# The code a launcher stopped by each signal exits with: 128 + its number.
STOPS = [(signal.SIGINT, 130), (signal.SIGTERM, 143), (signal.SIGHUP, 129)]


# What the stand-ins above write into the folder they run from.
STAND_IN_OUTPUTS = {"installed", "install-runs.txt", "install-cwd.txt", "python-ran.txt", "python-cwd.txt",
                    "verified.txt"}

# The results folder run-cell names when it is given no --out: cerulion-bench-<UTC time>.
DEFAULT_OUT = re.compile(r"cerulion-bench-\d{8}T\d{6}Z")


def write(path, text, mode=0o644):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    path.chmod(mode)


def tree(folder, metadata=True):
    """Every entry under folder, the folder itself first, in sorted order: its path, its kind with the SHA-256 of a
    file or the target of a link, and with metadata its permission bits and modification time. Two equal trees hold
    the same bytes; with metadata they also show that nothing was written, removed or changed in place."""
    rows = []

    def add(path):
        st = path.lstat()
        if stat.S_ISLNK(st.st_mode):
            kind = "link " + os.readlink(path)
        elif stat.S_ISDIR(st.st_mode):
            kind = "dir"
        else:
            kind = "file " + hashlib.sha256(path.read_bytes()).hexdigest()
        row = (str(path.relative_to(folder)), kind)
        rows.append(row + (stat.S_IMODE(st.st_mode), st.st_mtime_ns) if metadata else row)

    add(folder)
    for root, dirs, files in os.walk(folder):
        dirs.sort()
        for name in sorted(dirs + files):
            add(pathlib.Path(root) / name)
    return rows


def read_only(folder):
    """chmod -R a-w, as a system package leaves its folder."""
    for root, dirs, files in os.walk(folder, topdown=False):
        for name in files + dirs:
            path = os.path.join(root, name)
            if not os.path.islink(path):
                os.chmod(path, stat.S_IMODE(os.lstat(path).st_mode) & ~0o222)
    os.chmod(folder, stat.S_IMODE(os.stat(folder).st_mode) & ~0o222)


def is_root():
    return hasattr(os, "geteuid") and os.geteuid() == 0


def sigint_deliverable():
    """In the launcher: SIGINT at its default, as cerulion starts it, whatever this test process was handed."""
    signal.signal(signal.SIGINT, signal.SIG_DFL)


def is_zombie(pid):
    """Whether pid has exited and waits to be reaped."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().rsplit(")", 1)[1].split()[0] == "Z"
    except OSError:
        pass
    ps = subprocess.run(["ps", "-o", "stat=", "-p", str(pid)], stdout=subprocess.PIPE,
                        stderr=subprocess.DEVNULL, text=True)
    return ps.stdout.strip().startswith("Z")


def ended(pid, within=5.0):
    """Whether process pid has ended within `within` seconds."""
    deadline = time.monotonic() + within
    while True:
        try:
            os.kill(pid, 0)
        except (ProcessLookupError, PermissionError):
            return True
        if is_zombie(pid):
            return True
        if time.monotonic() > deadline:
            return False
        time.sleep(0.05)


def wait_for(path, within=10.0):
    """The text of path once it holds a line, or None after `within` seconds."""
    deadline = time.monotonic() + within
    while time.monotonic() < deadline:
        if path.exists() and path.read_text().strip():
            return path.read_text().strip()
        time.sleep(0.05)
    return None


def python_with_safe_path():
    """A python3 of 3.11 or later, which has -P as the install's Python 3.12 has, or None."""
    for python in [sys.executable] + [shutil.which(f"python3.{minor}") for minor in range(11, 20)]:
        too_old = "import sys; sys.exit(sys.version_info < (3, 11))"
        if python and subprocess.run([python, "-c", too_old]).returncode == 0:
            return python
    return None


class Launcher(unittest.TestCase):
    def setUp(self):
        self.tmp = pathlib.Path(tempfile.mkdtemp()).resolve()
        self.addCleanup(self._cleanup)
        self.harness = self.tmp / "harness"
        self.home = self.tmp / "config" / "harness" / "2.1.0"
        self.harness.mkdir()
        shutil.copy(LAUNCHER, self.harness / "rcp.sh")
        write(self.harness / "install.sh", INSTALL, 0o755)
        write(self.harness / "venv" / "bin" / "python", PYTHON, 0o755)
        (self.harness / "playground").mkdir()
        write(self.harness / "src" / "cerulion_harness" / "__init__.py", "")
        write(self.harness / "src" / "cerulion_harness" / "verify.py", VERIFY)
        self.env = {k: v for k, v in os.environ.items()
                    if k not in ("OPENAI_BASE_URL", "OPENAI_API_KEY", "PYTHONPATH")}

    def _cleanup(self):
        for root, dirs, _files in os.walk(self.tmp):
            for d in dirs:
                os.chmod(os.path.join(root, d), 0o755)
        os.chmod(self.tmp, 0o755)
        shutil.rmtree(self.tmp)

    def run_launcher(self, *words, env=None, folder=None, home=None, packaged=False, stdin=None):
        flags = ["--home", str(home or self.home)] + (["--packaged"] if packaged else [])
        return self.run_raw(*flags, *words, env=env, folder=folder, stdin=stdin)

    def run_raw(self, *argv, env=None, folder=None, stdin=None):
        folder = folder or self.harness
        return subprocess.run(
            ["bash", str(folder / "rcp.sh"), *argv],
            cwd=self.tmp, env={**self.env, **(env or {})}, input=stdin,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=60)

    def start_launcher(self, *words, env=None, packaged=False):
        """The launcher started as cerulion starts it, left running; a test signals it and reads what it said."""
        flags = ["--home", str(self.home)] + (["--packaged"] if packaged else [])
        launcher = subprocess.Popen(
            ["bash", str(self.harness / "rcp.sh"), *flags, *words],
            cwd=self.tmp, env={**self.env, **(env or {})}, stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, preexec_fn=sigint_deliverable)

        def stop_leftovers():
            if launcher.poll() is None:
                launcher.kill()
                launcher.communicate()
        self.addCleanup(stop_leftovers)
        return launcher

    def kill_at_cleanup(self, pid):
        def kill():
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
        self.addCleanup(kill)

    def copied(self, home):
        """The copy's bytes without what the stand-ins wrote into it once it ran."""
        return [row for row in tree(home, metadata=False) if row[0] not in STAND_IN_OUTPUTS]

    def packaged_copy_said(self, home):
        return (f"{self.harness} is a release package's folder, which nothing writes into: copying it once to "
                f"{home}, where the install goes")

    def python_ran(self, folder=None):
        return (folder or self.harness).joinpath("python-ran.txt").read_text().splitlines()

    def install_runs(self, folder=None):
        path = (folder or self.harness) / "install-runs.txt"
        return path.read_text().splitlines() if path.exists() else []

    def test_sim_serves_stdio_by_default_and_stdout_is_the_server_alone(self):
        (self.harness / "installed").touch()
        run = self.run_launcher("sim")
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(run.stdout, "PY-OUT\n")
        self.assertEqual(self.python_ran(), [str(self.harness), str(self.harness / "playground"), "--stdio"])
        self.assertEqual(self.install_runs(), ["--check"])

    def test_sim_over_http_with_a_task_names_the_servers_state(self):
        (self.harness / "installed").touch()
        run = self.run_launcher("sim", "--http", "127.0.0.1:8765", "--task", "open-drawer")
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(self.python_ran()[1:5],
                         [str(self.harness / "playground"), "--http", "127.0.0.1:8765", "--state"])
        self.assertEqual(self.python_ran()[5], "open-drawer")

    def test_the_first_run_installs_once_with_its_progress_on_stderr(self):
        first = self.run_launcher("sim")
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertEqual(first.stdout, "PY-OUT\n", "the install's progress must not reach the MCP stream")
        self.assertIn("INSTALL-PROGRESS", first.stderr)
        self.assertIn("First run: installing the simulator and the benchmark scenes", first.stderr)
        second = self.run_launcher("sim")
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertNotIn("INSTALL-PROGRESS", second.stderr)
        self.assertEqual(self.install_runs(), ["--check", "<none>", "--check"])

    def test_a_failed_install_stops_with_its_code_and_runs_nothing(self):
        (self.harness / "install-exit").write_text("7")
        run = self.run_launcher("sim")
        self.assertEqual(run.returncode, 7)
        self.assertIn("the install stopped (exit 7); run the same command again to resume it", run.stderr)
        self.assertFalse((self.harness / "python-ran.txt").exists())

    def test_bench_hands_its_flags_to_run_cell_word_for_word(self):
        (self.harness / "installed").touch()
        run = self.run_launcher("bench", "--model", "my model", "--base-url", "https://example.test/v1",
                                "--key-env", "MY_KEY", "--cell", "pro_spatial_swap_t00_i00", "--out", "/data/out dir",
                                env={"MY_KEY": "k"})
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual(run.stdout, "PY-OUT\n")
        self.assertEqual(self.python_ran()[1:], ["-P", "-m", "cerulion_harness", "run-cell", "--model", "my model",
                                                 "--base-url", "https://example.test/v1", "--key-env", "MY_KEY",
                                                 "--cell", "pro_spatial_swap_t00_i00", "--out", "/data/out dir"])

    def test_bench_runs_in_the_harness_folder_and_its_results_go_to_the_directory_it_starts_in(self):
        (self.harness / "installed").touch()
        start = self.tmp  # run_raw's directory
        head = ["-P", "-m", "cerulion_harness", "run-cell", "--model", "m"]
        for out, want in [(("--out", "out dir"), ["--out", f"{start}/out dir"]),
                          (("--out", "a/../b"), ["--out", f"{start}/a/../b"]),
                          (("--out", "/abs/out"), ["--out", "/abs/out"])]:
            with self.subTest(out=out):
                run = self.run_launcher("bench", "--model", "m", *out,
                                        env={"OPENAI_BASE_URL": "https://example.test/v1", "OPENAI_API_KEY": "k"})
                self.assertEqual(run.returncode, 0, run.stderr)
                self.assertEqual(self.python_ran()[1:], head + want)
                self.assertEqual((self.harness / "python-cwd.txt").read_text(), f"{self.harness}\n")
        for out in [(), ("--out", "")]:
            with self.subTest(out=out):
                run = self.run_launcher("bench", "--model", "m", *out,
                                        env={"OPENAI_BASE_URL": "https://example.test/v1", "OPENAI_API_KEY": "k"})
                self.assertEqual(run.returncode, 0, run.stderr)
                words = self.python_ran()[1:]
                self.assertEqual(words[:-2], head + list(out))
                self.assertEqual(words[-2], "--out")
                folder = pathlib.Path(words[-1])
                self.assertEqual(folder.parent, start, words)
                self.assertRegex(folder.name, DEFAULT_OUT)

    def test_bench_without_an_endpoint_or_a_key_refuses_before_any_install(self):
        cases = [
            ({}, ("--model", "m"), "no endpoint: pass --base-url or set OPENAI_BASE_URL"),
            ({"OPENAI_BASE_URL": "https://example.test/v1"}, ("--model", "m"),
             "no key: set the environment variable OPENAI_API_KEY (or name another with --key-env)"),
            ({"OPENAI_BASE_URL": "https://example.test/v1", "OPENAI_API_KEY": "k"},
             ("--model", "m", "--key-env", "NOT_SET_HERE"),
             "no key: set the environment variable NOT_SET_HERE (or name another with --key-env)"),
            ({"OPENAI_BASE_URL": "https://example.test/v1"}, ("--model", "m", "--key-env", "A B"),
             "--key-env: 'A B' is not an environment variable name"),
        ]
        for env, words, said in cases:
            with self.subTest(said=said):
                run = self.run_launcher("bench", *words, env=env)
                self.assertEqual(run.returncode, 2)
                self.assertIn(said, run.stderr)
                self.assertEqual(self.install_runs(), [])
                self.assertFalse((self.harness / "python-ran.txt").exists())

    def test_verify_checks_this_folder_installs_nothing_and_fails_on_a_problem(self):
        # No install yet: verify runs under the python3 on PATH, with this folder's src/.
        (self.harness / "venv" / "bin" / "python").unlink()
        ok = self.run_launcher("verify")
        self.assertEqual(ok.returncode, 0, ok.stderr)
        self.assertEqual(ok.stdout, "rcp: snapshot sha256:ab, 3 shipped files\n"
                                    "verify: ok, this folder holds the code the benchmark measured\n")
        self.assertEqual((self.harness / "verified.txt").read_text(), str(self.harness))
        (self.harness / "tampered").touch()
        bad = self.run_launcher("verify")
        self.assertEqual(bad.returncode, 1, bad.stderr)
        self.assertIn("PROBLEM: rcp: rcpx/x.py differs from the ledger", bad.stderr)
        self.assertIn("verify: 1 problem(s); this folder is not the measured code", bad.stdout)
        self.assertEqual(self.install_runs(), [])

    def test_verify_never_reports_ok_when_the_check_cannot_run(self):
        (self.harness / "src" / "cerulion_harness" / "verify.py").write_text("raise ImportError('broken')\n")
        (self.harness / "venv" / "bin" / "python").unlink()
        run = self.run_launcher("verify")
        self.assertNotEqual(run.returncode, 0)
        self.assertNotIn("verify: ok", run.stdout)

    def test_a_folder_this_user_cannot_write_is_copied_once_and_runs_from_the_copy(self):
        if is_root():
            self.skipTest("root writes to a read-only folder")
        (self.harness / "installed").touch()
        self.harness.chmod(stat.S_IRUSR | stat.S_IXUSR)
        first = self.run_launcher("sim")
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertIn("is read-only for this user: copying it once to " + str(self.home), first.stderr)
        self.assertEqual(self.python_ran(self.home)[:3], [str(self.home), str(self.home / "playground"),
                                                          "--stdio"])
        (self.home / "copied-once").touch()
        second = self.run_launcher("sim")
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertNotIn("copying", second.stderr)
        self.assertTrue((self.home / "copied-once").exists(), "the second run made a new copy")
        (self.home / "venv" / "bin" / "python").unlink()
        verify = self.run_launcher("verify")
        self.assertEqual(verify.returncode, 0, verify.stderr)
        self.assertEqual((self.home / "verified.txt").read_text(), str(self.home), "verify reads the folder that runs")

    def test_a_folder_this_user_cannot_write_and_no_copy_home_is_refused_with_the_way_out(self):
        if is_root():
            self.skipTest("root writes to a read-only folder")
        (self.harness / "installed").touch()
        self.harness.chmod(stat.S_IRUSR | stat.S_IXUSR)
        run = self.run_raw("sim")
        self.assertEqual(run.returncode, 2, run.stderr)
        self.assertIn(f"this user cannot write to {self.harness}, where the install goes; run it through cerulion rcp, "
                      "which names a folder to copy it to, or point CERULION_HARNESS_DIR at a copy you own", run.stderr)
        self.assertFalse((self.harness / "python-ran.txt").exists())

    def test_a_folder_that_is_not_packaged_runs_in_place_and_is_never_copied(self):
        for words, env in [(("sim",), {}), (("bench", "--model", "m", "--base-url", "https://example.test/v1"),
                                             {"OPENAI_API_KEY": "k"}), (("verify",), {})]:
            with self.subTest(verb=words[0]):
                run = self.run_launcher(*words, env=env)
                self.assertEqual(run.returncode, 0, run.stderr)
                self.assertNotIn("copying", run.stderr)
                self.assertFalse(self.home.parent.exists(), "a folder that may be written was copied")
        self.assertEqual(self.python_ran()[0], str(self.harness))
        self.assertEqual(self.install_runs(), ["--check", "<none>", "--check"])

    def test_a_writable_packaged_folder_runs_from_its_copy_and_is_never_written(self):
        before = tree(self.harness)
        first = self.run_launcher("sim", packaged=True)
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertEqual(first.stdout, "PY-OUT\n", "the copy's and the install's lines must not reach the MCP stream")
        self.assertIn(self.packaged_copy_said(self.home), first.stderr)
        self.assertEqual(self.python_ran(self.home)[:3], [str(self.home), str(self.home / "playground"), "--stdio"])
        self.assertEqual(self.install_runs(self.home), ["--check", "<none>"], "the install ran in the copy")
        self.assertEqual(tree(self.harness), before, "the first run wrote into the packaged folder")
        self.assertEqual(self.copied(self.home), tree(self.harness, metadata=False),
                         "the copy is not the packaged folder byte for byte")
        (self.home / "copied-once").touch()
        second = self.run_launcher("bench", "--model", "m", "--base-url", "https://example.test/v1",
                                   env={"OPENAI_API_KEY": "k"}, packaged=True)
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertNotIn("copying", second.stderr)
        self.assertTrue((self.home / "copied-once").exists(), "the second run made a new copy")
        self.assertEqual(self.python_ran(self.home)[1:5], ["-P", "-m", "cerulion_harness", "run-cell"])
        self.assertEqual(self.install_runs(self.home), ["--check", "<none>", "--check"])
        (self.home / "venv" / "bin" / "python").unlink()
        verify = self.run_launcher("verify", packaged=True)
        self.assertEqual(verify.returncode, 0, verify.stderr)
        self.assertEqual((self.home / "verified.txt").read_text(), str(self.home), "verify reads the folder that runs")
        self.assertEqual(tree(self.harness), before, "a later run wrote into the packaged folder")

    def test_a_read_only_packaged_folder_is_copied_once_and_the_copy_is_reused(self):
        if is_root():
            self.skipTest("root writes to a read-only folder")
        read_only(self.harness)
        before = tree(self.harness)
        first = self.run_launcher("sim", packaged=True)
        self.assertEqual(first.returncode, 0, first.stderr)
        self.assertIn(self.packaged_copy_said(self.home), first.stderr)
        self.assertNotIn("read-only for this user", first.stderr)
        self.assertEqual(self.python_ran(self.home)[:3], [str(self.home), str(self.home / "playground"), "--stdio"])
        self.assertEqual(self.install_runs(self.home), ["--check", "<none>"])
        self.assertEqual(self.copied(self.home), tree(self.harness, metadata=False))
        (self.home / "copied-once").touch()
        second = self.run_launcher("sim", packaged=True)
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertNotIn("copying", second.stderr)
        self.assertTrue((self.home / "copied-once").exists(), "the second run made a new copy")
        self.assertEqual(self.install_runs(self.home), ["--check", "<none>", "--check"])
        self.assertEqual(tree(self.harness), before)

    def test_an_upgrade_copies_the_new_release_beside_the_old_copy_and_leaves_the_old_one_alone(self):
        old_home, new_home = self.home, self.home.parent / "2.2.0"
        first = self.run_launcher("sim", packaged=True, home=old_home)
        self.assertEqual(first.returncode, 0, first.stderr)
        old_copy = tree(old_home)
        write(self.harness / "playground" / "release.txt", "2.2.0\n")  # the upgrade's new packaged folder
        before = tree(self.harness)
        second = self.run_launcher("sim", packaged=True, home=new_home)
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertIn(self.packaged_copy_said(new_home), second.stderr)
        self.assertEqual(self.python_ran(new_home)[0], str(new_home))
        self.assertEqual((new_home / "playground" / "release.txt").read_text(), "2.2.0\n")
        self.assertEqual(self.copied(new_home), tree(self.harness, metadata=False))
        self.assertEqual(tree(old_home), old_copy, "the upgrade changed the old release's copy")
        self.assertEqual(tree(self.harness), before)

    def test_a_failed_install_in_the_copy_stops_with_its_code_and_the_next_run_resumes_in_the_copy(self):
        (self.harness / "install-exit").write_text("7")
        before = tree(self.harness)
        run = self.run_launcher("sim", packaged=True)
        self.assertEqual(run.returncode, 7)
        self.assertIn("the install stopped (exit 7); run the same command again to resume it", run.stderr)
        self.assertFalse((self.home / "python-ran.txt").exists())
        self.assertEqual(tree(self.harness), before)
        (self.home / "install-exit").write_text("0")
        again = self.run_launcher("sim", packaged=True)
        self.assertEqual(again.returncode, 0, again.stderr)
        self.assertNotIn("copying", again.stderr)
        self.assertEqual(self.install_runs(self.home), ["--check", "<none>", "--check", "<none>"])
        self.assertEqual(self.python_ran(self.home)[0], str(self.home))
        self.assertEqual(tree(self.harness), before)

    def test_packaged_needs_a_copy_home_and_one_that_names_the_packaged_folder_is_refused(self):
        before = tree(self.harness)
        for argv in [("--packaged", "sim"), ("--packaged", "--home", str(self.home), "sim"),
                     ("--home", "", "--packaged", "sim"), ("--home", str(self.home), "--packaged")]:
            with self.subTest(argv=argv):
                run = self.run_raw(*argv)
                self.assertEqual(run.returncode, 2, run.stderr)
                self.assertIn("usage: rcp.sh", run.stderr)
        link = self.tmp / "link-to-harness"
        link.symlink_to(self.harness)
        for home in [str(self.harness), str(self.harness) + "/", str(link)]:
            with self.subTest(home=home):
                run = self.run_raw("--home", home, "--packaged", "sim")
                self.assertEqual(run.returncode, 2, run.stderr)
                self.assertIn(f"--home names {self.harness} itself, a release package's folder, which nothing writes "
                              "into; name another folder", run.stderr)
        self.assertEqual(tree(self.harness), before)
        self.assertFalse(self.home.parent.exists())

    def test_a_usage_mistake_exits_2(self):
        for words in [(), ("serve",), ("sim", "--port", "1"), ("sim", "--http"), ("verify", "--all"),
                      ("bench", "--model", "m", "--arm", "plain"), ("bench", "--model", "m", "--out"),
                      ("bench", "--model", "m", "--out=x"), ("bench", "--model")]:
            with self.subTest(words=words):
                run = self.run_launcher(*words)
                self.assertEqual(run.returncode, 2, run.stderr)
                self.assertIn("usage: rcp.sh", run.stderr)

    def test_a_stop_sent_to_the_launcher_alone_ends_the_install_and_the_step_it_runs(self):
        # cerulion forwards a stop to the launcher's pid only; the install and its step never get it from anyone
        # else.
        write(self.harness / "install.sh", INSTALL_WITH_A_STEP, 0o755)
        for sig, code in STOPS:
            with self.subTest(signal=sig.name):
                for name in ("install-runs.txt", "step.pid"):
                    (self.harness / name).unlink(missing_ok=True)
                launcher = self.start_launcher("sim")
                step = wait_for(self.harness / "step.pid")
                self.assertIsNotNone(step, "the install's step never started")
                self.kill_at_cleanup(int(step))
                launcher.send_signal(sig)
                try:
                    _out, err = launcher.communicate(timeout=20)
                except subprocess.TimeoutExpired:
                    raise self.failureException(
                        f"{sig.name}: the launcher kept waiting for an install that never got the stop"
                    ) from None
                self.assertEqual(launcher.returncode, code, err)
                self.assertIn(f"the install stopped (exit {code}); run the same command again to resume it", err)
                self.assertTrue(ended(int(step)), f"{sig.name}: the install's step outlived the stop")
                self.assertFalse((self.harness / "installed").exists(), "the stopped install went on")
                self.assertFalse((self.harness / "python-ran.txt").exists(), "the server started after a stop")
                self.assertEqual(self.install_runs(), ["--check", "<none>"])

    def test_a_stop_during_the_install_check_ends_the_run_before_any_install(self):
        write(self.harness / "install.sh", CHECK_WITH_A_STEP, 0o755)
        for sig, code in STOPS:
            with self.subTest(signal=sig.name):
                for name in ("install-runs.txt", "step.pid"):
                    (self.harness / name).unlink(missing_ok=True)
                launcher = self.start_launcher("sim")
                step = wait_for(self.harness / "step.pid")
                self.assertIsNotNone(step, "the check's step never started")
                self.kill_at_cleanup(int(step))
                launcher.send_signal(sig)
                try:
                    _out, err = launcher.communicate(timeout=20)
                except subprocess.TimeoutExpired:
                    raise self.failureException(
                        f"{sig.name}: the launcher kept waiting for a check that never got the stop"
                    ) from None
                self.assertEqual(launcher.returncode, code, err)
                self.assertTrue(ended(int(step)), f"{sig.name}: the check's step outlived the stop")
                self.assertNotIn("First run", err)
                self.assertEqual(self.install_runs(), ["--check"], "the install ran after a stop")
                self.assertFalse((self.harness / "python-ran.txt").exists())

    def test_a_stop_during_the_copy_ends_the_run_and_leaves_no_partial_copy(self):
        # cp on PATH is one that says it started, then waits for the stop to be sent before it copies.
        tools = self.tmp / "tools"
        started = self.tmp / "copy-started"
        release = self.tmp / "copy-release"
        real_cp = shutil.which("cp")
        write(tools / "cp", f'#!/usr/bin/env bash\necho started > "{started}"\n'
                            f'for ((i=0; i<1200; i++)); do\n'
                            f'  if [ -e "{release}" ]; then exec "{real_cp}" "$@"; fi\n'
                            f'  sleep 0.05\ndone\nexit 1\n', 0o755)
        env = {"PATH": f"{tools}{os.pathsep}{os.environ['PATH']}"}
        before = tree(self.harness)
        for sig, code in STOPS:
            with self.subTest(signal=sig.name):
                started.unlink(missing_ok=True)
                release.unlink(missing_ok=True)
                launcher = self.start_launcher("sim", env=env, packaged=True)
                try:
                    self.assertIsNotNone(wait_for(started), "the copy never started")
                    launcher.send_signal(sig)
                finally:
                    release.touch()
                _out, err = launcher.communicate(timeout=20)
                self.assertEqual(launcher.returncode, code, err)
                self.assertEqual(sorted(p.name for p in self.home.parent.iterdir()), [],
                                 "a copy, whole or partial, was left behind")
                self.assertEqual(tree(self.harness), before)
                self.assertFalse((self.home / "python-ran.txt").exists())

    def test_the_install_runs_in_the_harness_folder_with_no_terminal_input_and_never_reads_the_mcp_stream(self):
        # Over stdio the client's first bytes may arrive while the install runs: they are the server's to read.
        install = INSTALL.replace('echo "INSTALL-PROGRESS"',
                                  'echo "INSTALL-PROGRESS"\ncat > "$here/install-stdin.txt"\n'
                                  'echo "${GIT_TERMINAL_PROMPT:-unset}" > "$here/install-git-prompt.txt"')
        write(self.harness / "install.sh", install, 0o755)
        write(self.harness / "venv" / "bin" / "python",
              PYTHON.replace('echo "PY-OUT"', 'cat > "$here/python-stdin.txt"\necho "PY-OUT"'), 0o755)
        run = self.run_launcher("sim", stdin="MCP-FIRST-BYTES\n")
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertEqual((self.harness / "install-stdin.txt").read_text(), "", "the install read the MCP stream")
        self.assertEqual((self.harness / "python-stdin.txt").read_text(), "MCP-FIRST-BYTES\n")
        self.assertEqual((self.harness / "install-git-prompt.txt").read_text(), "0\n",
                         "with no terminal to answer on, git must fail where it would ask")
        self.assertEqual((self.harness / "install-cwd.txt").read_text().splitlines(),
                         [str(self.harness), str(self.harness)], "the check and the install ran in another folder")
        for name in ("installed", "install-cwd.txt"):
            (self.harness / name).unlink()
        packaged = self.run_launcher("sim", packaged=True, stdin="")
        self.assertEqual(packaged.returncode, 0, packaged.stderr)
        self.assertEqual((self.home / "install-cwd.txt").read_text().splitlines(), [str(self.home), str(self.home)])

    def safe_path_python(self):
        """venv/bin/python as a real python3 of 3.11 or later, as the install's venv is, or a skip."""
        python = python_with_safe_path()
        if python is None:
            self.skipTest("needs a python3 of 3.11 or later, as the install's venv is")
        venv_python = self.harness / "venv" / "bin" / "python"
        venv_python.unlink()
        venv_python.symlink_to(python)
        (self.harness / "installed").touch()
        # The install's .pth puts src/ on the venv's path; PYTHONPATH stands in for it here.
        return {"OPENAI_API_KEY": "k", "PYTHONPATH": str(self.harness / "src")}

    def test_bench_imports_nothing_from_the_directory_it_starts_in(self):
        env = self.safe_path_python()
        # run-cell, and a Python it starts as run-cell starts its body record check: python -m in the directory it
        # inherits, with src/ on PYTHONPATH.
        write(self.harness / "src" / "cerulion_harness" / "__main__.py",
              "import os, subprocess, sys\n"
              "with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'bench-ran.txt'),"
              " 'w') as f:\n"
              "    f.write(' '.join(sys.argv[1:]))\n"
              "sys.exit(subprocess.run([sys.executable, '-m', 'cerulion_harness.child'],"
              " stdin=subprocess.DEVNULL).returncode)\n")
        write(self.harness / "src" / "cerulion_harness" / "child.py",
              "import os\n"
              "open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'child-ran.txt'), 'w')"
              ".write(os.getcwd())\n")
        # The directory bench starts in, where its results go, holds a package of the same name.
        for name in ("__init__.py", "__main__.py", "child.py"):
            write(self.tmp / "cerulion_harness" / name,
                  f"open({str(self.tmp / 'caller-ran.txt')!r}, 'a').write({name!r} + ' ran')\n")
        run = self.run_launcher("bench", "--model", "m", "--base-url", "https://example.test/v1", env=env)
        self.assertEqual(run.returncode, 0, run.stderr)
        self.assertFalse((self.tmp / "caller-ran.txt").exists(),
                         "bench, or a Python it started, ran the package of the directory it started in")
        said = (self.harness / "bench-ran.txt").read_text().split(" ")
        self.assertEqual(said[:5], ["run-cell", "--model", "m", "--base-url", "https://example.test/v1"])
        self.assertEqual(said[5], "--out")
        self.assertEqual(pathlib.Path(said[6]).parent, self.tmp)
        self.assertEqual((self.harness / "child-ran.txt").read_text(), str(self.harness))

    def test_a_stop_sent_to_bench_alone_ends_every_process_of_the_run(self):
        # run-cell starts the episode driver, which starts the episode; cerulion forwards a stop to the launcher's
        # pid only. On a stop, run-cell's subprocess.run gives the driver a quarter of a second and then kills it,
        # so the episode hears of the stop only when it reaches the episode itself.
        env = self.safe_path_python()
        driver = self.harness / "driver.py"
        write(driver, "import subprocess\n"
                      "episode = subprocess.Popen(['bash', '-c', 'echo $$ > \"$1/step.pid\"; exec sleep 30', '_',"
                      f" {str(self.harness)!r}], stdin=subprocess.DEVNULL)\n"
                      "episode.wait()\n")
        write(self.harness / "src" / "cerulion_harness" / "__main__.py",
              "import subprocess, sys\n"
              f"subprocess.run([sys.executable, {str(driver)!r}], stdin=subprocess.DEVNULL)\n")
        for sig, code in STOPS:
            with self.subTest(signal=sig.name):
                (self.harness / "step.pid").unlink(missing_ok=True)
                launcher = self.start_launcher("bench", "--model", "m", "--base-url", "https://example.test/v1",
                                               env=env)
                episode = wait_for(self.harness / "step.pid")
                self.assertIsNotNone(episode, "the episode never started")
                self.kill_at_cleanup(int(episode))
                launcher.send_signal(sig)
                try:
                    _out, err = launcher.communicate(timeout=20)
                except subprocess.TimeoutExpired:
                    raise self.failureException(
                        f"{sig.name}: the launcher kept waiting for a run that never got the stop"
                    ) from None
                self.assertEqual(launcher.returncode, code, err)
                self.assertTrue(ended(int(episode)), f"{sig.name}: the episode outlived the stop")

    def test_at_a_terminal_set_to_tostop_the_install_and_the_run_go_to_their_end(self):
        # With `stty tostop`, a process group that is not the terminal's foreground one is stopped when it writes
        # there, unless it ignores SIGTTOU. The install and run-cell run as their own group and print progress on
        # stderr, the terminal here.
        write(self.harness / "venv" / "bin" / "python",
              PYTHON.replace('echo "PY-OUT"', 'echo "RUN-PROGRESS" >&2\necho "PY-OUT"'), 0o755)
        for words, env, progress in [(("sim",), {}, b"INSTALL-PROGRESS"),
                                     (("bench", "--model", "m", "--base-url", "https://example.test/v1"),
                                      {"OPENAI_API_KEY": "k"}, b"RUN-PROGRESS")]:
            with self.subTest(verb=words[0]):
                (self.harness / "installed").unlink(missing_ok=True)
                code, terminal, stdout = self.run_at_a_terminal_with_tostop(words, env)
                self.assertEqual(code, 0, f"the launcher stopped or hung; terminal={terminal!r} out={stdout!r}")
                self.assertIn(b"INSTALL-PROGRESS", terminal)
                self.assertIn(progress, terminal)
                self.assertEqual(stdout, b"PY-OUT\n")
                self.assertEqual(self.python_ran()[0], str(self.harness))

    def run_at_a_terminal_with_tostop(self, words, env):
        """The launcher with a terminal set to tostop as its controlling terminal, stdin and stderr, and stdout a
        pipe: (its exit code, or None when it did not end within 20 s; what reached the terminal; its stdout)."""
        master, slave = pty.openpty()
        attrs = termios.tcgetattr(slave)
        attrs[3] |= termios.TOSTOP
        termios.tcsetattr(slave, termios.TCSANOW, attrs)

        def own_terminal():
            os.setsid()
            fcntl.ioctl(0, termios.TIOCSCTTY, 0)
            sigint_deliverable()
        launcher = subprocess.Popen(["bash", str(self.harness / "rcp.sh"), "--home", str(self.home), *words],
                                    cwd=self.tmp, env={**self.env, **env}, stdin=slave, stdout=subprocess.PIPE,
                                    stderr=slave, preexec_fn=own_terminal)
        os.close(slave)
        seen = []

        def drain():
            while True:
                try:
                    data = os.read(master, 4096)
                except OSError:
                    return
                if not data:
                    return
                seen.append(data)
        reader = threading.Thread(target=drain, daemon=True)
        reader.start()
        try:
            stdout, _ = launcher.communicate(timeout=20)
            code = launcher.returncode
        except subprocess.TimeoutExpired:
            # The launcher's group, and every group still running a stand-in of this folder.
            groups = {launcher.pid}
            for line in subprocess.run(["ps", "-A", "-o", "pgid=,command="], stdout=subprocess.PIPE,
                                       text=True).stdout.splitlines():
                if str(self.harness) in line:
                    groups.add(int(line.split()[0]))
            for group in groups:
                try:
                    os.killpg(group, signal.SIGKILL)
                except OSError:
                    pass
            stdout, _ = launcher.communicate()
            code = None
        reader.join(timeout=5)
        os.close(master)
        return code, b"".join(seen), stdout

if __name__ == "__main__":
    unittest.main()
