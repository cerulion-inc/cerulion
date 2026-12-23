#!/usr/bin/env python3
"""ci_restore_git_mtime.py - restore git commit mtimes on workspace files that
are byte-identical to the stamped base commit of a restored Cargo target cache.

Usage:
  ci_restore_git_mtime.py [target-dir]           # restore mtimes after cache restore
  ci_restore_git_mtime.py --stamp [target-dir]   # stamp HEAD SHA before cache save
  ci_restore_git_mtime.py --self-test            # run self-test suite

WHY THIS EXISTS. `actions/checkout` writes every tracked file with mtime=NOW,
which is newer than every `.fingerprint/*/invoked.timestamp` inside a restored
Cargo `target/` cache. Cargo then treats every untouched workspace crate as
modified and recompiles them on every job.

SOUNDNESS RULES (strict exact mode; fail-closed; never causes a stale build):
1. Restore runs ONLY when `<target>/.ci-cache-base-sha` exists, matches a valid
   hex commit SHA, and resolves to a commit in local git history. Whenever the
   stamp is missing, corrupt, or unreachable (including on pull requests against
   pre-stamp caches), restore fails closed and leaves every file at NOW.
2. Any file dirty in the working tree or index (`git status --porcelain -z`,
   including both sides of renames/copies) keeps NOW. If `git status` fails,
   restore fails closed and touches nothing.
3. Any file differing from `<base_sha>` (`git diff --name-only --no-renames -z
   <base_sha> HEAD`) keeps NOW, including reverts, renames, and non-ASCII paths.
4. Tracked symlinks are skipped (`os.path.islink`) so `os.utime` never alters
   a target file's mtime.
5. `--stamp` verifies there are no tracked dirty files before writing `HEAD`.
"""

import os
import re
import subprocess
import sys
import tempfile
import time


STAMP_NAME = ".ci-cache-base-sha"
HEX_SHA_RE = re.compile(r"[0-9a-fA-F]{7,64}")


def _git(args, cwd=None, check=True):
    return subprocess.run(
        ["git", *args],
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        check=check,
    )


def _dirty_files(cwd, include_untracked=True):
    """Return (dirty_set, ok) from `git status --porcelain -z`."""
    args = ["status", "--porcelain", "-z"]
    if not include_untracked:
        args.append("--untracked-files=no")
    st = _git(args, cwd=cwd, check=False)
    if st.returncode != 0:
        return None, False
    dirty = set()
    parts = st.stdout.split("\0")
    i = 0
    while i < len(parts):
        entry = parts[i]
        i += 1
        if len(entry) <= 3:
            continue
        xy = entry[:2]
        dirty.add(entry[3:])
        if "R" in xy or "C" in xy:
            if i < len(parts) and parts[i]:
                dirty.add(parts[i])
            i += 1
    return dirty, True


def stamp_target(target_dir, cwd=None):
    root = cwd or os.getcwd()
    if not os.path.isdir(target_dir):
        print(f"ci_restore_git_mtime: stamp skipped ({target_dir} does not exist)", flush=True)
        return 0
    dirty, ok = _dirty_files(root, include_untracked=False)
    if not ok or dirty:
        print("ci_restore_git_mtime: stamp skipped (working tree has tracked modifications)", flush=True)
        return 0
    r = _git(["rev-parse", "HEAD"], cwd=root, check=False)
    if r.returncode != 0:
        print("ci_restore_git_mtime: stamp skipped (git rev-parse HEAD failed)", flush=True)
        return 0
    sha = r.stdout.strip()
    path = os.path.join(target_dir, STAMP_NAME)
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(sha + "\n")
    print(f"ci_restore_git_mtime: stamped {path} with {sha[:12]}", flush=True)
    return 0


def restore_mtimes(target_dir, cwd=None):
    root = cwd or os.getcwd()
    if not os.path.isdir(target_dir):
        print(f"ci_restore_git_mtime: skipped ({target_dir} absent; cold build)", flush=True)
        return 0

    stamp_path = os.path.join(target_dir, STAMP_NAME)
    if not os.path.isfile(stamp_path):
        print("ci_restore_git_mtime: skipped (no .ci-cache-base-sha; fail-closed)", flush=True)
        return 0
    try:
        with open(stamp_path, encoding="utf-8", errors="replace") as fh:
            base_sha = fh.read().strip()
    except OSError:
        print("ci_restore_git_mtime: skipped (unreadable .ci-cache-base-sha; fail-closed)", flush=True)
        return 0
    if not HEX_SHA_RE.fullmatch(base_sha):
        print("ci_restore_git_mtime: skipped (invalid .ci-cache-base-sha; fail-closed)", flush=True)
        return 0
    if _git(["cat-file", "-e", f"{base_sha}^{{commit}}"], cwd=root, check=False).returncode != 0:
        print(f"ci_restore_git_mtime: skipped (base {base_sha[:12]} not in local history; fail-closed)", flush=True)
        return 0

    dirty, ok = _dirty_files(root, include_untracked=True)
    if not ok:
        print("ci_restore_git_mtime: skipped (git status failed; fail-closed)", flush=True)
        return 0

    ls = _git(["ls-files", "-z"], cwd=root, check=False)
    ct_res = _git(["show", "-s", "--format=%ct", base_sha], cwd=root, check=False)
    diff_res = _git(["diff", "--name-only", "--no-renames", "-z", base_sha, "HEAD"], cwd=root, check=False)
    if ls.returncode != 0 or ct_res.returncode != 0 or diff_res.returncode != 0:
        print("ci_restore_git_mtime: skipped (git inspection failed; fail-closed)", flush=True)
        return 0

    tracked = [p for p in ls.stdout.split("\0") if p]
    base_ts = int(ct_res.stdout.strip())
    diff_paths = {p for p in diff_res.stdout.split("\0") if p}
    skip = dirty | diff_paths

    restored = 0
    kept = 0
    for rel in tracked:
        full = os.path.join(root, rel)
        if rel in skip or os.path.islink(full):
            kept += 1
            continue
        try:
            os.utime(full, (base_ts, base_ts))
            restored += 1
        except OSError:
            pass
    print(
        f"ci_restore_git_mtime: exact base {base_sha[:12]}: restored {restored}/{len(tracked)} files, kept {kept} at NOW",
        flush=True,
    )
    return 0


def self_test():
    with tempfile.TemporaryDirectory(prefix="ci-mtime-selftest-") as td:
        env = dict(
            os.environ,
            GIT_AUTHOR_NAME="Test",
            GIT_AUTHOR_EMAIL="test@example.com",
            GIT_COMMITTER_NAME="Test",
            GIT_COMMITTER_EMAIL="test@example.com",
        )

        def g(args, date=None):
            e = dict(env)
            if date is not None:
                e["GIT_AUTHOR_DATE"] = f"{date} +0000"
                e["GIT_COMMITTER_DATE"] = f"{date} +0000"
            subprocess.run(["git", *args], cwd=td, env=e, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)

        def touch_all(ts, names):
            for fn in names:
                p = os.path.join(td, fn)
                if os.path.exists(p) and not os.path.islink(p):
                    os.utime(p, (ts, ts))

        g(["init", "-b", "main"])
        open(os.path.join(td, "old.rs"), "w").write("pub fn old() {}\n")
        open(os.path.join(td, "changed.rs"), "w").write("pub fn a() {}\n")
        open(os.path.join(td, "pr_file.rs"), "w").write("pub fn p() {}\n")
        open(os.path.join(td, "dirty.rs"), "w").write("pub fn d() {}\n")
        open(os.path.join(td, "rename_src.rs"), "w").write("pub fn r() {}\n")
        open(os.path.join(td, "caf\u00e9.rs"), "w").write("pub fn c() {}\n")
        os.symlink("dirty.rs", os.path.join(td, "link.rs"))
        g(["add", "."])
        t_old = 1700000000
        g(["commit", "-m", "initial"], date=t_old)
        c_init = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=td, text=True).strip()

        target = os.path.join(td, "target")
        os.makedirs(target)

        # Post-base commit modifying changed.rs and non-ASCII café.rs.
        open(os.path.join(td, "changed.rs"), "w").write("pub fn a() { 2 }\n")
        open(os.path.join(td, "caf\u00e9.rs"), "w").write("pub fn c() { 2 }\n")
        g(["add", "changed.rs", "caf\u00e9.rs"])
        g(["commit", "-m", "post-base"], date=t_old + 2000)

        # PR merge commit (HEAD^2) with spoofed old date.
        g(["checkout", "-b", "pr", c_init])
        open(os.path.join(td, "pr_file.rs"), "w").write("pub fn p() { 99 }\n")
        g(["add", "pr_file.rs"])
        g(["commit", "-m", "spoofed old pr"], date=t_old - 5000)
        g(["checkout", "main"])
        g(["merge", "--no-ff", "pr", "-m", "merge pr"], date=t_old + 3000)
        head_sha = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=td, text=True).strip()

        now = int(time.time()) + 5
        base_files = ("old.rs", "changed.rs", "pr_file.rs", "dirty.rs", "rename_src.rs", "caf\u00e9.rs")

        # 1. Fail-closed when .ci-cache-base-sha is missing (even on a PR merge commit).
        touch_all(now, base_files)
        assert restore_mtimes(target, cwd=td) == 0
        for fn in base_files:
            assert int(os.stat(os.path.join(td, fn)).st_mtime) == now, f"expected fail-closed on {fn}"

        # 2. --stamp records exact HEAD SHA on clean tree and refuses dirty tree.
        assert stamp_target(target, cwd=td) == 0
        assert open(os.path.join(target, STAMP_NAME), encoding="utf-8").read().strip() == head_sha

        # 3. Exact mode: distinct diff_paths (changed.rs, café.rs, pr_file.rs) vs
        #    dirty (dirty.rs, both sides of rename_src.rs -> rename_dst.rs) + symlink safety.
        open(os.path.join(td, "dirty.rs"), "w").write("pub fn d() { 7 }\n")
        g(["mv", "rename_src.rs", "rename_dst.rs"])
        dirty_set, ok = _dirty_files(td)
        assert ok and "dirty.rs" in dirty_set and "rename_src.rs" in dirty_set and "rename_dst.rs" in dirty_set
        os.unlink(os.path.join(target, STAMP_NAME))
        assert stamp_target(target, cwd=td) == 0
        assert not os.path.exists(os.path.join(target, STAMP_NAME)), "--stamp must skip dirty tree"

        open(os.path.join(target, STAMP_NAME), "w", encoding="utf-8").write(c_init + "\n")
        active_files = ("old.rs", "changed.rs", "pr_file.rs", "dirty.rs", "rename_dst.rs", "caf\u00e9.rs")
        touch_all(now, active_files)
        assert restore_mtimes(target, cwd=td) == 0
        assert int(os.stat(os.path.join(td, "old.rs")).st_mtime) == t_old
        assert int(os.stat(os.path.join(td, "changed.rs")).st_mtime) == now
        assert int(os.stat(os.path.join(td, "pr_file.rs")).st_mtime) == now
        assert int(os.stat(os.path.join(td, "dirty.rs")).st_mtime) == now
        assert int(os.stat(os.path.join(td, "rename_dst.rs")).st_mtime) == now
        assert int(os.stat(os.path.join(td, "caf\u00e9.rs")).st_mtime) == now

        # 4. Bad stamps (non-UTF-8, embedded NUL, invalid hex, missing commit) fail closed cleanly.
        for bad in (b"\xff\xfe\x00bad\n", b"deadbeef\x00\n", b"not-a-sha\n", b"0" * 40 + b"\n"):
            open(os.path.join(target, STAMP_NAME), "wb").write(bad)
            touch_all(now, active_files)
            assert restore_mtimes(target, cwd=td) == 0
            assert int(os.stat(os.path.join(td, "old.rs")).st_mtime) == now

    print("ci_restore_git_mtime: self-test OK (4 exact-mode scenarios)", flush=True)
    return 0


def main(argv):
    if argv == ["--self-test"]:
        return self_test()
    if argv[:1] == ["--stamp"]:
        target = argv[1] if len(argv) > 1 else "target"
        return stamp_target(target)
    if len(argv) <= 1:
        target = argv[0] if argv else "target"
        return restore_mtimes(target)
    print("usage: ci_restore_git_mtime.py [target-dir] | --stamp [target-dir] | --self-test", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
