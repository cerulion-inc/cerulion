#!/usr/bin/env python3
"""ci_restore_git_mtime.py - restore git commit mtimes on unmodified workspace
files so Cargo reuses restored target/ fingerprints for untouched crates.

Usage:
  ci_restore_git_mtime.py [target-dir]           # restore mtimes after cache restore
  ci_restore_git_mtime.py --stamp [target-dir]   # stamp HEAD SHA before cache save
  ci_restore_git_mtime.py --self-test            # run self-test suite

WHY THIS EXISTS. `actions/checkout` writes every tracked file with mtime=NOW,
which is newer than every `.fingerprint/*/invoked.timestamp` inside a restored
Cargo `target/` cache. Cargo then treats every untouched workspace crate as
modified and recompiles them on every job.

SOUNDNESS RULES (fail-safe; never causes a stale build):
1. Any file dirty in the working tree (`git status --porcelain`) keeps its
   current mtime.
2. Any file changed by the PR / merge_group (`git diff --name-only <base> HEAD`)
   keeps its current mtime (NOW), even if its author/committer date is old.
3. Exact mode: when `<target>/.ci-cache-base-sha` exists and names a commit
   present in local git history, only files byte-identical to that commit (not
   in `git diff --name-only <base_sha> HEAD`) have mtime set to `<base_sha>`'s
   committer timestamp. Any 1-byte difference or revert keeps mtime=NOW.
4. Fallback mode (caches saved before `.ci-cache-base-sha` existed): walk
   `git log --format=%ct --name-only --no-renames` over local history and set
   each non-PR-changed file's mtime to its latest committer timestamp. Files
   untouched in the history window get the window's oldest commit timestamp
   ONLY when that timestamp is strictly older than the newest cached
   `invoked.timestamp` (otherwise fail safe and leave untouched files at NOW).
"""

import os
import subprocess
import sys
import tempfile
import time


STAMP_NAME = ".ci-cache-base-sha"


def _git(args, cwd=None, check=True):
    return subprocess.run(
        ["git", *args],
        cwd=cwd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        check=check,
    )


def _newest_fingerprint_mtime(target_dir):
    newest = 0.0
    for root, dirs, files in os.walk(target_dir):
        if os.path.basename(root) == ".fingerprint":
            for sub in dirs:
                inv = os.path.join(root, sub, "invoked.timestamp")
                try:
                    st = os.stat(inv)
                    if st.st_mtime > newest:
                        newest = st.st_mtime
                except OSError:
                    pass
            dirs[:] = []
    return newest


def _pr_changed_files(cwd):
    """Return tracked paths modified by the current PR or merge commit."""
    changed = set()
    # Dirty working tree files must always stay at NOW.
    st = _git(["status", "--porcelain", "-z"], cwd=cwd, check=False)
    if st.returncode == 0:
        for entry in st.stdout.split("\0"):
            if len(entry) > 3:
                changed.add(entry[3:])
    # On pull_request, GitHub checks out refs/pull/N/merge whose first parent
    # is the target branch tip.
    p2 = _git(["rev-parse", "--verify", "-q", "HEAD^2"], cwd=cwd, check=False)
    if p2.returncode == 0:
        diff = _git(["diff", "--name-only", "--no-renames", "HEAD^1", "HEAD"], cwd=cwd, check=False)
        if diff.returncode == 0:
            changed.update(l for l in diff.stdout.splitlines() if l)
    else:
        base_ref = os.environ.get("GITHUB_BASE_REF", "").strip()
        if base_ref:
            ref = f"refs/remotes/origin/{base_ref}"
            if _git(["rev-parse", "--verify", "-q", ref], cwd=cwd, check=False).returncode == 0:
                diff = _git(["diff", "--name-only", "--no-renames", f"{ref}...HEAD"], cwd=cwd, check=False)
                if diff.returncode == 0:
                    changed.update(l for l in diff.stdout.splitlines() if l)
    return changed


def stamp_target(target_dir, cwd=None):
    if not os.path.isdir(target_dir):
        print(f"ci_restore_git_mtime: stamp skipped ({target_dir} does not exist)", flush=True)
        return 0
    r = _git(["rev-parse", "HEAD"], cwd=cwd, check=False)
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

    ls = _git(["ls-files", "-z"], cwd=root, check=False)
    if ls.returncode != 0:
        print("ci_restore_git_mtime: skipped (not a git repo)", flush=True)
        return 0
    tracked = [p for p in ls.stdout.split("\0") if p]
    keep_now = _pr_changed_files(root)

    stamp_path = os.path.join(target_dir, STAMP_NAME)
    if os.path.isfile(stamp_path):
        base_sha = open(stamp_path, encoding="utf-8").read().strip()
        if base_sha and _git(["cat-file", "-e", f"{base_sha}^{{commit}}"], cwd=root, check=False).returncode == 0:
            ct_res = _git(["show", "-s", "--format=%ct", base_sha], cwd=root, check=False)
            diff_res = _git(["diff", "--name-only", "--no-renames", base_sha, "HEAD"], cwd=root, check=False)
            if ct_res.returncode == 0 and diff_res.returncode == 0:
                base_ts = int(ct_res.stdout.strip())
                diff_paths = set(l for l in diff_res.stdout.splitlines() if l)
                skip = keep_now | diff_paths
                restored = 0
                for rel in tracked:
                    if rel in skip:
                        continue
                    full = os.path.join(root, rel)
                    try:
                        os.utime(full, (base_ts, base_ts))
                        restored += 1
                    except OSError:
                        pass
                print(
                    f"ci_restore_git_mtime: exact base {base_sha[:12]}: restored {restored}/{len(tracked)} files, kept {len(skip)} at NOW",
                    flush=True,
                )
                return 0

    # Fallback mode for pre-stamp caches: walk local git commit history.
    newest_cache = _newest_fingerprint_mtime(target_dir)
    if newest_cache <= 0:
        print(f"ci_restore_git_mtime: skipped (no invoked.timestamp under {target_dir})", flush=True)
        return 0

    log = _git(["log", "--format=COMMIT:%ct", "--name-only", "--no-renames"], cwd=root, check=False)
    if log.returncode != 0:
        print("ci_restore_git_mtime: skipped (git log failed)", flush=True)
        return 0

    file_ts = {}
    cur_ts = None
    oldest_ts = None
    for line in log.stdout.splitlines():
        if line.startswith("COMMIT:"):
            cur_ts = int(line[7:])
            if oldest_ts is None or cur_ts < oldest_ts:
                oldest_ts = cur_ts
        elif line and cur_ts is not None and line not in file_ts:
            file_ts[line] = cur_ts

    use_oldest = oldest_ts is not None and oldest_ts < newest_cache
    restored = 0
    kept = 0
    for rel in tracked:
        if rel in keep_now:
            kept += 1
            continue
        ts = file_ts.get(rel)
        if ts is None:
            if not use_oldest:
                kept += 1
                continue
            ts = oldest_ts
        full = os.path.join(root, rel)
        try:
            os.utime(full, (ts, ts))
            restored += 1
        except OSError:
            pass
    print(
        f"ci_restore_git_mtime: git-log mode (oldest={oldest_ts}, cache={int(newest_cache)}, fill={use_oldest}): restored {restored}/{len(tracked)}, kept {kept} at NOW",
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

        g(["init", "-b", "main"])
        open(os.path.join(td, "old.rs"), "w").write("pub fn old() {}\n")
        open(os.path.join(td, "changed_after_cache.rs"), "w").write("pub fn a() {}\n")
        open(os.path.join(td, "pr_file.rs"), "w").write("pub fn p() {}\n")
        g(["add", "."])
        t_old = 1700000000
        g(["commit", "-m", "initial"], date=t_old)

        # Simulate cache built at t_cache = t_old + 1000
        t_cache = t_old + 1000
        t_after = t_cache + 1000
        fp_dir = os.path.join(td, "target", "debug", ".fingerprint", "foo-0123456789abcdef")
        os.makedirs(fp_dir)
        inv = os.path.join(fp_dir, "invoked.timestamp")
        open(inv, "w").write("")
        os.utime(inv, (t_cache, t_cache))

        # Main commit after cache
        open(os.path.join(td, "changed_after_cache.rs"), "w").write("pub fn a() { 2 }\n")
        g(["add", "changed_after_cache.rs"])
        g(["commit", "-m", "post-cache main"], date=t_after)

        # PR branch with spoofed old date merged into main via synthetic merge commit
        g(["checkout", "-b", "pr", "HEAD~1"])
        open(os.path.join(td, "pr_file.rs"), "w").write("pub fn p() { 99 }\n")
        g(["add", "pr_file.rs"])
        g(["commit", "-m", "spoofed old pr"], date=t_old - 5000)
        g(["checkout", "main"])
        g(["merge", "--no-ff", "pr", "-m", "merge pr"], date=int(time.time()))

        # Simulate actions/checkout setting all mtimes to NOW
        now = int(time.time()) + 5
        for fn in ("old.rs", "changed_after_cache.rs", "pr_file.rs"):
            os.utime(os.path.join(td, fn), (now, now))

        # Fallback mode check
        assert restore_mtimes(os.path.join(td, "target"), cwd=td) == 0
        m_old = int(os.stat(os.path.join(td, "old.rs")).st_mtime)
        m_after = int(os.stat(os.path.join(td, "changed_after_cache.rs")).st_mtime)
        m_pr = int(os.stat(os.path.join(td, "pr_file.rs")).st_mtime)
        assert m_old == t_old and m_old < t_cache, f"old.rs mtime {m_old} != {t_old}"
        assert m_after == t_after and m_after > t_cache, f"changed_after_cache.rs mtime {m_after} != {t_after}"
        assert m_pr == now and m_pr > t_cache, f"pr_file.rs mtime {m_pr} != {now} (PR diff must stay at NOW)"

        # Exact .ci-cache-base-sha mode check (even if a file reverts to old bytes)
        base_sha = subprocess.check_output(["git", "rev-parse", "HEAD~1"], cwd=td, text=True).strip()
        open(os.path.join(td, "target", STAMP_NAME), "w").write(base_sha + "\n")
        for fn in ("old.rs", "changed_after_cache.rs", "pr_file.rs"):
            os.utime(os.path.join(td, fn), (now, now))
        assert restore_mtimes(os.path.join(td, "target"), cwd=td) == 0
        assert int(os.stat(os.path.join(td, "old.rs")).st_mtime) == t_after
        assert int(os.stat(os.path.join(td, "changed_after_cache.rs")).st_mtime) == t_after
        assert int(os.stat(os.path.join(td, "pr_file.rs")).st_mtime) == now

    print("ci_restore_git_mtime: self-test OK (4 invariants)", flush=True)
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
