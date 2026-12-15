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

SOUNDNESS RULES (fail-closed; never causes a stale build):
1. Any file dirty in the working tree (`git status --porcelain -z`, including
   both sides of renames/copies) keeps its current mtime (NOW).
2. Tracked symlinks are skipped (`os.path.islink`) so `os.utime` never alters
   a target file's mtime.
3. Exact mode: when `<target>/.ci-cache-base-sha` exists and names a commit
   present in local git history, only files byte-identical to that commit (not
   in `git diff --name-only <base_sha> HEAD` and not dirty) have mtime set to
   `<base_sha>`'s committer timestamp. Any 1-byte difference or revert keeps NOW.
4. Pre-stamp PR fallback mode: when `.ci-cache-base-sha` is absent, restore
   runs ONLY when a PR base diff is verifiable (`HEAD^2` merge commit or
   `GITHUB_BASE_REF` with reachable `origin/<base>`). Every PR-changed file
   keeps NOW; untouched base-branch files receive their latest local git
   committer timestamp (squash-merged on `main`). When neither `.ci-cache-base-sha`
   nor a PR base ref is available (e.g., `push` or `merge_group` against an
   unstamped cache), restore fails closed and leaves every file at NOW.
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


def _dirty_files(cwd):
    """Return tracked/untracked paths dirty in the working tree or index."""
    dirty = set()
    st = _git(["status", "--porcelain", "-z"], cwd=cwd, check=False)
    if st.returncode != 0:
        return dirty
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
    return dirty


def _pr_changed_files(cwd):
    """Return (changed_paths, has_verified_pr_base)."""
    changed = _dirty_files(cwd)
    has_pr_base = False
    # On pull_request, GitHub checks out refs/pull/N/merge whose first parent
    # is the target branch tip.
    p2 = _git(["rev-parse", "--verify", "-q", "HEAD^2"], cwd=cwd, check=False)
    if p2.returncode == 0:
        diff = _git(["diff", "--name-only", "--no-renames", "HEAD^1", "HEAD"], cwd=cwd, check=False)
        if diff.returncode == 0:
            changed.update(l for l in diff.stdout.splitlines() if l)
            has_pr_base = True
    else:
        base_ref = os.environ.get("GITHUB_BASE_REF", "").strip()
        if base_ref:
            ref = f"refs/remotes/origin/{base_ref}"
            if _git(["rev-parse", "--verify", "-q", ref], cwd=cwd, check=False).returncode == 0:
                diff = _git(["diff", "--name-only", "--no-renames", f"{ref}...HEAD"], cwd=cwd, check=False)
                if diff.returncode == 0:
                    changed.update(l for l in diff.stdout.splitlines() if l)
                    has_pr_base = True
    return changed, has_pr_base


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
    keep_now, has_pr_base = _pr_changed_files(root)

    stamp_path = os.path.join(target_dir, STAMP_NAME)
    if os.path.isfile(stamp_path):
        try:
            with open(stamp_path, encoding="utf-8", errors="replace") as fh:
                base_sha = fh.read().strip()
        except OSError:
            base_sha = ""
        if HEX_SHA_RE.fullmatch(base_sha) and _git(["cat-file", "-e", f"{base_sha}^{{commit}}"], cwd=root, check=False).returncode == 0:
            ct_res = _git(["show", "-s", "--format=%ct", base_sha], cwd=root, check=False)
            diff_res = _git(["diff", "--name-only", "--no-renames", base_sha, "HEAD"], cwd=root, check=False)
            if ct_res.returncode == 0 and diff_res.returncode == 0:
                base_ts = int(ct_res.stdout.strip())
                diff_paths = set(l for l in diff_res.stdout.splitlines() if l)
                skip = keep_now | diff_paths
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

    if not has_pr_base:
        print("ci_restore_git_mtime: skipped (no valid .ci-cache-base-sha and no PR base ref; fail-closed)", flush=True)
        return 0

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

    restored = 0
    kept = 0
    for rel in tracked:
        full = os.path.join(root, rel)
        if rel in keep_now or os.path.islink(full):
            kept += 1
            continue
        ts = file_ts.get(rel)
        if ts is None:
            if oldest_ts is not None and oldest_ts < newest_cache:
                ts = oldest_ts
            else:
                kept += 1
                continue
        try:
            os.utime(full, (ts, ts))
            restored += 1
        except OSError:
            pass
    print(
        f"ci_restore_git_mtime: pr-fallback (oldest={oldest_ts}, cache={int(newest_cache)}): restored {restored}/{len(tracked)}, kept {kept} at NOW",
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
        env.pop("GITHUB_BASE_REF", None)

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
        open(os.path.join(td, "changed_after_cache.rs"), "w").write("pub fn a() {}\n")
        open(os.path.join(td, "pr_file.rs"), "w").write("pub fn p() {}\n")
        open(os.path.join(td, "dirty.rs"), "w").write("pub fn d() {}\n")
        open(os.path.join(td, "rename_src.rs"), "w").write("pub fn r() {}\n")
        os.symlink("dirty.rs", os.path.join(td, "link.rs"))
        g(["add", "."])
        t_old = 1700000000
        g(["commit", "-m", "initial"], date=t_old)
        c_init = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=td, text=True).strip()

        t_cache = t_old + 1000
        t_after = t_cache + 1000
        fp_dir = os.path.join(td, "target", "debug", ".fingerprint", "foo-0123456789abcdef")
        os.makedirs(fp_dir)
        inv = os.path.join(fp_dir, "invoked.timestamp")
        open(inv, "w").write("")
        os.utime(inv, (t_cache, t_cache))

        # 1. Fail-closed on non-PR commit with no stamp (even with spoofed old committer date).
        open(os.path.join(td, "changed_after_cache.rs"), "w").write("pub fn a() { 1 }\n")
        g(["add", "changed_after_cache.rs"])
        g(["commit", "-m", "spoofed old commit on main"], date=t_old - 100)
        now = int(time.time()) + 5
        base_files = ("old.rs", "changed_after_cache.rs", "pr_file.rs", "dirty.rs", "rename_src.rs")
        touch_all(now, base_files)
        prev_base = os.environ.pop("GITHUB_BASE_REF", None)
        try:
            assert restore_mtimes(os.path.join(td, "target"), cwd=td) == 0
            for fn in base_files:
                assert int(os.stat(os.path.join(td, fn)).st_mtime) == now, f"fail-closed violated on {fn}"

            # Reset main cleanly to post-cache monotonic commit, then test GITHUB_BASE_REF branch.
            g(["reset", "--hard", c_init])
            open(os.path.join(td, "changed_after_cache.rs"), "w").write("pub fn a() { 2 }\n")
            g(["add", "changed_after_cache.rs"])
            g(["commit", "-m", "post-cache main"], date=t_after)
            c_main = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=td, text=True).strip()
            g(["update-ref", "refs/remotes/origin/main", c_main])

            # 2. Non-merge PR branch with GITHUB_BASE_REF=main and spoofed old committer date.
            g(["checkout", "-b", "pr", c_init])
            open(os.path.join(td, "pr_file.rs"), "w").write("pub fn p() { 99 }\n")
            g(["add", "pr_file.rs"])
            g(["commit", "-m", "spoofed old pr"], date=t_old - 5000)
            os.environ["GITHUB_BASE_REF"] = "main"
            touch_all(now, base_files)
            assert restore_mtimes(os.path.join(td, "target"), cwd=td) == 0
            assert int(os.stat(os.path.join(td, "old.rs")).st_mtime) == t_old
            assert int(os.stat(os.path.join(td, "pr_file.rs")).st_mtime) == now
            os.environ.pop("GITHUB_BASE_REF", None)

            # 3. PR merge commit (HEAD^2) fallback + dirty file + staged rename + symlink safety.
            g(["checkout", "main"])
            g(["merge", "--no-ff", "pr", "-m", "merge pr"], date=int(time.time()))
            open(os.path.join(td, "dirty.rs"), "w").write("pub fn d() { 7 }\n")
            g(["mv", "rename_src.rs", "rename_dst.rs"])
            active_files = ("old.rs", "changed_after_cache.rs", "pr_file.rs", "dirty.rs", "rename_dst.rs")
            touch_all(now, active_files)
            assert restore_mtimes(os.path.join(td, "target"), cwd=td) == 0
            assert int(os.stat(os.path.join(td, "old.rs")).st_mtime) == t_old
            assert int(os.stat(os.path.join(td, "changed_after_cache.rs")).st_mtime) == t_after
            assert int(os.stat(os.path.join(td, "pr_file.rs")).st_mtime) == now
            assert int(os.stat(os.path.join(td, "dirty.rs")).st_mtime) == now
            assert int(os.stat(os.path.join(td, "rename_dst.rs")).st_mtime) == now

            # 4. --stamp records exact HEAD SHA.
            assert stamp_target(os.path.join(td, "target"), cwd=td) == 0
            head_sha = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=td, text=True).strip()
            assert open(os.path.join(td, "target", STAMP_NAME), encoding="utf-8").read().strip() == head_sha

            # 5. Exact mode with distinct diff_paths vs keep_now:
            # Stamp at c_init so changed_after_cache.rs is ONLY in diff_paths (not keep_now),
            # while dirty.rs is ONLY in keep_now (not diff_paths).
            open(os.path.join(td, "target", STAMP_NAME), "w", encoding="utf-8").write(c_init + "\n")
            touch_all(now, active_files)
            assert restore_mtimes(os.path.join(td, "target"), cwd=td) == 0
            assert int(os.stat(os.path.join(td, "old.rs")).st_mtime) == t_old
            assert int(os.stat(os.path.join(td, "changed_after_cache.rs")).st_mtime) == now
            assert int(os.stat(os.path.join(td, "pr_file.rs")).st_mtime) == now
            assert int(os.stat(os.path.join(td, "dirty.rs")).st_mtime) == now
            assert int(os.stat(os.path.join(td, "rename_dst.rs")).st_mtime) == now

            # 6. Non-UTF-8 garbage in .ci-cache-base-sha falls back cleanly without crashing.
            open(os.path.join(td, "target", STAMP_NAME), "wb").write(b"\xff\xfe\x00bad\n")
            touch_all(now, active_files)
            assert restore_mtimes(os.path.join(td, "target"), cwd=td) == 0
            assert int(os.stat(os.path.join(td, "old.rs")).st_mtime) == t_old
            assert int(os.stat(os.path.join(td, "pr_file.rs")).st_mtime) == now
        finally:
            if prev_base is not None:
                os.environ["GITHUB_BASE_REF"] = prev_base

    print("ci_restore_git_mtime: self-test OK (6 scenarios)", flush=True)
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
