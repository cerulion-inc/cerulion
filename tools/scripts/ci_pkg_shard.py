#!/usr/bin/env python3
"""ci_pkg_shard.py - run one total, disjoint shard of a Cargo package's tests.

Splits a package's integration test binaries (`tests/*.rs`) across `n` shards
(`0..n-1`) using deterministic longest-processing-time (file-size) snake-draft
assignment, so Cargo only compiles, links, and runs 1/n of the integration test
binaries on each runner while balancing heavy test suites across shards.

Shard 0 also runs the package's unit tests (`--lib` and/or `--bins` when the
package declares those targets) and doctests (`--doc` when the package declares
a library target and the caller did not pass `--no-run`). When a package has a
lib or bin target, the snake draft starts at shard `n-1` so the largest
integration test file does not stack on top of `--lib` / `--doc`.

Usage:
  ci_pkg_shard.py --shard <k>/<n> -- cargo test [cargo-flags...] -p <pkg> [-- libtest-args...]
  ci_pkg_shard.py --check-workflow <path>
  ci_pkg_shard.py --self-test
"""

import json
import os
import re
import subprocess
import sys


def die(msg):
    print(f"ci_pkg_shard: error: {msg}", file=sys.stderr)
    sys.exit(2)


def parse_shard(spec):
    m = re.fullmatch(r"(\d+)/(\d+)", spec or "")
    if not m:
        die(f"invalid --shard {spec!r}; expected <index>/<count> (e.g. 0/2)")
    k, n = int(m.group(1)), int(m.group(2))
    if n < 2:
        die(f"shard count must be >= 2, got {n}")
    if not (0 <= k < n):
        die(f"shard index {k} out of range 0..{n - 1}")
    return k, n


def split_cargo_cmd(argv):
    """Split `cargo test [flags] [-- libtest-args]` into (pkg, cargo_flags, libtest_args)."""
    if len(argv) < 2 or argv[0] != "cargo" or argv[1] != "test":
        die(f"expected `cargo test ...`, got {' '.join(argv[:2])!r}")
    rest = argv[2:]
    if "--" in rest:
        sep = rest.index("--")
        cargo_flags, libtest_args = rest[:sep], rest[sep + 1 :]
    else:
        cargo_flags, libtest_args = rest, []

    pkg = None
    i = 0
    while i < len(cargo_flags):
        a = cargo_flags[i]
        if a in ("-p", "--package"):
            if i + 1 >= len(cargo_flags):
                die(f"{a} requires a package name")
            if pkg is not None:
                die("ci_pkg_shard accepts exactly one -p/--package")
            pkg = cargo_flags[i + 1]
            i += 2
            continue
        if a in ("--lib", "--bins", "--bin", "--test", "--tests", "--doc", "--all-targets"):
            die(f"cannot combine target selector {a!r} with --shard")
        i += 1
    if not pkg:
        die("missing -p/--package <name> in cargo test command")
    return pkg, cargo_flags, libtest_args


def target_source_bytes(src_path):
    """Total bytes of a test target file plus any sibling submodule directory."""
    total = os.path.getsize(src_path) if os.path.isfile(src_path) else 0
    stem, _ = os.path.splitext(src_path)
    if os.path.isdir(stem):
        for root, _, files in os.walk(stem):
            for fn in files:
                if fn.endswith(".rs"):
                    total += os.path.getsize(os.path.join(root, fn))
    return total


def package_targets(pkg, manifest_dir=None):
    """Return (has_lib, has_bins, [(test_name, bytes), ...]) from cargo metadata."""
    cmd = ["cargo", "metadata", "--no-deps", "--format-version", "1"]
    if manifest_dir:
        cmd += ["--manifest-path", os.path.join(manifest_dir, "Cargo.toml")]
    out = subprocess.check_output(cmd, text=True)
    meta = json.loads(out)
    matches = [p for p in meta.get("packages", []) if p.get("name") == pkg]
    if not matches:
        die(f"package {pkg!r} not found in cargo metadata")
    p = matches[0]
    has_lib = False
    has_bins = False
    tests = {}
    for t in p.get("targets", []):
        kinds = set(t.get("kind", []))
        if "lib" in kinds or "rlib" in kinds:
            has_lib = True
        if "bin" in kinds:
            has_bins = True
        if "test" in kinds:
            tests[t["name"]] = target_source_bytes(t["src_path"])
    return has_lib, has_bins, sorted(tests.items())


def shard_targets(has_lib, has_bins, weighted_tests, k, n):
    """Return (run_lib, run_bins, run_doc, selected_tests) for shard k of n.

    Uses deterministic file-size descending LPT snake-draft assignment across
    the n shards (tie-broken by test name).
    """
    ordered = sorted(weighted_tests, key=lambda item: (-item[1], item[0]))
    start = n - 1 if (has_lib or has_bins) else 0
    selected = []
    for idx, (name, _) in enumerate(ordered):
        cycle = idx // n
        pos = idx % n
        shard = (start + pos) % n if cycle % 2 == 0 else (start + (n - 1 - pos)) % n
        if shard == k:
            selected.append(name)
    selected.sort()
    run_lib = (k == 0) and has_lib
    run_bins = (k == 0) and has_bins
    run_doc = (k == 0) and has_lib
    return run_lib, run_bins, run_doc, selected


def build_commands(cargo_flags, libtest_args, run_lib, run_bins, run_doc, selected_tests):
    """Build the list of cargo commands to run for this shard."""
    cmds = []
    target_flags = []
    if run_lib:
        target_flags.append("--lib")
    if run_bins:
        target_flags.append("--bins")
    for name in selected_tests:
        target_flags += ["--test", name]
    if target_flags:
        cmd = ["cargo", "test", *cargo_flags, *target_flags]
        if libtest_args:
            cmd += ["--", *libtest_args]
        cmds.append(cmd)
    if run_doc and "--no-run" not in cargo_flags:
        doc_flags = [f for f in cargo_flags if f != "--no-fail-fast"]
        cmds.append(["cargo", "test", *doc_flags, "--doc"])
    return cmds


def check_workflow_text(text):
    """Verify every (os_bucket, pkg, n) shard group in a workflow covers 0..n-1 exactly."""
    problems = []
    cur_job = None
    cur_os = "unknown"
    groups = {}
    for lineno, line in enumerate(text.splitlines(), 1):
        m_job = re.match(r"^  ([A-Za-z0-9_-]+):\s*$", line)
        if m_job:
            cur_job = m_job.group(1)
            cur_os = "unknown"
            continue
        if cur_job and re.match(r"^    runs-on:", line):
            if "macos" in line.lower():
                cur_os = "macos"
            elif "ubuntu" in line.lower() or "linux" in line.lower():
                cur_os = "linux"
            else:
                cur_os = line.strip()
        if "ci_pkg_shard.py" in line and "--shard" in line and not line.lstrip().startswith("#"):
            m = re.search(r"ci_pkg_shard\.py\s+--shard\s+(\d+)/(\d+)\s+--\s+(cargo test\b[^\n]*)", line)
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py invocation: {line.strip()}")
                continue
            k, n = int(m.group(1)), int(m.group(2))
            rest = m.group(3)
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", rest)
            if not m_pkg:
                problems.append(f"L{lineno}: missing -p <pkg> in {rest}")
                continue
            pkg = m_pkg.group(1)
            groups.setdefault((cur_os, pkg), []).append((k, n, cur_job, lineno))

    for (os_bucket, pkg), entries in sorted(groups.items()):
        counts = {n for _, n, _, _ in entries}
        if len(counts) != 1:
            problems.append(f"{os_bucket}/{pkg}: mismatched shard counts {sorted(counts)}")
            continue
        n = next(iter(counts))
        seen = [k for k, _, _, _ in entries]
        want = list(range(n))
        if sorted(seen) != want:
            problems.append(
                f"{os_bucket}/{pkg}: shard indices {sorted(seen)} != expected {want}"
            )
    return problems, len(groups)


def self_test():
    fails = []

    def check(name, got, want):
        if got != want:
            fails.append(f"{name}: got {got!r}, want {want!r}")

    sample_tests = [(f"t_{i:02d}", (i + 1) * 100) for i in range(11)]
    expected_names = sorted(name for name, _ in sample_tests)
    for n in (2, 3, 4):
        all_sel = []
        lib_hits = 0
        bin_hits = 0
        doc_hits = 0
        for k in range(n):
            rl, rb, rd, sel = shard_targets(True, True, sample_tests, k, n)
            lib_hits += int(rl)
            bin_hits += int(rb)
            doc_hits += int(rd)
            all_sel.extend(sel)
        check(f"total_{n}", sorted(all_sel), expected_names)
        check(f"disjoint_{n}", len(all_sel), len(set(all_sel)))
        check(f"lib_once_{n}", lib_hits, 1)
        check(f"bin_once_{n}", bin_hits, 1)
        check(f"doc_once_{n}", doc_hits, 1)

    # Largest test avoids shard 0 when package has lib/bin
    _, _, _, s0 = shard_targets(True, False, [("small", 10), ("huge", 9999)], 0, 2)
    _, _, _, s1 = shard_targets(True, False, [("small", 10), ("huge", 9999)], 1, 2)
    check("largest_avoids_lib_shard0", s0, ["small"])
    check("largest_on_shard1", s1, ["huge"])

    pkg, cflags, largs = split_cargo_cmd(
        ["cargo", "test", "--timings", "-p", "cerulion_netd", "--features", "wan", "--", "--test-threads=1"]
    )
    check("parse_pkg", pkg, "cerulion_netd")
    check("parse_largs", largs, ["--test-threads=1"])
    cmds0 = build_commands(cflags, largs, True, True, True, ["a_test", "c_test"])
    check(
        "cmds0",
        cmds0,
        [
            ["cargo", "test", "--timings", "-p", "cerulion_netd", "--features", "wan", "--lib", "--bins", "--test", "a_test", "--test", "c_test", "--", "--test-threads=1"],
            ["cargo", "test", "--timings", "-p", "cerulion_netd", "--features", "wan", "--doc"],
        ],
    )
    cmds1 = build_commands(cflags, largs, False, False, False, ["b_test"])
    check(
        "cmds1",
        cmds1,
        [
            ["cargo", "test", "--timings", "-p", "cerulion_netd", "--features", "wan", "--test", "b_test", "--", "--test-threads=1"],
        ],
    )

    good_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 0/2 -- cargo test -p foo
  b:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 1/2 -- cargo test -p foo
"""
    probs, ngrps = check_workflow_text(good_wf)
    check("good_wf_probs", probs, [])
    check("good_wf_groups", ngrps, 1)

    missing_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 0/2 -- cargo test -p foo
"""
    probs, _ = check_workflow_text(missing_wf)
    check("missing_wf_detected", len(probs), 1)

    dup_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 0/2 -- cargo test -p foo
  b:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 0/2 -- cargo test -p foo
"""
    probs, _ = check_workflow_text(dup_wf)
    check("dup_wf_detected", len(probs), 1)

    if fails:
        for f in fails:
            print(f"FAIL: {f}", file=sys.stderr)
        sys.exit(1)
    print("ci_pkg_shard --self-test: OK")


def main(argv):
    if argv == ["--self-test"]:
        self_test()
        return 0
    if len(argv) == 2 and argv[0] == "--check-workflow":
        text = open(argv[1]).read()
        problems, ngrps = check_workflow_text(text)
        if problems:
            for p in problems:
                print(f"::error::{p}", file=sys.stderr)
            return 1
        print(f"ci_pkg_shard --check-workflow: {ngrps} sharded package group(s), 0 complaint(s)")
        return 0
    if len(argv) >= 4 and argv[0] == "--shard" and argv[2] == "--":
        k, n = parse_shard(argv[1])
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[3:])
        has_lib, has_bins, weighted = package_targets(pkg)
        rl, rb, rd, sel = shard_targets(has_lib, has_bins, weighted, k, n)
        cmds = build_commands(cargo_flags, libtest_args, rl, rb, rd, sel)
        print(
            f"ci_pkg_shard: {pkg} shard {k}/{n}: lib={rl} bins={rb} doc={rd} tests={len(sel)}/{len(weighted)}",
            flush=True,
        )
        if not cmds:
            print(f"ci_pkg_shard: {pkg} shard {k}/{n}: no targets in this shard", flush=True)
            return 0
        for cmd in cmds:
            print("+", " ".join(cmd), flush=True)
            rc = subprocess.run(cmd).returncode
            if rc != 0:
                return rc
        return 0
    die("usage: ci_pkg_shard.py (--self-test | --check-workflow <file> | --shard <k>/<n> -- cargo test ...)")


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
