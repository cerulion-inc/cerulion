#!/usr/bin/env python3
"""ci_pkg_shard.py - run one total, disjoint shard of a Cargo package's tests
and build exact, feature-unified per-shard fixture prerequisites.

Splits a package's integration test binaries (`tests/*.rs`) across `n` shards
(`0..n-1`) using deterministic greedy Longest Processing Time (LPT) bin-packing
by weight (measured runtime override when known, otherwise source size,
tie-broken by test name), so oversized or slow test binaries (such as
`plain_run_resim_e2e_test`, `read_identity_oracle_test`,
`node_links_as_library_test`, `replay_engine_test`, `wan_plane_iroh_test`, or
`vizd_e2e_test`) isolate onto their own shard instead of stacking.

Shard 0 also runs the package's unit tests (`--lib` and/or `--bins` when the
package declares those targets) and doctests (`--doc` when the package declares
a library target and the caller did not pass `--no-run`). When a package has a
lib or bin target, shard 0 starts with a fixed weight bias so heavy integration
tests prefer shards 1..n-1.

Optional `--exclude t1,t2` removes specific heavy-dependency test binaries from
the shard rotation so they can run in a dedicated job via `--only t1,t2` or
`--test <name>`. `--check-workflow` verifies that every `(os, pkg)` shard group
(both enumerated jobs and `strategy: matrix: shard:` jobs) covers `0..n-1`
completely and disjointly AND that every excluded test is run explicitly in
another job on the same OS.

Usage:
  ci_pkg_shard.py --shard <k>/<n> [--exclude t1,t2] -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --only t1,t2 -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --core-prereqs <k>/<n>
  ci_pkg_shard.py --pkg-prereqs <pkg> <k>/<n> [--exclude t1,t2]
  ci_pkg_shard.py --waiver-prereqs
  ci_pkg_shard.py --prep (linux|macos)
  ci_pkg_shard.py --check-workflow <path>
  ci_pkg_shard.py --self-test
"""

import json
import os
import re
import subprocess
import sys

LIB_BIN_BIAS_BYTES = 450_000

# Measured slow test binaries whose wall-clock runtime far exceeds what file
# size alone predicts (e.g., spawning cargo or multi-daemon e2e harnesses).
# Assigning a high deterministic weight isolates them onto separate shards
# under LPT while keeping the partition 100% total and disjoint.
HEAVY_TEST_WEIGHTS = {
    ("cerulion_cli", "plain_run_resim_e2e_test"): 4_000_000,
    ("cerulion_cli", "read_identity_oracle_test"): 4_000_000,
    ("cerulion_cli_engine", "node_links_as_library_test"): 4_000_000,
    ("cerulion_cli_engine", "replay_engine_test"): 4_000_000,
    ("cerulion_netd", "wan_plane_iroh_test"): 2_500_000,
    ("cerulion_netd", "daemon_e2e_test"): 900_000,
    ("cerulion_netd", "automatic_serving_test"): 900_000,
    ("cerulion_vizd", "vizd_e2e_test"): 2_500_000,
}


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


def parse_name_list(spec):
    names = [x.strip() for x in (spec or "").split(",") if x.strip()]
    if not names:
        die(f"empty test name list: {spec!r}")
    for name in names:
        if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
            die(f"invalid test target name: {name!r}")
    return sorted(set(names))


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
            die(f"cannot combine target selector {a!r} with ci_pkg_shard")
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


def cargo_metadata_no_deps(manifest_dir=None):
    cmd = ["cargo", "metadata", "--no-deps", "--format-version", "1"]
    if manifest_dir:
        cmd += ["--manifest-path", os.path.join(manifest_dir, "Cargo.toml")]
    out = subprocess.check_output(cmd, text=True)
    return json.loads(out)


def package_targets(pkg, manifest_dir=None, meta=None):
    """Return (has_lib, has_bins, [(test_name, weight), ...]) from cargo metadata."""
    if meta is None:
        meta = cargo_metadata_no_deps(manifest_dir)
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
            w = max(
                target_source_bytes(t["src_path"]),
                HEAVY_TEST_WEIGHTS.get((pkg, t["name"]), 0),
            )
            tests[t["name"]] = w
    return has_lib, has_bins, sorted(tests.items())


def shard_targets(has_lib, has_bins, weighted_tests, k, n, exclude=()):
    """Return (run_lib, run_bins, run_doc, selected_tests) for shard k of n.

    Uses deterministic greedy LPT bin-packing (largest test assigned to the
    currently lightest shard; ties broken by highest shard index when shard 0
    carries lib/bin targets, otherwise lowest shard index).
    """
    excl = set(exclude)
    known = {name for name, _ in weighted_tests}
    missing = sorted(excl - known)
    if missing:
        die(f"--exclude names unknown test target(s): {', '.join(missing)}")

    filtered = [(name, w) for name, w in weighted_tests if name not in excl]
    ordered = sorted(filtered, key=lambda item: (-item[1], item[0]))

    weights = [0] * n
    if has_lib or has_bins:
        weights[0] = LIB_BIN_BIAS_BYTES
    buckets = [[] for _ in range(n)]
    for name, w in ordered:
        if has_lib or has_bins:
            best = min(range(n), key=lambda idx: (weights[idx], -idx))
        else:
            best = min(range(n), key=lambda idx: (weights[idx], idx))
        buckets[best].append(name)
        weights[best] += w

    selected = sorted(buckets[k])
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


def _test_fixture_pkgs(meta):
    """Return (fixture_pkg_names, pkg_has_default_feature) from cargo metadata."""
    fixtures = set()
    has_default = {}
    for p in meta.get("packages", []):
        name = p["name"]
        has_default[name] = "default" in p.get("features", {})
        if name.startswith("test_node_"):
            for t in p.get("targets", []):
                kinds = set(t.get("kind", []))
                if "cdylib" in kinds or "bin" in kinds:
                    fixtures.add(name)
    return fixtures, has_default


def _collect_test_sources(pkg_dir, test_names):
    """Return list of .rs files belonging to `test_names` plus `tests/common/`."""
    paths = []
    tdir = os.path.join(pkg_dir, "tests")
    for name in test_names:
        p = os.path.join(tdir, f"{name}.rs")
        if os.path.isfile(p):
            paths.append(p)
        sub = os.path.join(tdir, name)
        if os.path.isdir(sub):
            for root, _, files in os.walk(sub):
                for fn in files:
                    if fn.endswith(".rs"):
                        paths.append(os.path.join(root, fn))
    common_dir = os.path.join(tdir, "common")
    if os.path.isdir(common_dir):
        for root, _, files in os.walk(common_dir):
            for fn in files:
                if fn.endswith(".rs"):
                    paths.append(os.path.join(root, fn))
    return paths


def _read_concat(paths):
    chunks = []
    for path in paths:
        try:
            chunks.append(open(path, encoding="utf-8", errors="replace").read())
        except OSError:
            continue
    return "\n".join(chunks)


def detect_core_prereqs(shard_test_names, k, repo_root, meta):
    """Return packages to build for a cerulion_core shard (excluding upstream_waivers_test)."""
    fixtures, _ = _test_fixture_pkgs(meta)
    # upstream_waivers_test runs in its own dedicated parallel job
    active_tests = [t for t in shard_test_names if t != "upstream_waivers_test"]
    pkg_dir = os.path.join(repo_root, "crates", "cerulion_core")
    txt = _read_concat(_collect_test_sources(pkg_dir, active_tests))

    needed = {c for c in fixtures if c in txt}
    if (
        "CARGO_BIN_EXE_cerulion" in txt
        or 'join("cerulion")' in txt
        or 'built_binary("cerulion")' in txt
    ):
        needed.add("cerulion_cli")
    return sorted(needed)


def run_core_prereqs(spec):
    k, n = parse_shard(spec)
    repo_root = os.getcwd()
    out = subprocess.check_output(
        ["./tools/scripts/ci_test_shard.sh", "--list", "cerulion_core", str(k), str(n)],
        text=True,
    )
    shard_tests = [
        line.strip()
        for line in out.splitlines()
        if line.strip() and not line.strip().startswith("-")
    ]
    meta = cargo_metadata_no_deps()
    pkgs = detect_core_prereqs(shard_tests, k, repo_root, meta)
    print(f"ci_pkg_shard: core-prereqs {k}/{n}: {len(pkgs)} package(s): {pkgs}", flush=True)
    if not pkgs:
        return 0
    # Unify cerulion_core/test-helpers + native_ros2_messages/test-helpers so
    # the nextest invocation reuses the already-compiled core and message libs.
    cmd = [
        "cargo",
        "build",
        "--timings",
        "--locked",
        "--features",
        "cerulion_core/test-helpers,native_ros2_messages/test-helpers",
    ]
    for p in pkgs:
        cmd += ["-p", p]
    print("+", " ".join(cmd), flush=True)
    return subprocess.run(cmd).returncode


def run_pkg_prereqs(pkg, spec, exclude=()):
    """Build exact, feature-unified prerequisites for one shard of `pkg` in a single cargo build."""
    k, n = parse_shard(spec)
    meta = cargo_metadata_no_deps()
    pkg_dirs = {p["name"]: os.path.dirname(p["manifest_path"]) for p in meta.get("packages", [])}
    if pkg not in pkg_dirs:
        die(f"unknown package {pkg!r}")
    fixtures, has_default = _test_fixture_pkgs(meta)
    has_lib, has_bins, weighted = package_targets(pkg, meta=meta)
    _, _, _, sel = shard_targets(has_lib, has_bins, weighted, k, n, exclude=exclude)
    txt = _read_concat(_collect_test_sources(pkg_dirs[pkg], sel))
    shard_fixtures = sorted(c for c in fixtures if c in txt)

    if pkg == "cerulion_cli":
        pkgs = ["cerulion_cli", "cerulion_netd", *shard_fixtures]
        feats = [f"{p}/default" for p in pkgs if p != "cerulion_netd" and has_default.get(p)]
        feats.append("cerulion_core/test-helpers")
        cmd = ["cargo", "build", "--timings", "--locked", "--no-default-features"]
        for p in pkgs:
            cmd += ["-p", p]
        cmd += ["--features", ",".join(feats)]
    elif pkg == "cerulion_cli_engine":
        pkgs = ["cerulion_cli", "cerulion_bagd", "cerulion_wsd", "cerulion_netd", *shard_fixtures]
        feats = [f"{p}/default" for p in pkgs if p != "cerulion_netd" and has_default.get(p)]
        feats += ["cerulion_core/test-helpers", "cerulion_cli_engine/test-seams"]
        cmd = ["cargo", "build", "--timings", "--locked", "--no-default-features"]
        for p in pkgs:
            cmd += ["-p", p]
        cmd += ["--features", ",".join(feats)]
    elif pkg == "cerulion_netd":
        pkgs = ["cerulion_cli", "cerulion_netd"]
        if "cerulion-remoted" in txt or "cerulion_remoted" in txt:
            pkgs.append("cerulion_remoted")
        pkgs.extend(shard_fixtures)
        cmd = ["cargo", "build", "--timings", "--locked", "--features", "cerulion_core/test-helpers"]
        for p in pkgs:
            cmd += ["-p", p]
    elif pkg == "cerulion_bagd":
        if "cerulion-netd" not in txt and "cerulion_netd" not in txt:
            print(f"ci_pkg_shard: pkg-prereqs {pkg} {k}/{n}: no external binaries needed", flush=True)
            return 0
        cmd = [
            "cargo",
            "build",
            "--timings",
            "--locked",
            "--no-default-features",
            "-p",
            "cerulion_netd",
            "-p",
            "cerulion_bagd",
            "--features",
            "cerulion_core/test-helpers",
        ]
    elif pkg == "cerulion_vizd":
        if "cerulion-netd" not in txt and "cerulion_netd" not in txt:
            print(f"ci_pkg_shard: pkg-prereqs {pkg} {k}/{n}: no external binaries needed", flush=True)
            return 0
        cmd = [
            "cargo",
            "build",
            "--timings",
            "--locked",
            "--no-default-features",
            "-p",
            "cerulion_netd",
            "-p",
            "cerulion_vizd",
            "--features",
            "cerulion_netd/wan,cerulion_core/test-helpers",
        ]
    else:
        die(f"--pkg-prereqs does not support package {pkg!r}")

    print(
        f"ci_pkg_shard: pkg-prereqs {pkg} {k}/{n}: tests={len(sel)} fixtures={len(shard_fixtures)}",
        flush=True,
    )
    print("+", " ".join(cmd), flush=True)
    return subprocess.run(cmd).returncode


def run_waiver_prereqs():
    inv_path = os.path.join(os.getcwd(), "crates", "cerulion_core", "tests", "upstream_waivers_test.rs")
    text = open(inv_path, encoding="utf-8").read()
    blocks = []
    for const in ("WAIVED_2034", "WAIVED_2034_BINARIES"):
        m = re.search(rf"^const {const}:.*?^\];", text, re.M | re.S)
        if m:
            blocks.append(m.group(0))
    body = "\n".join(blocks)
    waiver_args = []
    total = 0
    for crate in ("cerulion_core", "cerulion_cli_engine", "cerulion_cli"):
        names = sorted(set(re.findall(rf'"crates/{crate}/tests/([a-z0-9_]+)\.rs"', body)))
        if not names:
            die(f"derived no waived test binaries for {crate}")
        total += len(names)
        print(f"derived {len(names)} waived test binaries for {crate}", flush=True)
        waiver_args += ["-p", crate]
        for t in names:
            waiver_args += ["--test", t]
    if total < 10:
        die(f"derived only {total} waived test binaries across crates, expected at least 10")
    cmd = ["cargo", "test", "--timings", "--locked", *waiver_args, "--no-run"]
    print("+", " ".join(cmd), flush=True)
    rc = subprocess.run(cmd).returncode
    if rc == 0:
        print(f"built {total} waived test binaries for the gate", flush=True)
    return rc


def run_prep(kind):
    runner_temp = os.environ.get("RUNNER_TEMP", "/tmp")
    out_dir = os.path.join(runner_temp, "cargo-timings")
    os.makedirs(out_dir, exist_ok=True)
    if kind == "macos":
        info = subprocess.check_output(
            ["bash", "-c", "uname -m; sysctl -n machdep.cpu.brand_string hw.ncpu hw.memsize"],
            text=True,
        )
        open(os.path.join(out_dir, "runner.txt"), "w").write(info)
        print(info, end="", flush=True)
        subprocess.run(["sudo", "sysctl", "-w", "kern.maxfiles=131072", "kern.maxfilesperproc=65536"], check=True)
        subprocess.run(["sudo", "launchctl", "limit", "maxfiles", "65536", "131072"], check=False)
    else:
        info = subprocess.check_output(
            ["bash", "-c", "uname -m; nproc; lscpu | grep -m1 'Model name' || true; grep MemTotal /proc/meminfo"],
            text=True,
        )
        open(os.path.join(out_dir, "runner.txt"), "w").write(info)
        print(info, end="", flush=True)
        if os.environ.get("RUNNER_ENVIRONMENT") == "github-hosted":
            subprocess.Popen(
                ["sudo", "bash", "-c", "rm -rf /usr/share/dotnet /usr/local/lib/android /opt/ghc /opt/hostedtoolcache/CodeQL"],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
    return 0


def check_workflow_text(text):
    """Verify every (os_bucket, pkg) shard group covers 0..n-1 and every --exclude is covered.

    Understands both enumerated shard jobs (`--shard 0/3`, `--shard 1/3`, ...)
    and matrix jobs (`matrix: shard: [0, 1, 2]` with `--shard ${{ matrix.shard }}/3`).
    """
    problems = []
    cur_job = None
    cur_os = "unknown"
    cur_matrix_shards = None
    groups = {}
    explicit_tests = {}
    for lineno, line in enumerate(text.splitlines(), 1):
        m_job = re.match(r"^  ([A-Za-z0-9_-]+):\s*$", line)
        if m_job:
            cur_job = m_job.group(1)
            cur_os = "unknown"
            cur_matrix_shards = None
            continue
        if cur_job and re.match(r"^    runs-on:", line):
            if "macos" in line.lower():
                cur_os = "macos"
            elif "ubuntu" in line.lower() or "linux" in line.lower():
                cur_os = "linux"
            else:
                cur_os = line.strip()
        if cur_job:
            m_mat = re.match(r"^\s+shard:\s*\[([^\]]+)\]\s*$", line)
            if m_mat:
                try:
                    cur_matrix_shards = [int(x.strip()) for x in m_mat.group(1).split(",") if x.strip()]
                except ValueError:
                    cur_matrix_shards = None
        if line.lstrip().startswith("#"):
            continue
        if "ci_pkg_shard.py" in line and "--shard" in line:
            m = re.search(
                r"ci_pkg_shard\.py\s+--shard\s+(\d+|\$\{\{\s*matrix\.shard\s*\}\})/(\d+)(?:\s+--exclude\s+([A-Za-z0-9_,-]+))?\s+--\s+(cargo test\b[^\n]*)",
                line,
            )
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py invocation: {line.strip()}")
                continue
            raw_k, n = m.group(1), int(m.group(2))
            excl = tuple(sorted(set(x for x in (m.group(3) or "").split(",") if x)))
            rest = m.group(4)
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", rest)
            if not m_pkg:
                problems.append(f"L{lineno}: missing -p <pkg> in {rest}")
                continue
            pkg = m_pkg.group(1)
            if raw_k.isdigit():
                ks = [int(raw_k)]
            else:
                if not cur_matrix_shards:
                    problems.append(f"L{lineno}: matrix.shard used without integer `shard: [...]` matrix in job {cur_job}")
                    continue
                ks = cur_matrix_shards
            for k in ks:
                groups.setdefault((cur_os, pkg), []).append((k, n, excl, cur_job, lineno))
        elif "ci_pkg_shard.py" in line and "--only" in line:
            m = re.search(
                r"ci_pkg_shard\.py\s+--only\s+([A-Za-z0-9_,-]+)\s+--\s+(cargo test\b[^\n]*)",
                line,
            )
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py --only invocation: {line.strip()}")
                continue
            only_names = [x for x in m.group(1).split(",") if x]
            rest = m.group(2)
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", rest)
            if not m_pkg:
                problems.append(f"L{lineno}: missing -p <pkg> in {rest}")
                continue
            pkg = m_pkg.group(1)
            for t in only_names:
                explicit_tests.setdefault((cur_os, pkg), set()).add(t)
        elif "cargo test" in line and "--test " in line:
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", line)
            if m_pkg:
                pkg = m_pkg.group(1)
                for t in re.findall(r"--test\s+([A-Za-z0-9_-]+)", line):
                    explicit_tests.setdefault((cur_os, pkg), set()).add(t)

    for (os_bucket, pkg), entries in sorted(groups.items()):
        counts = {n for _, n, _, _, _ in entries}
        if len(counts) != 1:
            problems.append(f"{os_bucket}/{pkg}: mismatched shard counts {sorted(counts)}")
            continue
        excls = {excl for _, _, excl, _, _ in entries}
        if len(excls) != 1:
            problems.append(f"{os_bucket}/{pkg}: mismatched --exclude lists {sorted(excls)}")
            continue
        n = next(iter(counts))
        seen = [k for k, _, _, _, _ in entries]
        want = list(range(n))
        if sorted(seen) != want:
            problems.append(
                f"{os_bucket}/{pkg}: shard indices {sorted(seen)} != expected {want}"
            )
        excl = next(iter(excls))
        covered = explicit_tests.get((os_bucket, pkg), set())
        missing = [t for t in excl if t not in covered]
        if missing:
            problems.append(
                f"{os_bucket}/{pkg}: excluded test(s) {missing} not run by any --only or --test step on {os_bucket}"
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

    # Greedy LPT isolates a single giant test onto its own shard
    skewed = [("giant", 2_500_000)] + [(f"small_{i}", 100_000) for i in range(10)]
    _, _, _, b0 = shard_targets(True, False, skewed, 0, 3)
    _, _, _, b1 = shard_targets(True, False, skewed, 1, 3)
    _, _, _, b2 = shard_targets(True, False, skewed, 2, 3)
    check("lpt_isolates_giant", b2, ["giant"])
    check("lpt_balances_rest", sorted(b0 + b1 + b2), sorted(n for n, _ in skewed))
    check("lpt_no_stack_on_giant", len(b2), 1)

    # --exclude omits excluded tests from all shards
    all_excl = []
    for k in range(2):
        _, _, _, sel = shard_targets(True, False, [("a", 10), ("b", 20), ("c", 30)], k, 2, exclude=["b"])
        all_excl.extend(sel)
    check("exclude_omits", sorted(all_excl), ["a", "c"])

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
    strategy:
      matrix:
        shard: [0, 1]
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard ${{ matrix.shard }}/2 --exclude heavy_test -- cargo test -p foo
  c:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --only heavy_test -- cargo test -p foo
"""
    probs, ngrps = check_workflow_text(good_wf)
    check("good_matrix_wf_probs", probs, [])
    check("good_matrix_wf_groups", ngrps, 1)

    bad_matrix_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    strategy:
      matrix:
        shard: [0, 1]
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard ${{ matrix.shard }}/3 -- cargo test -p foo
"""
    probs, _ = check_workflow_text(bad_matrix_wf)
    check("bad_matrix_wf_detected", len(probs), 1)

    uncovered_excl_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 0/2 --exclude heavy_test -- cargo test -p foo
  b:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 1/2 --exclude heavy_test -- cargo test -p foo
"""
    probs, _ = check_workflow_text(uncovered_excl_wf)
    check("uncovered_excl_detected", len(probs), 1)

    mismatch_excl_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 0/2 --exclude heavy_test -- cargo test -p foo
  b:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 1/2 -- cargo test -p foo
"""
    probs, _ = check_workflow_text(mismatch_excl_wf)
    check("mismatch_excl_detected", len(probs), 1)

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
    if len(argv) == 2 and argv[0] == "--core-prereqs":
        return run_core_prereqs(argv[1])
    if len(argv) >= 3 and argv[0] == "--pkg-prereqs":
        pkg, spec = argv[1], argv[2]
        exclude = []
        if len(argv) == 5 and argv[3] == "--exclude":
            exclude = parse_name_list(argv[4])
        elif len(argv) != 3:
            die("usage: ci_pkg_shard.py --pkg-prereqs <pkg> <k>/<n> [--exclude <t1,t2>]")
        return run_pkg_prereqs(pkg, spec, exclude=exclude)
    if argv == ["--waiver-prereqs"]:
        return run_waiver_prereqs()
    if len(argv) == 2 and argv[0] == "--prep" and argv[1] in ("linux", "macos"):
        return run_prep(argv[1])
    if len(argv) >= 4 and argv[0] == "--only" and argv[2] == "--":
        only_names = parse_name_list(argv[1])
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[3:])
        _, _, weighted = package_targets(pkg)
        known = {name for name, _ in weighted}
        missing = [t for t in only_names if t not in known]
        if missing:
            die(f"--only names unknown test target(s) in {pkg}: {', '.join(missing)}")
        cmds = build_commands(cargo_flags, libtest_args, False, False, False, only_names)
        print(f"ci_pkg_shard: {pkg} --only {','.join(only_names)}", flush=True)
        for cmd in cmds:
            print("+", " ".join(cmd), flush=True)
            rc = subprocess.run(cmd).returncode
            if rc != 0:
                return rc
        return 0
    if len(argv) >= 4 and argv[0] == "--shard":
        k, n = parse_shard(argv[1])
        exclude = []
        idx = 2
        if idx + 1 < len(argv) and argv[idx] == "--exclude":
            exclude = parse_name_list(argv[idx + 1])
            idx += 2
        if idx >= len(argv) or argv[idx] != "--":
            die("expected `-- cargo test ...` after --shard / --exclude")
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[idx + 1 :])
        has_lib, has_bins, weighted = package_targets(pkg)
        rl, rb, rd, sel = shard_targets(has_lib, has_bins, weighted, k, n, exclude=exclude)
        cmds = build_commands(cargo_flags, libtest_args, rl, rb, rd, sel)
        print(
            f"ci_pkg_shard: {pkg} shard {k}/{n}: lib={rl} bins={rb} doc={rd} tests={len(sel)}/{len(weighted) - len(exclude)} (excluded={len(exclude)})",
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
    die("usage: ci_pkg_shard.py (--self-test | --check-workflow <file> | --core-prereqs <k>/<n> | --pkg-prereqs <pkg> <k>/<n> [--exclude t1,t2] | --waiver-prereqs | --prep linux|macos | --only <t1,t2> -- cargo test ... | --shard <k>/<n> [--exclude <t1,t2>] -- cargo test ...)")


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
