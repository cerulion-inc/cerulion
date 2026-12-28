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
`--test <name>`. Optional `--anchor pkg[:feat],...` adds workspace anchor
packages to Cargo's feature resolution so third-party and core crates match the
restored cache and prereq build with zero duplicate recompilation, while still
executing only the target package's tests.

`--check-workflow` verifies that every `(os, pkg)` shard group (both enumerated
jobs and `strategy: matrix: shard:` jobs) covers `0..n-1` completely and
disjointly AND that every excluded test is run explicitly in another job on the
same OS.

Usage:
  ci_pkg_shard.py --shard <k>/<n> [--exclude t1,t2] [--anchor p[:f],...] [--lib-anchor p[:f],...] [--sync-prereqs] [--build-and-run] [--build-bin b1,b2] [--no-core-helper] [--no-default-features] [--no-lib] [--test-env K=V] -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --split-test <test> <k>/<n> [--anchor p[:f],...] [--sync-prereqs] [--build-and-run] [--build-bin b1,b2] [--no-core-helper] [--no-default-features] [--test-env K=V] -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --only t1,t2 [--anchor p[:f],...] [--sync-prereqs] [--build-and-run] [--build-bin b1,b2] [--no-core-helper] [--no-default-features] [--test-env K=V] -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --run-tests-only [--anchor p[:f],...] [--build-and-run] [--build-bin b1,b2] [--no-core-helper] [--no-default-features] [--test-env K=V] -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --run-pkg [--anchor p[:f],...] [--lib-anchor p[:f],...] [--build-and-run] [--build-bin b1,b2] [--no-core-helper] [--no-default-features] [--no-lib] [--test-env K=V] -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --units-only [--anchor p[:f],...] [--no-core-helper] [--no-default-features] [--test-env K=V] -- cargo test [flags...] -p <pkg> [-- args...]
  ci_pkg_shard.py --core-prereqs <k>/<n>
  ci_pkg_shard.py --pkg-prereqs <pkg> (<k>/<n> | --only <test>) [--exclude t1,t2] [--anchor p[:f],...]
  ci_pkg_shard.py --waiver-prereqs
  ci_pkg_shard.py --run-waivers
  ci_pkg_shard.py --exec-only <pkg> <exe> [args...]
  ci_pkg_shard.py --prep (linux|macos)
  ci_pkg_shard.py --check-workflow <path>
  ci_pkg_shard.py --self-test
"""

import json
import os
import re
import shutil
import subprocess
import sys
import tempfile

LIB_BIN_BIAS_BYTES = 450_000
LIB_WEIGHT_OVERRIDES = {
    "cerulion_cli_engine": 1_500_000,
}

# Measured slow test binaries whose wall-clock runtime far exceeds what file
# size alone predicts (e.g., spawning cargo or multi-daemon e2e harnesses).
# Assigning a high deterministic weight isolates them onto separate shards
# under LPT while keeping the partition 100% total and disjoint.
HEAVY_TEST_WEIGHTS = {
    ("cerulion_bagd", "e2e_test"): 850_000,
    ("cerulion_bagd", "run_lifetime_e2e_test"): 670_000,
    ("cerulion_bagd", "ingress_build_e2e_test"): 450_000,
    ("cerulion_bagd", "flashback_anchor_e2e_test"): 300_000,
    ("cerulion_bagd", "flashback_trace_e2e_test"): 290_000,
    ("cerulion_bagd", "discovery_e2e_test"): 280_000,
    ("cerulion_bagd", "absorbance_verdict_e2e_test"): 220_000,
    ("cerulion_bagd", "state_ring_discovery_e2e_test"): 200_000,
    ("cerulion_bagd", "producer_labels_e2e_test"): 190_000,
    ("cerulion_bagd", "schema_resolve_e2e_test"): 170_000,
    ("cerulion_bagd", "discovery_event_e2e_test"): 150_000,
    ("cerulion_cli", "network_switch_sweep_test"): 450_000,
    ("cerulion_cli", "plain_run_resim_e2e_test"): 4_000_000,
    ("cerulion_cli", "read_identity_oracle_test"): 4_000_000,
    ("cerulion_cli", "verifier_budget_cli_e2e_test"): 250_000,
    ("cerulion_cli_engine", "node_links_as_library_test"): 4_000_000,
    ("cerulion_cli_engine", "replay_engine_test"): 4_000_000,
    ("cerulion_cli_engine", "ci_doc_pin_walk_test"): 650_000,
    ("cerulion_cli_engine", "topic_type_iox2_test"): 480_000,
    ("cerulion_cli_engine", "topic_observer_iox2_test"): 450_000,
    ("cerulion_cli_engine", "offline_credentials_e2e_test"): 350_000,
    ("cerulion_cli_engine", "ci_test_coverage_test"): 120_000,
    ("cerulion_netd", "wan_plane_iroh_test"): 2_500_000,
    ("cerulion_netd", "daemon_e2e_test"): 900_000,
    ("cerulion_netd", "automatic_serving_test"): 900_000,
    ("cerulion_netd", "catalog_events_e2e_test"): 1_500_000,
    ("cerulion_netd", "client_e2e_test"): 200_000,
    ("cerulion_netd", "egress_plane_iox2_test"): 180_000,
    ("cerulion_vizd", "vizd_e2e_test"): 2_500_000,
    ("cerulion_vizd", "recovery_order_test"): 500_000,
    ("cerulion_vizd", "live_backlog_test"): 330_000,
    ("cerulion_vizd", "source_isolation_test"): 260_000,
    ("cerulion_vizd", "live_only_history_test"): 170_000,
    ("cerulion_vizd", "wake_drain_e2e_test"): 160_000,
    ("cerulion_vizd", "catalog_events_e2e_test"): 150_000,
    ("cerulion_vizd", "poll_period_test"): 120_000,
    ("cerulion_vizd", "account_viz_loopback_test"): 110_000,
    ("rmw_cerulion", "rmw_matched_count_test"): 510_000,
    ("rmw_cerulion", "rmw_e2e_test"): 400_000,
    ("rmw_cerulion", "rmw_graph_xproc_test"): 250_000,
    ("rmw_cerulion", "rmw_flashback_xproc_test"): 230_000,
    ("rmw_cerulion", "rmw_replay_edit_xproc_test"): 180_000,
    ("rmw_cerulion", "rmw_slice_ceiling_e2e_test"): 150_000,
}

# Known slow individual test functions inside `--split-test` binaries, placed
# first in list order before `idx % n == k` so they distribute evenly across
# split shards while keeping the partition 100% total and disjoint.
SPLIT_TEST_HEAVY_NAMES = {
    ("cerulion_cli", "read_identity_oracle_test"): [
        "the_harness_workspace_builds_every_node_type",
        "every_mutant_of_the_candidate_is_caught",
    ],
    ("cerulion_netd", "wan_plane_iroh_test"): [
        "automatic_cli::automatic_paired_cli_delivers_frames_and_selected_sources_never_collide",
        "owner_pair::controller::transition::unreachable_transition_retires_every_pin_and_allows_a_second_robot",
        "authenticated_supervisor::expired_session_supervisor_delivers_from_saved_trust_and_warns_once",
        "authenticated_supervisor::paired_supervisor_delivers_remote_oracle_payload_and_releases_canonical_ingress",
    ],
}

# Smallest integration tests in cerulion_cli_engine and cerulion_cli used only
# as `cargo build --test` sentinels to activate those anchor crates'
# [dev-dependencies] in the feature graph without executing them.
CLI_ENGINE_DEV_DEP_SENTINEL = "account_identity_test"
CLI_DEV_DEP_SENTINEL = "scaffold_dir_test"
CORE_DEV_DEP_SENTINEL = "doc_inventory_discipline_test"


# A production shared library read by a test is a build prerequisite even
# when it is not a Cargo dependency or a test_node_* fixture.
LINUX_SHARD_CDYLIBS = {
    ("cerulion_cli_engine", "ros2_cmd_test"): "cerulion_heaphook",
}


def die(msg):
    print(f"ci_pkg_shard: error: {msg}", file=sys.stderr)
    sys.exit(2)


def parse_shard(spec):
    m = re.fullmatch(r"(\d+)/(\d+)", spec or "")
    if not m:
        die(f"invalid --shard {spec!r}; expected <index>/<count> (e.g. 0/2)")
    k, n = int(m.group(1)), int(m.group(2))
    if n < 1:
        die(f"shard count must be >= 1, got {n}")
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


def parse_anchor_list(spec):
    """Parse `pkg[:feat],pkg2[:feat2]` (or `-` for explicit empty) into (anchor_pkgs, anchor_features)."""
    if (spec or "").strip() == "-":
        return [], []
    items = [x.strip() for x in (spec or "").split(",") if x.strip()]
    if not items:
        die(f"empty --anchor list: {spec!r}")
    if "-" in items:
        die(f"'-' cannot be combined with other --anchor entries: {spec!r}")
    pkgs = []
    feats = []
    for item in items:
        if ":" in item:
            pkg, feat = item.split(":", 1)
            if not re.fullmatch(r"[A-Za-z0-9_-]+", pkg) or not re.fullmatch(r"[A-Za-z0-9_/-]+", feat):
                die(f"invalid --anchor entry: {item!r}")
            pkgs.append(pkg)
            feats.append(f"{pkg}/{feat}")
        else:
            if not re.fullmatch(r"[A-Za-z0-9_-]+", item):
                die(f"invalid --anchor entry: {item!r}")
            pkgs.append(item)
    return list(dict.fromkeys(pkgs)), list(dict.fromkeys(feats))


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
        if ("lib" in kinds or "rlib" in kinds or "proc-macro" in kinds) and t.get("test", True):
            has_lib = True
        if "bin" in kinds and t.get("test", True):
            has_bins = True
        if "test" in kinds:
            if sys.platform == "darwin" and (pkg, t["name"]) == ("cerulion_cli", "plain_run_resim_e2e_test"):
                # plain_run_resim_e2e_test is #![cfg(not(target_os = "macos"))] (0 tests on macOS).
                w = 0
            else:
                w = max(
                    target_source_bytes(t["src_path"]),
                    HEAVY_TEST_WEIGHTS.get((pkg, t["name"]), 0),
                )
            tests[t["name"]] = w
    return has_lib, has_bins, sorted(tests.items())


def shard_targets(has_lib, has_bins, weighted_tests, k, n, exclude=(), pkg=None, no_lib=False):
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

    carry_units = (not no_lib) and (has_lib or has_bins)
    weights = [0] * n
    if carry_units:
        weights[0] = LIB_WEIGHT_OVERRIDES.get(pkg, LIB_BIN_BIAS_BYTES)
    buckets = [[] for _ in range(n)]
    for name, w in ordered:
        if carry_units:
            best = min(range(n), key=lambda idx: (weights[idx], -idx))
        else:
            best = min(range(n), key=lambda idx: (weights[idx], idx))
        buckets[best].append(name)
        weights[best] += w

    selected = sorted(buckets[k])
    run_lib = (not no_lib) and (k == 0) and has_lib
    run_bins = (not no_lib) and (k == 0) and has_bins
    run_doc = (not no_lib) and (k == 0) and has_lib
    return run_lib, run_bins, run_doc, selected


def _qualify_features_for_multi_pkg(pkg, cargo_flags, extra_pkgs, extra_feats):
    """Append anchor `-p` packages and qualify bare `--features` to `<pkg>/<feat>`."""
    anchor_pkgs = [p for p in extra_pkgs if p != pkg]
    if not anchor_pkgs and not extra_feats:
        return list(cargo_flags)
    out = []
    merged_feats = []
    i = 0
    while i < len(cargo_flags):
        a = cargo_flags[i]
        if a in ("--features", "-F") and i + 1 < len(cargo_flags):
            for tok in re.split(r"[,\s]+", cargo_flags[i + 1].strip()):
                if not tok:
                    continue
                merged_feats.append(tok if "/" in tok else f"{pkg}/{tok}")
            i += 2
            continue
        out.append(a)
        i += 1
    for p in anchor_pkgs:
        out += ["-p", p]
    for f in extra_feats:
        if f not in merged_feats:
            merged_feats.append(f)
    if merged_feats:
        out += ["--features", ",".join(merged_feats)]
    return out


def build_commands(
    cargo_flags,
    libtest_args,
    run_lib,
    run_bins,
    run_doc,
    selected_tests,
    pkg=None,
    anchor_pkgs=(),
    anchor_feats=(),
    lib_anchor_pkgs=None,
    lib_anchor_feats=None,
    force_exec_filter=False,
):
    """Build list of (cmd, needs_exec_filter) tuples for this shard."""
    eff_flags = (
        _qualify_features_for_multi_pkg(pkg, cargo_flags, anchor_pkgs, anchor_feats)
        if pkg and (anchor_pkgs or anchor_feats)
        else list(cargo_flags)
    )
    has_extra_pkg = bool(pkg and any(p != pkg for p in anchor_pkgs))

    use_split_lib = (
        lib_anchor_pkgs is not None
        and (list(lib_anchor_pkgs) != list(anchor_pkgs) or list(lib_anchor_feats or ()) != list(anchor_feats))
    )
    if use_split_lib:
        la_pkgs = list(lib_anchor_pkgs)
        la_feats = list(lib_anchor_feats or ())
        lib_flags = (
            _qualify_features_for_multi_pkg(pkg, cargo_flags, la_pkgs, la_feats)
            if pkg and (la_pkgs or la_feats)
            else list(cargo_flags)
        )
        has_lib_extra = bool(pkg and any(p != pkg for p in la_pkgs))
    else:
        lib_flags = eff_flags
        has_lib_extra = has_extra_pkg

    cmds = []
    if use_split_lib and (run_lib or run_bins) and selected_tests:
        test_flags = []
        for name in selected_tests:
            test_flags += ["--test", name]
        cmd_t = ["cargo", "test", *eff_flags, *test_flags]
        if libtest_args:
            cmd_t += ["--", *libtest_args]
        # Always filter when anchor packages are present so a same-named test
        # target in an anchor crate (e.g. cli_args_test in netd vs vizd) never runs.
        cmds.append((cmd_t, has_extra_pkg or force_exec_filter))

        unit_flags = []
        if run_lib:
            unit_flags.append("--lib")
        if run_bins:
            unit_flags.append("--bins")
        cmd_u = ["cargo", "test", *lib_flags, *unit_flags]
        if libtest_args:
            cmd_u += ["--", *libtest_args]
        cmds.append((cmd_u, has_lib_extra or force_exec_filter))
    else:
        target_flags = []
        if run_lib:
            target_flags.append("--lib")
        if run_bins:
            target_flags.append("--bins")
        for name in selected_tests:
            target_flags += ["--test", name]
        if target_flags:
            use_flags = lib_flags if (use_split_lib and (run_lib or run_bins)) else eff_flags
            extra_here = has_lib_extra if (use_split_lib and (run_lib or run_bins)) else has_extra_pkg
            cmd = ["cargo", "test", *use_flags, *target_flags]
            if libtest_args:
                cmd += ["--", *libtest_args]
            cmds.append((cmd, extra_here or force_exec_filter))
    if run_doc and "--no-run" not in cargo_flags:
        doc_flags = [f for f in lib_flags if f != "--no-fail-fast"]
        cmds.append((["cargo", "test", *doc_flags, "--doc"], has_lib_extra or force_exec_filter))
    return cmds


def _host_triple():
    out = subprocess.check_output(["rustc", "-vV"], text=True)
    for line in out.splitlines():
        if line.startswith("host:"):
            return line.split(":", 1)[1].strip()
    die("could not read host triple from rustc -vV")


def _macos_dyld_fallback():
    if sys.platform != "darwin":
        return ""
    sysroot = subprocess.check_output(["rustc", "--print", "sysroot"], text=True).strip()
    host = _host_triple()
    tdir = os.path.abspath(os.environ.get("CARGO_TARGET_DIR", "target"))
    home = os.environ.get("HOME", "")
    existing = os.environ.get("DYLD_FALLBACK_LIBRARY_PATH", "")
    tail = existing.split(":") if existing else [os.path.join(home, "lib"), "/usr/local/lib", "/usr/lib"]
    return ":".join(
        [
            os.path.join(tdir, "debug"),
            os.path.join(tdir, "debug", "deps"),
            os.path.join(sysroot, "lib", "rustlib", host, "lib"),
            os.path.join(sysroot, "lib"),
            *tail,
        ]
    )


def run_exec_only(target_pkg, exe_argv):
    """Cargo target runner that executes binaries belonging to `target_pkg` only."""
    if not exe_argv:
        die("--exec-only requires an executable path")
    got_pkg = os.environ.get("CARGO_PKG_NAME", "")
    if got_pkg != target_pkg:
        return 0
    counter_path = os.environ.get("CI_PKG_SHARD_EXEC_COUNT", "")
    if counter_path:
        with open(counter_path, "a", encoding="utf-8") as fh:
            fh.write("1\n")
    env = dict(os.environ)
    extra_env_raw = env.get("CI_PKG_SHARD_EXEC_ENV", "")
    if extra_env_raw:
        for k, v in json.loads(extra_env_raw).items():
            env[k] = v
    dyld = env.get("CI_PKG_SHARD_DYLD_FALLBACK", "")
    if dyld and "DYLD_FALLBACK_LIBRARY_PATH" not in env:
        env["DYLD_FALLBACK_LIBRARY_PATH"] = dyld
    os.execve(exe_argv[0], exe_argv, env)


def _run_cmd_list(pkg, cmd_pairs, min_exec_when_filtered=1, test_env=None):
    self_path = os.path.abspath(__file__)
    host_env_key = None
    dyld_val = ""
    for cmd, needs_filter in cmd_pairs:
        print("+", " ".join(cmd), flush=True)
        if not needs_filter:
            rc = subprocess.run(cmd).returncode
            if rc != 0:
                return rc
            continue
        if host_env_key is None:
            host_env_key = "CARGO_TARGET_" + _host_triple().upper().replace("-", "_") + "_RUNNER"
            dyld_val = _macos_dyld_fallback()
        is_doc = "--doc" in cmd
        with tempfile.NamedTemporaryFile(prefix="ci-pkg-shard-cnt-", delete=False) as tf:
            cnt_path = tf.name
        try:
            env = dict(os.environ)
            env[host_env_key] = f"{sys.executable} -B {self_path} --exec-only {pkg}"
            env["CI_PKG_SHARD_EXEC_COUNT"] = cnt_path
            if test_env:
                env["CI_PKG_SHARD_EXEC_ENV"] = json.dumps(test_env)
            if dyld_val:
                env["CI_PKG_SHARD_DYLD_FALLBACK"] = dyld_val
            rc = subprocess.run(cmd, env=env).returncode
            if rc != 0:
                return rc
            if not is_doc:
                n_ran = len(open(cnt_path, encoding="utf-8").read().splitlines())
                if n_ran < min_exec_when_filtered:
                    die(
                        f"--exec-only {pkg} ran {n_ran} test binary(ies), expected >= {min_exec_when_filtered}"
                    )
        finally:
            try:
                os.unlink(cnt_path)
            except OSError:
                pass
    return 0


def _build_and_find_test_exe(build_cmd, target_name):
    """Run `cargo test --no-run --message-format=json-render-diagnostics` and return exe path."""
    cmd = [*build_cmd, "--message-format=json-render-diagnostics"]
    print("+", " ".join(cmd), flush=True)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True)
    exe = None
    for line in proc.stdout:
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            msg = json.loads(line)
        except ValueError:
            continue
        if msg.get("reason") == "compiler-artifact":
            tgt = msg.get("target") or {}
            if tgt.get("name") == target_name and "test" in (tgt.get("kind") or []):
                if msg.get("executable"):
                    exe = msg["executable"]
    rc = proc.wait()
    if rc != 0:
        return rc, None
    if not exe or not os.path.isfile(exe):
        die(f"did not find built test executable for {target_name!r}")
    return 0, exe


def _parse_libtest_list(text):
    """Parse `<exe> --list --format terse` stdout into sorted test names."""
    names = []
    for line in text.splitlines():
        s = line.strip()
        if s.endswith(": test"):
            names.append(s[: -len(": test")])
    return sorted(set(names))


def _order_split_test_names(pkg, test_name, all_names):
    """Order test names deterministically with known heavy tests placed first."""
    heavy = SPLIT_TEST_HEAVY_NAMES.get((pkg, test_name), ())
    present = set(all_names)
    front = [h for h in heavy if h in present]
    front_set = set(front)
    return front + [n for n in all_names if n not in front_set]


def _direct_workspace_deps(meta, roots):
    """Return `roots` plus their direct workspace dependencies (matching Cargo's `pkg/feat` rule)."""
    by_name = {p["name"]: p for p in meta.get("packages", [])}
    out = set(roots)
    for cur in roots:
        pkg_obj = by_name.get(cur)
        if not pkg_obj:
            continue
        for dep in pkg_obj.get("dependencies", []):
            dname = dep.get("name")
            if dname and dname in by_name:
                out.add(dname)
    return out


def run_split_test(test_name, spec, cargo_flags, libtest_args, pkg, anchor_pkgs=(), anchor_feats=(), test_env=None):
    """Compile `test_name` once and run deterministic slice `k/n` of its individual tests."""
    k, n = parse_shard(spec)
    meta = cargo_metadata_no_deps()
    pkg_dirs = {p["name"]: os.path.dirname(p["manifest_path"]) for p in meta.get("packages", [])}
    _, _, weighted = package_targets(pkg, meta=meta)
    known = {name for name, _ in weighted}
    if test_name not in known:
        die(f"--split-test names unknown test target {test_name!r} in {pkg}")
    eff_flags = (
        _qualify_features_for_multi_pkg(pkg, cargo_flags, anchor_pkgs, anchor_feats)
        if (anchor_pkgs or anchor_feats)
        else list(cargo_flags)
    )
    build_cmd = ["cargo", "test", *eff_flags, "--test", test_name, "--no-run"]
    rc, exe = _build_and_find_test_exe(build_cmd, test_name)
    if rc != 0:
        return rc
    env = dict(os.environ)
    env["CARGO_MANIFEST_DIR"] = pkg_dirs[pkg]
    env["CARGO_PKG_NAME"] = pkg
    dyld = _macos_dyld_fallback()
    if dyld and "DYLD_FALLBACK_LIBRARY_PATH" not in env:
        env["DYLD_FALLBACK_LIBRARY_PATH"] = dyld
    if test_env:
        env.update(test_env)
    list_out = subprocess.check_output([exe, "--list", "--format", "terse"], env=env, text=True)
    all_names = _order_split_test_names(pkg, test_name, _parse_libtest_list(list_out))
    if len(all_names) < n:
        die(f"--split-test {test_name} found only {len(all_names)} test(s), expected >= {n}")
    selected = [name for idx, name in enumerate(all_names) if idx % n == k]
    print(
        f"ci_pkg_shard: --split-test {pkg}::{test_name} {k}/{n}: running {len(selected)}/{len(all_names)} tests",
        flush=True,
    )
    run_cmd = [exe, "--exact", *selected, *libtest_args]
    return subprocess.run(run_cmd, env=env, cwd=pkg_dirs[pkg]).returncode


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


def _collect_test_sources(pkg_dir, test_names, skip_release_only=False):
    """Return list of .rs files belonging to `test_names` plus shared `tests/` support dirs."""
    paths = []
    tdir = os.path.join(pkg_dir, "tests")
    for name in test_names:
        p = os.path.join(tdir, f"{name}.rs")
        if os.path.isfile(p):
            if skip_release_only:
                try:
                    head = open(p, encoding="utf-8", errors="replace").read(65_536)
                    if re.search(r"(?m)^\s*#!\[cfg\([^]]*not\(debug_assertions\)", head):
                        continue
                except OSError:
                    pass
            paths.append(p)
        sub = os.path.join(tdir, name)
        if os.path.isdir(sub):
            for root, _, files in os.walk(sub):
                for fn in files:
                    if fn.endswith(".rs"):
                        paths.append(os.path.join(root, fn))
    if os.path.isdir(tdir) and paths:
        own_txt = _read_concat(paths)
        for entry in sorted(os.listdir(tdir)):
            if (entry == "common" or "support" in entry) and entry in own_txt:
                sdir = os.path.join(tdir, entry)
                if os.path.isdir(sdir):
                    for root, _, files in os.walk(sdir):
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


def _collect_src_quoted_fixtures(pkg_dir, fixtures):
    """Return fixture package names quoted as string literals in `pkg_dir/src/`."""
    sdir = os.path.join(pkg_dir, "src")
    if not os.path.isdir(sdir):
        return set()
    paths = []
    for root, _, files in os.walk(sdir):
        for fn in files:
            if fn.endswith(".rs"):
                paths.append(os.path.join(root, fn))
    txt = _read_concat(paths)
    return {c for c in fixtures if f'"{c}"' in txt or f"'{c}'" in txt}


def _references_cerulion_bin(txt):
    return (
        bool(re.search(r"\bCARGO_BIN_EXE_cerulion(?![A-Za-z0-9_-])", txt))
        or 'join("cerulion")' in txt
        or 'built_binary("cerulion")' in txt
        or 'with_file_name("cerulion")' in txt
        or 'format!("cerulion{}"' in txt
    )


def _references_spawned_bin(txt, bin_name):
    return (
        f"CARGO_BIN_EXE_{bin_name}" in txt
        or f'join("{bin_name}")' in txt
        or f'built_binary("{bin_name}")' in txt
        or f'with_file_name("{bin_name}")' in txt
        or f'format!("{bin_name}' in txt
    )


def detect_core_prereqs(shard_test_names, k, repo_root, meta, n=None):
    """Return packages to build for a cerulion_core shard (excluding upstream_waivers_test)."""
    fixtures, _ = _test_fixture_pkgs(meta)
    # upstream_waivers_test runs in its own dedicated parallel job
    active_tests = [t for t in shard_test_names if t != "upstream_waivers_test"]
    pkg_dir = os.path.join(repo_root, "crates", "cerulion_core")
    txt = _read_concat(_collect_test_sources(pkg_dir, active_tests, skip_release_only=True))

    needed = {c for c in fixtures if c in txt}
    # macOS 9-way runs cerulion_core --lib and --doc in a dedicated
    # test-macos-core-lib job (core 0 sets CI_TEST_SHARD_NO_LIB=1); Linux 8-way
    # (and default) runs --lib on shard 0.
    runs_lib = False if n == 9 else (k == 0)
    if runs_lib:
        needed |= _collect_src_quoted_fixtures(pkg_dir, fixtures)
    if _references_cerulion_bin(txt):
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
    pkgs = detect_core_prereqs(shard_tests, k, repo_root, meta, n=n)
    print(f"ci_pkg_shard: core-prereqs {k}/{n}: {len(pkgs)} package(s): {pkgs}", flush=True)
    if not pkgs:
        return 0
    fixture_pkgs = [p for p in pkgs if p != "cerulion_cli"]
    need_cli = "cerulion_cli" in pkgs
    if fixture_pkgs:
        # Include `-p cerulion_core --lib --test doc_inventory_discipline_test` so
        # Cargo resolves cerulion_core's [dev-dependencies] in this build:
        # 0/437 feature diffs against both the restored main cache and nextest.
        cmd = [
            "cargo",
            "build",
            "--timings",
            "--locked",
            "-p",
            "cerulion_core",
            "--lib",
            "--test",
            "doc_inventory_discipline_test",
        ]
        for p in fixture_pkgs:
            cmd += ["-p", p]
        print("+", " ".join(cmd), flush=True)
        rc = subprocess.run(cmd).returncode
        if rc != 0:
            return rc
    if need_cli:
        # Build cerulion_cli in its own invocation so its features never shift
        # cerulion_core's nextest build (0 third-party misses on main cache).
        cli_cmd = ["cargo", "build", "--timings", "--locked", "-p", "cerulion_cli", "--bin", "cerulion"]
        print("+", " ".join(cli_cmd), flush=True)
        return subprocess.run(cli_cmd).returncode
    return 0


def _shard_extra_prereq_bins(pkg, txt):
    """Return list of (crate_name, bin_name) spawned by `txt` for `pkg`."""
    bins = []
    if pkg == "cerulion_cli_engine":
        if _references_cerulion_bin(txt):
            bins.append(("cerulion_cli", "cerulion"))
        if _references_spawned_bin(txt, "cerulion-wsd"):
            bins.append(("cerulion_wsd", "cerulion-wsd"))
        if _references_spawned_bin(txt, "cerulion-remoted"):
            bins.append(("cerulion_remoted", "cerulion-remoted"))
        if _references_spawned_bin(txt, "cerulion-netd"):
            bins.append(("cerulion_netd", "cerulion-netd"))
    elif pkg == "cerulion_netd":
        if _references_cerulion_bin(txt):
            bins.append(("cerulion_cli", "cerulion"))
        if _references_spawned_bin(txt, "cerulion-remoted"):
            bins.append(("cerulion_remoted", "cerulion-remoted"))
    elif pkg == "cerulion_connectd":
        if _references_cerulion_bin(txt):
            bins.append(("cerulion_cli", "cerulion"))
    elif pkg in ("cerulion_bagd", "cerulion_vizd"):
        if _references_spawned_bin(txt, "cerulion-netd"):
            bins.append(("cerulion_netd", "cerulion-netd"))
    return bins


def _pkg_own_bin_needed(bname, sel_txt, run_bins, build_bins):
    """Return True when `pkg`'s own `[[bin]]` target `bname` must be built."""
    return (
        run_bins
        or bname in build_bins
        or f"CARGO_BIN_EXE_{bname}" in sel_txt
        or _references_spawned_bin(sel_txt, bname)
        or (bname == "cerulion" and _references_cerulion_bin(sel_txt))
    )


def _plan_pkg_prereqs(pkg, sel, run_lib, run_bins, pkg_dirs, fixtures, platform=sys.platform):
    """Return (extra_bins, shard_fixtures) required by the selected targets of `pkg`."""
    txt = _read_concat(_collect_test_sources(pkg_dirs[pkg], sel))
    needed_fixtures = {c for c in fixtures if c in txt}
    if platform == "linux":
        needed_fixtures.update(
            cdylib
            for (owner, test), cdylib in LINUX_SHARD_CDYLIBS.items()
            if owner == pkg and test in sel
        )
    if run_lib or run_bins:
        needed_fixtures |= _collect_src_quoted_fixtures(pkg_dirs[pkg], fixtures)
    return _shard_extra_prereq_bins(pkg, txt), sorted(needed_fixtures)


def _merge_sync_prereqs(pkg, sel, run_lib, run_bins, meta, anchor_pkgs, anchor_feats):
    """Append prereq packages and features so cargo test matches the prereq build's Cargo feature graph."""
    pkg_dirs = {p["name"]: os.path.dirname(p["manifest_path"]) for p in meta.get("packages", [])}
    fixtures, _ = _test_fixture_pkgs(meta)
    extra_bins, shard_fixtures = _plan_pkg_prereqs(pkg, sel, run_lib, run_bins, pkg_dirs, fixtures)
    if not extra_bins and not shard_fixtures:
        return list(anchor_pkgs), list(anchor_feats)
    merged_pkgs = list(anchor_pkgs)
    if pkg in ("cerulion_cli_engine", "cerulion_netd", "cerulion_bagd") and "cerulion_core" not in merged_pkgs:
        merged_pkgs.append("cerulion_core")
    for bp, _ in extra_bins:
        if bp != pkg and bp not in merged_pkgs:
            merged_pkgs.append(bp)
    for fx in shard_fixtures:
        if fx != pkg and fx not in merged_pkgs:
            merged_pkgs.append(fx)
    merged_feats = list(anchor_feats)
    if (
        ("cerulion_netd" in merged_pkgs or pkg == "cerulion_netd")
        and pkg in ("cerulion_netd", "cerulion_vizd", "cerulion_cli_engine")
        and "cerulion_netd/wan" not in merged_feats
    ):
        merged_feats.append("cerulion_netd/wan")
    if "cerulion_core" in merged_pkgs and "cerulion_core/test-helpers" not in merged_feats:
        merged_feats.append("cerulion_core/test-helpers")
    return merged_pkgs, merged_feats


def _build_and_collect_test_exes(build_cmd, pkg_dir, want_tests=(), want_lib=False, want_bins=False):
    """Run `build_cmd --message-format=json-render-diagnostics` and collect `pkg_dir`'s test executables."""
    cmd = [*build_cmd, "--message-format=json-render-diagnostics"]
    print("+", " ".join(cmd), flush=True)
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True)
    real_pkg_dir = os.path.realpath(pkg_dir) + os.sep
    test_exes = {}
    lib_exes = []
    bin_exes = []
    for line in proc.stdout:
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            msg = json.loads(line)
        except ValueError:
            continue
        if msg.get("reason") != "compiler-artifact" or not msg.get("executable"):
            continue
        tgt = msg.get("target") or {}
        src_path = tgt.get("src_path") or ""
        if not src_path or not os.path.realpath(src_path).startswith(real_pkg_dir):
            continue
        kinds = set(tgt.get("kind") or [])
        is_test_prof = bool((msg.get("profile") or {}).get("test"))
        exe = msg["executable"]
        if "test" in kinds:
            test_exes[tgt.get("name")] = exe
        elif is_test_prof and ("lib" in kinds or "rlib" in kinds or "proc-macro" in kinds):
            if exe not in lib_exes:
                lib_exes.append(exe)
        elif is_test_prof and "bin" in kinds:
            if exe not in bin_exes:
                bin_exes.append(exe)
    rc = proc.wait()
    if rc != 0:
        return rc, {}, [], []
    missing = [t for t in want_tests if t not in test_exes or not os.path.isfile(test_exes[t])]
    if missing:
        die(f"did not find built test executable(s) for {missing!r}")
    if want_lib and not any(os.path.isfile(e) for e in lib_exes):
        die(f"did not find built --lib test executable under {pkg_dir!r}")
    if want_bins and not any(os.path.isfile(e) for e in bin_exes):
        die(f"did not find built --bins test executable under {pkg_dir!r}")
    return 0, test_exes, lib_exes, bin_exes


def _test_exec_env(pkg, pkg_dir, test_env=None):
    env = dict(os.environ)
    env["CARGO_MANIFEST_DIR"] = pkg_dir
    env["CARGO_PKG_NAME"] = pkg
    # Mirror Cargo's runtime environment and .cargo/config.toml [env] entries
    # when executing compiled test binaries directly without a cargo wrapper.
    env["CERULION_LOGIN_GATE"] = "off"
    env.setdefault("IOX2_LOG_LEVEL", "error")
    env.setdefault("RUST_LOG", "warn")
    env.setdefault("CARGO", shutil.which("cargo") or "cargo")
    dyld = _macos_dyld_fallback()
    if dyld and "DYLD_FALLBACK_LIBRARY_PATH" not in env:
        env["DYLD_FALLBACK_LIBRARY_PATH"] = dyld
    if test_env:
        env.update(test_env)
    return env


def run_build_and_run_targets(
    pkg,
    sel,
    run_lib,
    run_bins,
    run_doc,
    cargo_flags,
    libtest_args,
    anchor_pkgs=(),
    anchor_feats=(),
    build_bins=(),
    split_spec=None,
    test_env=None,
    no_core_helper=False,
    no_default_features=False,
    units_only=False,
):
    """Build prereqs + selected targets in a unified feature graph and execute directly."""
    meta = cargo_metadata_no_deps()
    pkg_dirs = {p["name"]: os.path.dirname(p["manifest_path"]) for p in meta.get("packages", [])}
    if pkg not in pkg_dirs:
        die(f"unknown package {pkg!r}")
    fixtures, has_default = _test_fixture_pkgs(meta)
    extra_bins, shard_fixtures = _plan_pkg_prereqs(pkg, sel, run_lib, run_bins, pkg_dirs, fixtures)

    pkgs = [pkg]
    for ap in anchor_pkgs:
        if ap not in pkgs:
            pkgs.append(ap)
    for bp, _ in extra_bins:
        if bp not in pkgs:
            pkgs.append(bp)
    for fx in shard_fixtures:
        if fx not in pkgs:
            pkgs.append(fx)

    feats = []
    i = 0
    while i < len(cargo_flags):
        if cargo_flags[i] in ("--features", "-F") and i + 1 < len(cargo_flags):
            for tok in re.split(r"[,\s]+", cargo_flags[i + 1].strip()):
                if tok:
                    fq = tok if "/" in tok else f"{pkg}/{tok}"
                    if fq not in feats:
                        feats.append(fq)
            i += 2
            continue
        i += 1
    for f in anchor_feats:
        if f not in feats:
            feats.append(f)
    if no_default_features:
        for p in pkgs:
            if p != "cerulion_netd" and has_default.get(p):
                df = f"{p}/default"
                if df not in feats:
                    feats.append(df)
    elif (
        "cerulion_netd" in pkgs
        and pkg in ("cerulion_netd", "cerulion_vizd", "cerulion_cli_engine", "cerulion_cli")
        and "cerulion_netd/wan" not in feats
    ):
        feats.append("cerulion_netd/wan")
    if (
        not no_core_helper
        and (
            pkg in ("cerulion_cli_engine", "cerulion_netd", "cerulion_cli", "cerulion_bagd")
            or "cerulion_core" in pkgs
        )
        and "cerulion_core/test-helpers" not in feats
    ):
        feats.append("cerulion_core/test-helpers")

    built_bins = []
    pkg_own_test_bins = []
    sel_txt = _read_concat(_collect_test_sources(pkg_dirs[pkg], sel)) if sel else ""
    enabled_feats = set(feats)
    for f in list(enabled_feats):
        if f.startswith(f"{pkg}/"):
            enabled_feats.add(f.split("/", 1)[1])
    pkg_meta = next((p for p in meta.get("packages", []) if p.get("name") == pkg), None)
    if pkg_meta is not None:
        if not no_default_features and "default" in (pkg_meta.get("features") or {}):
            enabled_feats.add("default")
            enabled_feats.update((pkg_meta.get("features") or {}).get("default") or ())
        for t in pkg_meta.get("targets", []):
            if "bin" in set(t.get("kind", [])):
                req = t.get("required-features") or []
                if req and not all((r in enabled_feats or f"{pkg}/{r}" in enabled_feats) for r in req):
                    continue
                bname = t.get("name")
                if bname and bname not in built_bins and _pkg_own_bin_needed(bname, sel_txt, run_bins, build_bins):
                    built_bins.append(bname)
                if bname and t.get("test", True) and bname not in pkg_own_test_bins:
                    pkg_own_test_bins.append(bname)
    for _, bname in extra_bins:
        if bname not in built_bins:
            built_bins.append(bname)
    for bname in build_bins:
        if bname not in built_bins:
            built_bins.append(bname)

    base_pkg_flags = ["--timings", "--locked"]
    if no_default_features:
        base_pkg_flags.append("--no-default-features")
    for p in pkgs:
        base_pkg_flags += ["-p", p]
    if feats:
        base_pkg_flags += ["--features", ",".join(feats)]

    unit_pkgs = [
        p for p in pkgs
        if p not in shard_fixtures and not (p == "cerulion_core" and pkg != "cerulion_core" and "cerulion_core" not in anchor_pkgs)
    ]
    unit_dep_scope = _direct_workspace_deps(meta, unit_pkgs)
    unit_feats = [f for f in feats if f.split("/", 1)[0] in unit_dep_scope]
    unit_pkg_flags = ["--timings", "--locked"]
    if no_default_features:
        unit_pkg_flags.append("--no-default-features")
    for p in unit_pkgs:
        unit_pkg_flags += ["-p", p]
    if unit_feats:
        unit_pkg_flags += ["--features", ",".join(unit_feats)]

    no_fail_fast = "--no-fail-fast" in cargo_flags
    env = _test_exec_env(pkg, pkg_dirs[pkg], test_env=test_env)
    overall_rc = 0

    if (not units_only and sel) or shard_fixtures:
        build_cmd = ["cargo", "build", *base_pkg_flags]
        if not units_only:
            for bname in built_bins:
                build_cmd += ["--bin", bname]
        if shard_fixtures:
            build_cmd.append("--lib")
        for t in sel:
            build_cmd += ["--test", t]
        # When cerulion_cli_engine or cerulion_cli is in the build as a cache
        # feature anchor (or as `pkg` on a 0-integration-test shard like
        # cli_engine 0/7), add one tiny integration test target so Cargo
        # activates its [dev-dependencies] up front and matches the restored
        # cache and subsequent --lib build without duplicate recompiles.
        if (
            "cerulion_cli_engine" in pkgs
            and (pkg != "cerulion_cli_engine" or not sel)
            and CLI_ENGINE_DEV_DEP_SENTINEL not in sel
        ):
            build_cmd += ["--test", CLI_ENGINE_DEV_DEP_SENTINEL]
        elif (
            "cerulion_cli" in pkgs
            and pkg != "cerulion_cli"
            and "cerulion_cli_engine" not in pkgs
            and CLI_DEV_DEP_SENTINEL not in sel
        ):
            build_cmd += ["--test", CLI_DEV_DEP_SENTINEL]
        elif (
            "cerulion_core" in pkgs
            and pkg != "cerulion_core"
            and "cerulion_cli_engine" not in pkgs
            and "cerulion_cli" not in pkgs
            and CORE_DEV_DEP_SENTINEL not in sel
        ):
            build_cmd += ["--test", CORE_DEV_DEP_SENTINEL]
        rc, test_exes, _, _ = _build_and_collect_test_exes(
            build_cmd, pkg_dirs[pkg], want_tests=sel
        )
        if rc != 0:
            return rc
        if split_spec is not None:
            if len(sel) != 1:
                die("--split-test --build-and-run requires exactly one test target")
            tname = sel[0]
            exe = test_exes[tname]
            k, n = parse_shard(split_spec)
            list_out = subprocess.check_output([exe, "--list", "--format", "terse"], env=env, text=True)
            all_names = _order_split_test_names(pkg, tname, _parse_libtest_list(list_out))
            if len(all_names) < n:
                die(f"--split-test {tname} found only {len(all_names)} test(s), expected >= {n}")
            selected = [name for idx, name in enumerate(all_names) if idx % n == k]
            print(
                f"ci_pkg_shard: --build-and-run --split-test {pkg}::{tname} {k}/{n}: running {len(selected)}/{len(all_names)} tests",
                flush=True,
            )
            run_cmd = [exe, "--exact", *selected, *libtest_args]
            print("+", " ".join(run_cmd[:6]), ("..." if len(run_cmd) > 6 else ""), flush=True)
            rc = subprocess.run(run_cmd, env=env, cwd=pkg_dirs[pkg]).returncode
            if rc != 0:
                return rc
        else:
            for tname in sel:
                exe = test_exes[tname]
                print(f"ci_pkg_shard: --build-and-run {pkg}::{tname}: running {exe}", flush=True)
                run_cmd = [exe, *libtest_args]
                rc = subprocess.run(run_cmd, env=env, cwd=pkg_dirs[pkg]).returncode
                if rc != 0:
                    if not no_fail_fast:
                        return rc
                    overall_rc = rc

    if run_lib or run_bins:
        unit_cmd = ["cargo", "test", "--no-run", *unit_pkg_flags]
        if run_lib:
            unit_cmd.append("--lib")
        if run_bins:
            for bname in pkg_own_test_bins:
                unit_cmd += ["--bin", bname]
        # cerulion_cli is bin-only, so --lib alone does not activate its
        # [dev-dependencies]; keep the same sentinel test in unit_cmd so the
        # feature graph stays identical to the initial build.
        if (
            "cerulion_cli" in unit_pkgs
            and pkg != "cerulion_cli"
            and "cerulion_cli_engine" not in unit_pkgs
        ):
            unit_cmd += ["--test", CLI_DEV_DEP_SENTINEL]
        rc, _, lib_exes, bin_exes = _build_and_collect_test_exes(
            unit_cmd,
            pkg_dirs[pkg],
            want_lib=run_lib,
            want_bins=bool(run_bins and pkg_own_test_bins),
        )
        if rc != 0:
            return rc
        for exe in [*lib_exes, *bin_exes]:
            print(f"ci_pkg_shard: --build-and-run {pkg} unit test: running {exe}", flush=True)
            rc = subprocess.run([exe, *libtest_args], env=env, cwd=pkg_dirs[pkg]).returncode
            if rc != 0:
                if not no_fail_fast:
                    return rc
                overall_rc = rc

    if run_doc and "--no-run" not in cargo_flags:
        doc_cmd = ["cargo", "test", *unit_pkg_flags, "--doc"]
        has_extra = any(p != pkg for p in unit_pkgs)
        rc = _run_cmd_list(pkg, [(doc_cmd, has_extra or bool(test_env))], test_env=test_env)
        if rc != 0:
            return rc

    return overall_rc


def run_build_and_run_test(
    test_name,
    pkg,
    cargo_flags,
    libtest_args,
    anchor_pkgs=(),
    anchor_feats=(),
    build_bins=(),
    split_spec=None,
    test_env=None,
    no_core_helper=False,
    no_default_features=False,
):
    """Build prereq bins/fixtures and `test_name` in ONE cargo build, then execute `test_name` directly."""
    meta = cargo_metadata_no_deps()
    _, _, weighted = package_targets(pkg, meta=meta)
    known = {name for name, _ in weighted}
    if test_name not in known:
        die(f"--build-and-run names unknown test target {test_name!r} in {pkg}")
    return run_build_and_run_targets(
        pkg,
        [test_name],
        False,
        False,
        False,
        cargo_flags,
        libtest_args,
        anchor_pkgs=anchor_pkgs,
        anchor_feats=anchor_feats,
        build_bins=build_bins,
        split_spec=split_spec,
        test_env=test_env,
        no_core_helper=no_core_helper,
        no_default_features=no_default_features,
    )


def run_pkg_prereqs(pkg, spec, exclude=(), anchor_pkgs=(), anchor_feats=(), only_tests=None):
    """Build exact, feature-unified prerequisites for one shard (or --only test) of `pkg`."""
    meta = cargo_metadata_no_deps()
    pkg_dirs = {p["name"]: os.path.dirname(p["manifest_path"]) for p in meta.get("packages", [])}
    if pkg not in pkg_dirs:
        die(f"unknown package {pkg!r}")
    fixtures, has_default = _test_fixture_pkgs(meta)
    has_lib, has_bins, weighted = package_targets(pkg, meta=meta)
    if only_tests is not None:
        known = {name for name, _ in weighted}
        missing = [t for t in only_tests if t not in known]
        if missing:
            die(f"--pkg-prereqs --only names unknown test(s) in {pkg}: {', '.join(missing)}")
        run_lib = run_bins = False
        sel = list(only_tests)
        label = f"--only {','.join(sel)}"
    else:
        k, n = parse_shard(spec)
        run_lib, run_bins, _, sel = shard_targets(has_lib, has_bins, weighted, k, n, exclude=exclude, pkg=pkg)
        label = f"{k}/{n}"

    extra_bins, shard_fixtures = _plan_pkg_prereqs(pkg, sel, run_lib, run_bins, pkg_dirs, fixtures)

    cmds = []
    if pkg == "cerulion_cli":
        pkgs = ["cerulion_cli", "cerulion_netd", *shard_fixtures]
        feats = [f"{p}/default" for p in pkgs if p != "cerulion_netd" and has_default.get(p)]
        feats.append("cerulion_core/test-helpers")
        cmd = ["cargo", "build", "--timings", "--locked", "--no-default-features"]
        for p in pkgs:
            cmd += ["-p", p]
        cmd += ["--features", ",".join(feats)]
        cmds.append(cmd)
    elif pkg in ("cerulion_cli_engine", "cerulion_netd", "cerulion_bagd", "cerulion_vizd"):
        if not extra_bins and not shard_fixtures:
            print(f"ci_pkg_shard: pkg-prereqs {pkg} {label}: no external binaries or fixtures needed", flush=True)
            return 0
        pkgs = [pkg]
        if pkg in ("cerulion_cli_engine", "cerulion_netd", "cerulion_bagd") and "cerulion_core" not in pkgs:
            pkgs.append("cerulion_core")
        for ap in anchor_pkgs:
            if ap not in pkgs:
                pkgs.append(ap)
        for bp, _ in extra_bins:
            if bp not in pkgs:
                pkgs.append(bp)
        for fx in shard_fixtures:
            if fx not in pkgs:
                pkgs.append(fx)
        feats = list(anchor_feats)
        if (
            "cerulion_netd" in pkgs
            and pkg in ("cerulion_netd", "cerulion_vizd", "cerulion_cli_engine")
            and "cerulion_netd/wan" not in feats
        ):
            feats.append("cerulion_netd/wan")
        if "cerulion_core" in pkgs and "cerulion_core/test-helpers" not in feats:
            feats.append("cerulion_core/test-helpers")
        cmd = ["cargo", "build", "--timings", "--locked"]
        for p in pkgs:
            cmd += ["-p", p]
        if feats:
            cmd += ["--features", ",".join(feats)]
        built_bins = []
        if pkg == "cerulion_netd":
            built_bins.append("cerulion-netd")
        for _, bname in extra_bins:
            if bname not in built_bins:
                built_bins.append(bname)
        for bname in built_bins:
            cmd += ["--bin", bname]
        if shard_fixtures:
            cmd.append("--lib")
        if sel:
            cmd += ["--test", sel[0]]
        elif not shard_fixtures:
            cmd.append("--lib")
        cmds.append(cmd)
    else:
        die(f"--pkg-prereqs does not support package {pkg!r}")

    print(
        f"ci_pkg_shard: pkg-prereqs {pkg} {label}: tests={len(sel)} fixtures={len(shard_fixtures)} bins={len(extra_bins)} cmds={len(cmds)}",
        flush=True,
    )
    for cmd in cmds:
        print("+", " ".join(cmd), flush=True)
        rc = subprocess.run(cmd).returncode
        if rc != 0:
            return rc
    return 0


def _waiver_crates():
    inv_path = os.path.join(os.getcwd(), "crates", "cerulion_core", "tests", "upstream_waivers_test.rs")
    text = open(inv_path, encoding="utf-8").read()
    blocks = []
    for const in ("WAIVED_2034", "WAIVED_2034_BINARIES"):
        m = re.search(rf"^const {const}:.*?^\];", text, re.M | re.S)
        if m:
            blocks.append(m.group(0))
    body = "\n".join(blocks)
    by_crate = {}
    total = 0
    for crate in ("cerulion_core", "cerulion_cli_engine", "cerulion_cli"):
        names = sorted(set(re.findall(rf'"crates/{crate}/tests/([a-z0-9_]+)\.rs"', body)))
        if not names:
            die(f"derived no waived test binaries for {crate}")
        total += len(names)
        print(f"derived {len(names)} waived test binaries for {crate}", flush=True)
        by_crate[crate] = names
    if total < 10:
        die(f"derived only {total} waived test binaries across crates, expected at least 10")
    return by_crate, total


def run_waiver_prereqs(run_test=False):
    by_crate, total = _waiver_crates()
    if not run_test:
        waiver_args = []
        for crate in ("cerulion_core", "cerulion_cli_engine", "cerulion_cli"):
            waiver_args += ["-p", crate]
            for t in by_crate[crate]:
                waiver_args += ["--test", t]
        build_cmd = [
            "cargo",
            "test",
            "--timings",
            "--locked",
            *waiver_args,
            "--test",
            "upstream_waivers_test",
            "--no-run",
        ]
        print("+", " ".join(build_cmd), flush=True)
        rc = subprocess.run(build_cmd).returncode
        if rc == 0:
            print(f"built {total} waived test binaries + upstream_waivers_test for the gate", flush=True)
        return rc
    # Build all waived binaries across cerulion_core, cerulion_cli_engine, and
    # cerulion_cli plus upstream_waivers_test in ONE cargo invocation so
    # cerulion_core and third-party crates never compile twice.
    waiver_args = []
    for crate in ("cerulion_core", "cerulion_cli_engine", "cerulion_cli"):
        waiver_args += ["-p", crate]
        for t in by_crate[crate]:
            waiver_args += ["--test", t]
    build_all_cmd = [
        "cargo",
        "test",
        "--timings",
        "--locked",
        *waiver_args,
        "--test",
        "upstream_waivers_test",
        "--no-run",
    ]
    rc, exe = _build_and_find_test_exe(build_all_cmd, "upstream_waivers_test")
    if rc != 0:
        return rc
    print(f"built {total} waived test binaries + upstream_waivers_test; running {exe}", flush=True)
    core_dir = os.path.join(os.getcwd(), "crates", "cerulion_core")
    env = _test_exec_env("cerulion_core", core_dir)
    run_cmd = [exe, "--test-threads=1"]
    print("+", " ".join(run_cmd), flush=True)
    return subprocess.run(run_cmd, env=env, cwd=core_dir).returncode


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
        # Stop Spotlight indexing asynchronously so mdutil does not block runner startup.
        subprocess.Popen(
            ["sudo", "mdutil", "-a", "-i", "off"],
            stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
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
    split_groups = {}
    explicit_tests = {}
    no_lib_pkgs = {}
    units_only_pkgs = set()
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
                r"ci_pkg_shard\.py\s+--shard\s+(\d+|\$\{\{\s*matrix\.shard\s*\}\})/(\d+)((?:\s+(?:--(?:exclude|anchor|lib-anchor|test-env|build-bin)\s+[A-Za-z0-9_,:/=-]+|--sync-prereqs|--build-and-run|--no-core-helper|--no-default-features|--no-lib))*)\s+--\s+(cargo test\b[^\n]*)",
                line,
            )
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py invocation: {line.strip()}")
                continue
            raw_k, n = m.group(1), int(m.group(2))
            opts_str = m.group(3) or ""
            m_excl = re.search(r"--exclude\s+([A-Za-z0-9_,-]+)", opts_str)
            excl = tuple(sorted(set(x for x in (m_excl.group(1) if m_excl else "").split(",") if x)))
            rest = m.group(4)
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", rest)
            if not m_pkg:
                problems.append(f"L{lineno}: missing -p <pkg> in {rest}")
                continue
            pkg = m_pkg.group(1)
            if "--no-lib" in opts_str:
                no_lib_pkgs.setdefault((cur_os, pkg), []).append((cur_job, lineno))
            if raw_k.isdigit():
                ks = [int(raw_k)]
            else:
                if not cur_matrix_shards:
                    problems.append(f"L{lineno}: matrix.shard used without integer `shard: [...]` matrix in job {cur_job}")
                    continue
                ks = cur_matrix_shards
            for k in ks:
                groups.setdefault((cur_os, pkg), []).append((k, n, excl, cur_job, lineno))
        elif "ci_pkg_shard.py" in line and "--run-pkg" in line:
            m = re.search(
                r"ci_pkg_shard\.py\s+--run-pkg((?:\s+(?:--(?:anchor|lib-anchor|test-env|build-bin)\s+[A-Za-z0-9_,:/=-]+|--build-and-run|--no-core-helper|--no-default-features|--no-lib))*)\s+--\s+(cargo test\b[^\n]*)",
                line,
            )
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py --run-pkg invocation: {line.strip()}")
                continue
            opts_str = m.group(1) or ""
            rest = m.group(2)
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", rest)
            if not m_pkg:
                problems.append(f"L{lineno}: missing -p <pkg> in {rest}")
                continue
            pkg = m_pkg.group(1)
            if "--no-lib" in opts_str:
                no_lib_pkgs.setdefault((cur_os, pkg), []).append((cur_job, lineno))
        elif "ci_pkg_shard.py" in line and "--units-only" in line:
            m = re.search(
                r"ci_pkg_shard\.py\s+--units-only((?:\s+(?:--(?:anchor|test-env|build-bin)\s+[A-Za-z0-9_,:/=-]+|--build-and-run|--no-core-helper|--no-default-features))*)\s+--\s+(cargo test\b[^\n]*)",
                line,
            )
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py --units-only invocation: {line.strip()}")
                continue
            rest = m.group(2)
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", rest)
            if not m_pkg:
                problems.append(f"L{lineno}: missing -p <pkg> in {rest}")
                continue
            units_only_pkgs.add((cur_os, m_pkg.group(1)))
        elif "ci_pkg_shard.py" in line and "--split-test" in line:
            m = re.search(
                r"ci_pkg_shard\.py\s+--split-test\s+([A-Za-z0-9_-]+)\s+(\d+|\$\{\{\s*matrix\.shard\s*\}\})/(\d+)((?:\s+(?:--(?:anchor|test-env|build-bin)\s+[A-Za-z0-9_,:/=-]+|--sync-prereqs|--build-and-run|--no-core-helper|--no-default-features))*)\s+--\s+(cargo test\b[^\n]*)",
                line,
            )
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py --split-test invocation: {line.strip()}")
                continue
            tname, raw_k, n = m.group(1), m.group(2), int(m.group(3))
            rest = m.group(5)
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
                split_groups.setdefault((cur_os, pkg, tname), []).append((k, n, cur_job, lineno))
            explicit_tests.setdefault((cur_os, pkg), set()).add(tname)
        elif "ci_pkg_shard.py" in line and "--only" in line and "--pkg-prereqs" not in line:
            m = re.search(
                r"ci_pkg_shard\.py\s+--only\s+([A-Za-z0-9_,-]+)((?:\s+(?:--(?:anchor|test-env|build-bin)\s+[A-Za-z0-9_,:/=-]+|--sync-prereqs|--build-and-run|--no-core-helper|--no-default-features))*)\s+--\s+(cargo test\b[^\n]*)",
                line,
            )
            if not m:
                problems.append(f"L{lineno}: malformed ci_pkg_shard.py --only invocation: {line.strip()}")
                continue
            only_names = [x for x in m.group(1).split(",") if x]
            rest = m.group(3)
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", rest)
            if not m_pkg:
                problems.append(f"L{lineno}: missing -p <pkg> in {rest}")
                continue
            pkg = m_pkg.group(1)
            for t in only_names:
                explicit_tests.setdefault((cur_os, pkg), set()).add(t)
        elif (
            "cargo test" in line
            and "--test " in line
            and "--no-run" not in line
            and "--ignored" not in line
            and not re.match(r"^(?:-\s+run:\s*)?echo\b", line.lstrip())
        ):
            m_pkg = re.search(r"(?:-p|--package)\s+([A-Za-z0-9_-]+)", line)
            if m_pkg:
                pkg = m_pkg.group(1)
                for t in re.findall(r"--test\s+([A-Za-z0-9_-]+)", line):
                    explicit_tests.setdefault((cur_os, pkg), set()).add(t)

    for (os_bucket, pkg, tname), entries in sorted(split_groups.items()):
        counts = {n for _, n, _, _ in entries}
        if len(counts) != 1:
            problems.append(f"{os_bucket}/{pkg}::{tname}: mismatched --split-test counts {sorted(counts)}")
            continue
        n = next(iter(counts))
        seen = sorted(k for k, _, _, _ in entries)
        want = list(range(n))
        if seen != want:
            problems.append(f"{os_bucket}/{pkg}::{tname}: --split-test indices {seen} != expected {want}")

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
                f"{os_bucket}/{pkg}: excluded test(s) {missing} not run by any --only, --split-test, or --test step on {os_bucket}"
            )
    for (os_bucket, pkg), locs in sorted(no_lib_pkgs.items()):
        if (os_bucket, pkg) not in units_only_pkgs:
            problems.append(
                f"{os_bucket}/{pkg}: --no-lib used at {locs} without a matching --units-only step on {os_bucket}"
            )
    return problems, len(groups) + len(split_groups)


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

    skewed = [("giant", 2_500_000)] + [(f"small_{i}", 100_000) for i in range(10)]
    _, _, _, b0 = shard_targets(True, False, skewed, 0, 3)
    _, _, _, b1 = shard_targets(True, False, skewed, 1, 3)
    _, _, _, b2 = shard_targets(True, False, skewed, 2, 3)
    check("lpt_isolates_giant", b2, ["giant"])
    check("lpt_balances_rest", sorted(b0 + b1 + b2), sorted(n for n, _ in skewed))
    check("lpt_no_stack_on_giant", len(b2), 1)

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
            (["cargo", "test", "--timings", "-p", "cerulion_netd", "--features", "wan", "--lib", "--bins", "--test", "a_test", "--test", "c_test", "--", "--test-threads=1"], False),
            (["cargo", "test", "--timings", "-p", "cerulion_netd", "--features", "wan", "--doc"], False),
        ],
    )
    cmds_anc0 = build_commands(
        cflags, largs, True, True, False, ["a_test"], pkg="cerulion_netd", anchor_pkgs=["cerulion_cli_engine"], anchor_feats=[]
    )
    check(
        "cmds_anc0_filtered",
        cmds_anc0,
        [
            (["cargo", "test", "--timings", "-p", "cerulion_netd", "-p", "cerulion_cli_engine", "--features", "cerulion_netd/wan", "--lib", "--bins", "--test", "a_test", "--", "--test-threads=1"], True),
        ],
    )
    cmds_anc1 = build_commands(
        cflags, largs, False, False, False, ["b_test"], pkg="cerulion_netd", anchor_pkgs=["cerulion_cli_engine"], anchor_feats=[]
    )
    check(
        "cmds_anc1_filtered",
        cmds_anc1,
        [
            (["cargo", "test", "--timings", "-p", "cerulion_netd", "-p", "cerulion_cli_engine", "--features", "cerulion_netd/wan", "--test", "b_test", "--", "--test-threads=1"], True),
        ],
    )

    ap, af = parse_anchor_list("cerulion_cli_engine,cerulion_netd:wan")
    check("parse_anchor_pkgs", ap, ["cerulion_cli_engine", "cerulion_netd"])
    check("parse_anchor_feats", af, ["cerulion_netd/wan"])
    ap_empty, af_empty = parse_anchor_list("-")
    check("parse_anchor_empty", (ap_empty, af_empty), ([], []))

    good_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    strategy:
      matrix:
        shard: [0, 1]
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard ${{ matrix.shard }}/2 --exclude heavy_test --anchor bar:wan -- cargo test -p foo
  c:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --only heavy_test --anchor bar -- cargo test -p foo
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

    with tempfile.TemporaryDirectory() as td:
        sdir = os.path.join(td, "src")
        os.makedirs(sdir)
        open(os.path.join(sdir, "lib.rs"), "w").write(
            'fn test_node_fake_fn() {}\nlet _ = find("test_node_macro_param_cdylib");\n'
        )
        found = _collect_src_quoted_fixtures(
            td, {"test_node_macro_param_cdylib", "test_node_fake_fn", "test_node_other"}
        )
        check("src_quoted_fixtures", sorted(found), ["test_node_macro_param_cdylib"])

        for platform, tests, expected in (
            ("linux", ["ros2_cmd_test"], ["cerulion_heaphook"]),
            ("linux", ["other_test"], []),
            ("darwin", ["ros2_cmd_test"], []),
        ):
            _, cdylibs = _plan_pkg_prereqs(
                "cerulion_cli_engine", tests, False, False,
                {"cerulion_cli_engine": td}, set(), platform=platform,
            )
            check(f"heaphook_prereq_{platform}_{tests[0]}", cdylibs, expected)

        # Verify --exec-only skips non-matching CARGO_PKG_NAME and runs matching one
        cnt_file = os.path.join(td, "cnt")
        self_path = os.path.abspath(__file__)
        env_skip = {**os.environ, "CARGO_PKG_NAME": "other_pkg", "CI_PKG_SHARD_EXEC_COUNT": cnt_file}
        r_skip = subprocess.run([sys.executable, "-B", self_path, "--exec-only", "want_pkg", "/bin/echo", "hi"], env=env_skip, capture_output=True, text=True)
        check("exec_only_skip_rc", r_skip.returncode, 0)
        check("exec_only_skip_out", r_skip.stdout, "")
        check("exec_only_skip_cnt", os.path.exists(cnt_file), False)

        env_run = {**os.environ, "CARGO_PKG_NAME": "want_pkg", "CI_PKG_SHARD_EXEC_COUNT": cnt_file}
        r_run = subprocess.run([sys.executable, "-B", self_path, "--exec-only", "want_pkg", "/bin/echo", "ran_ok"], env=env_run, capture_output=True, text=True)
        check("exec_only_run_rc", r_run.returncode, 0)
        check("exec_only_run_out", r_run.stdout.strip(), "ran_ok")
        check("exec_only_run_cnt", open(cnt_file).read().strip(), "1")

    # Verify format!("cerulion{}" triggers cerulion_cli prereq detection while
    # CARGO_BIN_EXE_cerulion-netd does NOT falsely match cerulion_cli.
    check(
        "format_cerulion_netd_prereq",
        _shard_extra_prereq_bins("cerulion_netd", 'dir.join(format!("cerulion{}", EXE_SUFFIX))'),
        [("cerulion_cli", "cerulion")],
    )
    check(
        "netd_bin_exe_no_cli_false_positive",
        _shard_extra_prereq_bins("cerulion_netd", 'env!("CARGO_BIN_EXE_cerulion-netd")'),
        [],
    )
    check(
        "cli_engine_comment_wsd_no_false_positive",
        _shard_extra_prereq_bins("cerulion_cli_engine", '// `cerulion-wsd` is mentioned in a comment'),
        [],
    )
    check(
        "format_cerulion_cli_engine_prereq",
        _shard_extra_prereq_bins("cerulion_cli_engine", 'dir.join(format!("cerulion{}", EXE_SUFFIX))'),
        [("cerulion_cli", "cerulion")],
    )
    check(
        "cli_engine_lib_import_netd_no_false_positive",
        _shard_extra_prereq_bins("cerulion_cli_engine", "use cerulion_netd::protocol::DiscoveryState;"),
        [],
    )
    check(
        "bagd_lib_import_netd_no_false_positive",
        _shard_extra_prereq_bins("cerulion_bagd", "let _ = cerulion_netd::SOCKET_ENV;"),
        [],
    )
    check(
        "vizd_lib_import_netd_no_false_positive",
        _shard_extra_prereq_bins("cerulion_vizd", "use cerulion_netd::daemon::RunningNetd;"),
        [],
    )
    check(
        "cli_engine_spawned_netd_detected",
        _shard_extra_prereq_bins("cerulion_cli_engine", 'dir.join("cerulion-netd")'),
        [("cerulion_netd", "cerulion-netd")],
    )
    check("own_bin_skipped_on_banner_only", _pkg_own_bin_needed("cerulion-vizd", 'assert_eq!(s, "cerulion-vizd");', False, ()), False)
    check("own_bin_kept_on_cargo_bin_exe", _pkg_own_bin_needed("pass_a", 'env!("CARGO_BIN_EXE_pass_a")', False, ()), True)
    check("own_bin_kept_on_spawn", _pkg_own_bin_needed("cerulion-vizd", 'dir.join("cerulion-vizd")', False, ()), True)
    check("own_bin_kept_on_run_bins", _pkg_own_bin_needed("cerulion-vizd", "", True, ()), True)
    check("own_bin_kept_on_explicit_build_bin", _pkg_own_bin_needed("cerulion-vizd", "", False, ("cerulion-vizd",)), True)
    with tempfile.TemporaryDirectory() as td2:
        tdir = os.path.join(td2, "tests")
        os.makedirs(tdir)
        open(os.path.join(tdir, "rel_only.rs"), "w").write("#![cfg(not(debug_assertions))]\nfn main() {}\n")
        open(os.path.join(tdir, "rel_long_doc.rs"), "w").write(
            ("//! doc line\n" * 1600) + '#![cfg(all(not(debug_assertions), not(target_os = "android")))]\nfn main() {}\n'
        )
        open(os.path.join(tdir, "dbg_ok.rs"), "w").write("fn main() {}\n")
        got_all = _collect_test_sources(td2, ["rel_only", "rel_long_doc", "dbg_ok"], skip_release_only=False)
        got_dbg = _collect_test_sources(td2, ["rel_only", "rel_long_doc", "dbg_ok"], skip_release_only=True)
        check("collect_skip_release_all", len(got_all), 3)
        check("collect_skip_release_dbg", [os.path.basename(p) for p in got_dbg], ["dbg_ok.rs"])
    norun_wf = """jobs:
  a:
    runs-on: ubuntu-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 0/2 --exclude heavy_test --sync-prereqs -- cargo test -p foo
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard 1/2 --exclude heavy_test --sync-prereqs -- cargo test -p foo
      - run: cargo test -p foo --test heavy_test --no-run
      - run: echo cargo test -p foo --test heavy_test
"""
    nr_probs, _ = check_workflow_text(norun_wf)
    check("norun_does_not_cover_exclude", len(nr_probs), 1)
    check(
        "parse_libtest_list",
        _parse_libtest_list("b: test\na: test\nc: benchmark\na: test\n"),
        ["a", "b"],
    )
    # Verify --split-test workflow checking (valid + incomplete)
    split_good = """jobs:
  a:
    runs-on: ubuntu-latest
    strategy:
      matrix:
        shard: [0, 1]
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard ${{ matrix.shard }}/2 --exclude big_e2e -- cargo test -p foo
  b:
    runs-on: ubuntu-latest
    strategy:
      matrix:
        shard: [0, 1]
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --split-test big_e2e ${{ matrix.shard }}/2 --anchor bar:wan -- cargo test -p foo -- --test-threads=1
"""
    sp, sng = check_workflow_text(split_good)
    check("split_good_probs", sp, [])
    check("split_good_groups", sng, 2)
    split_bad = split_good.replace("shard: [0, 1]\n    steps:\n      - run: python3 -B tools/scripts/ci_pkg_shard.py --split-test", "shard: [0]\n    steps:\n      - run: python3 -B tools/scripts/ci_pkg_shard.py --split-test")
    spb, _ = check_workflow_text(split_bad)
    check("split_bad_detected", len(spb), 1)
    # Verify --lib-anchor separates --lib from --test
    cmds_split_lib = build_commands(
        cflags, largs, True, False, True, ["a_test"],
        pkg="cerulion_netd",
        anchor_pkgs=["cerulion_cli_engine", "cerulion_bag"],
        anchor_feats=[],
        lib_anchor_pkgs=["cerulion_bag"],
        lib_anchor_feats=[],
    )
    check("cmds_split_lib_count", len(cmds_split_lib), 3)
    check("cmds_split_lib_test_no_lib", "--lib" not in cmds_split_lib[0][0] and "-p" in cmds_split_lib[0][0], True)
    check("cmds_split_lib_unit_no_eng", "cerulion_cli_engine" not in cmds_split_lib[1][0] and "--lib" in cmds_split_lib[1][0], True)
    check(
        "connectd_cerulion_prereq",
        _shard_extra_prereq_bins("cerulion_connectd", 'dir.join("cerulion")'),
        [("cerulion_cli", "cerulion")],
    )
    prev_gate = os.environ.get("CERULION_LOGIN_GATE")
    os.environ["CERULION_LOGIN_GATE"] = "on"
    try:
        exec_env = _test_exec_env("cerulion_netd", "/tmp/pkg")
    finally:
        if prev_gate is None:
            os.environ.pop("CERULION_LOGIN_GATE", None)
        else:
            os.environ["CERULION_LOGIN_GATE"] = prev_gate
    check("exec_env_login_gate_forced", exec_env.get("CERULION_LOGIN_GATE"), "off")
    check("exec_env_iox2_log", exec_env.get("IOX2_LOG_LEVEL") is not None, True)
    check("exec_env_rust_log", exec_env.get("RUST_LOG") is not None, True)
    check("exec_env_cargo", bool(exec_env.get("CARGO")), True)

    rl_nl, rb_nl, rd_nl, sel_nl0 = shard_targets(True, True, sample_tests, 0, 2, no_lib=True)
    _, _, _, sel_nl1 = shard_targets(True, True, sample_tests, 1, 2, no_lib=True)
    check("no_lib_flags", (rl_nl, rb_nl, rd_nl), (False, False, False))
    check("no_lib_partition", sorted(sel_nl0 + sel_nl1), expected_names)

    bad_nolib_wf = """jobs:
  a:
    runs-on: macos-latest
    strategy:
      matrix:
        shard: [0, 1]
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --shard ${{ matrix.shard }}/2 --no-lib --build-and-run -- cargo test -p foo
"""
    probs, _ = check_workflow_text(bad_nolib_wf)
    check("bad_nolib_detected", len(probs), 1)

    good_nolib_wf = bad_nolib_wf + """  b:
    runs-on: macos-latest
    steps:
      - run: python3 -B tools/scripts/ci_pkg_shard.py --units-only --no-core-helper -- cargo test -p foo
"""
    probs, _ = check_workflow_text(good_nolib_wf)
    check("good_nolib_ok", probs, [])

    pm_meta = {
        "packages": [
            {
                "name": "fake_macros",
                "targets": [
                    {"name": "fake_macros", "kind": ["proc-macro"], "test": True, "src_path": "/tmp/fake.rs"},
                ],
            }
        ]
    }
    pm_lib, pm_bins, pm_tests = package_targets("fake_macros", meta=pm_meta)
    check("proc_macro_has_lib", (pm_lib, pm_bins, pm_tests), (True, False, []))

    check("vizd_not_overridden", "cerulion_vizd" in LIB_WEIGHT_OVERRIDES, False)
    vizd_sample = [(f"t{i}", 80_000 + i * 5_000) for i in range(17)]
    _, _, _, v0 = shard_targets(True, True, vizd_sample, 0, 4, pkg="cerulion_vizd")
    v_all = list(v0)
    for k in range(1, 4):
        _, _, _, vk = shard_targets(True, True, vizd_sample, k, 4, pkg="cerulion_vizd")
        v_all.extend(vk)
    check("vizd_shard0_has_tests", len(v0) > 0, True)
    check("vizd_4way_partition", sorted(v_all), sorted(n for n, _ in vizd_sample))

    oracle_sample = sorted([
        "a_divergence_names_the_first_differing_read",
        "every_mutant_of_the_candidate_is_caught",
        "identical_logs_judge_equal_with_every_read_compared",
        "the_harness_workspace_builds_every_node_type",
        "the_tail_allowance_holds_at_its_boundary",
    ])
    ordered = _order_split_test_names("cerulion_cli", "read_identity_oracle_test", oracle_sample)
    check("oracle_order_is_permutation", sorted(ordered), oracle_sample)
    s0 = [name for idx, name in enumerate(ordered) if idx % 2 == 0]
    s1 = [name for idx, name in enumerate(ordered) if idx % 2 == 1]
    check("oracle_heavy_split_distinct", (
        "the_harness_workspace_builds_every_node_type" in s0
        and "every_mutant_of_the_candidate_is_caught" in s1
    ), True)
    check("oracle_split_disjoint_total", sorted(s0 + s1), oracle_sample)

    dep_meta = {
        "packages": [
            {"name": "a", "dependencies": [{"name": "b"}]},
            {"name": "b", "dependencies": [{"name": "c"}]},
            {"name": "c", "dependencies": []},
            {"name": "d", "dependencies": []},
        ]
    }
    check("direct_deps", sorted(_direct_workspace_deps(dep_meta, ["a"])), ["a", "b"])

    with tempfile.TemporaryDirectory() as td:
        tdir = os.path.join(td, "tests")
        os.makedirs(os.path.join(tdir, "common"))
        with open(os.path.join(tdir, "common", "mod.rs"), "w", encoding="utf-8") as fh:
            fh.write('const X: &str = "cerulion-netd";\n')
        with open(os.path.join(tdir, "solo_test.rs"), "w", encoding="utf-8") as fh:
            fh.write("#[test] fn ok() {}\n")
        with open(os.path.join(tdir, "uses_common_test.rs"), "w", encoding="utf-8") as fh:
            fh.write("mod common;\n#[test] fn ok() {}\n")
        solo_paths = _collect_test_sources(td, ["solo_test"])
        check("collect_skips_unreferenced_common", any("common" in p for p in solo_paths), False)
        shared_paths = _collect_test_sources(td, ["uses_common_test"])
        check("collect_keeps_referenced_common", any("common" in p for p in shared_paths), True)

    if fails:
        for f in fails:
            print(f"FAIL: {f}", file=sys.stderr)
        sys.exit(1)
    print("ci_pkg_shard --self-test: OK")


def _parse_test_env(spec):
    out = {}
    for item in (spec or "").split(","):
        item = item.strip()
        if not item:
            continue
        if "=" not in item:
            die(f"invalid --test-env {item!r}; expected KEY=VAL")
        k, v = item.split("=", 1)
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", k):
            die(f"invalid --test-env key {k!r}")
        out[k] = v
    return out


def _parse_common_opts(
    argv,
    start_idx,
    allow_exclude=False,
    allow_lib_anchor=False,
    allow_sync_prereqs=False,
    allow_build_and_run=False,
    allow_no_lib=False,
):
    exclude = []
    anchor_pkgs, anchor_feats = [], []
    lib_anchor_pkgs, lib_anchor_feats = None, None
    test_env = {}
    sync_prereqs = False
    build_and_run = False
    build_bins = []
    no_core_helper = False
    no_default_features = False
    no_lib = False
    idx = start_idx
    while idx < len(argv) and argv[idx] != "--":
        flag = argv[idx]
        if allow_exclude and flag == "--exclude" and idx + 1 < len(argv):
            exclude = parse_name_list(argv[idx + 1])
            idx += 2
        elif flag == "--anchor" and idx + 1 < len(argv):
            anchor_pkgs, anchor_feats = parse_anchor_list(argv[idx + 1])
            idx += 2
        elif allow_lib_anchor and flag == "--lib-anchor" and idx + 1 < len(argv):
            lib_anchor_pkgs, lib_anchor_feats = parse_anchor_list(argv[idx + 1])
            idx += 2
        elif allow_sync_prereqs and flag == "--sync-prereqs":
            sync_prereqs = True
            idx += 1
        elif allow_build_and_run and flag == "--build-and-run":
            build_and_run = True
            idx += 1
        elif allow_build_and_run and flag == "--build-bin" and idx + 1 < len(argv):
            build_bins.extend(parse_name_list(argv[idx + 1]))
            idx += 2
        elif allow_build_and_run and flag == "--no-core-helper":
            no_core_helper = True
            idx += 1
        elif allow_build_and_run and flag == "--no-default-features":
            no_default_features = True
            idx += 1
        elif allow_no_lib and flag == "--no-lib":
            no_lib = True
            idx += 1
        elif flag == "--test-env" and idx + 1 < len(argv):
            test_env.update(_parse_test_env(argv[idx + 1]))
            idx += 2
        else:
            die(f"unexpected argument {flag!r} before `--`")
    return (
        idx,
        exclude,
        anchor_pkgs,
        anchor_feats,
        lib_anchor_pkgs,
        lib_anchor_feats,
        test_env,
        sync_prereqs,
        build_and_run,
        build_bins,
        no_core_helper,
        no_default_features,
        no_lib,
    )


def main(argv):
    if argv == ["--self-test"]:
        self_test()
        return 0
    if len(argv) >= 3 and argv[0] == "--exec-only":
        return run_exec_only(argv[1], argv[2:])
    if len(argv) == 2 and argv[0] == "--check-workflow":
        text = open(argv[1]).read()
        problems, ngrps = check_workflow_text(text)
        if problems:
            for p in problems:
                print(f"::error::{p}", file=sys.stderr)
            return 1
        print(f"ci_pkg_shard --check-workflow: {ngrps} sharded package/test group(s), 0 complaint(s)")
        return 0
    if len(argv) == 2 and argv[0] == "--core-prereqs":
        return run_core_prereqs(argv[1])
    if len(argv) >= 3 and argv[0] == "--pkg-prereqs":
        pkg = argv[1]
        spec = None
        only_tests = None
        idx = 2
        if idx + 1 < len(argv) and argv[idx] == "--only":
            only_tests = parse_name_list(argv[idx + 1])
            idx += 2
        else:
            spec = argv[idx]
            idx += 1
        exclude = []
        anchor_pkgs, anchor_feats = [], []
        while idx < len(argv):
            if argv[idx] == "--exclude" and idx + 1 < len(argv):
                exclude = parse_name_list(argv[idx + 1])
                idx += 2
            elif argv[idx] == "--anchor" and idx + 1 < len(argv):
                anchor_pkgs, anchor_feats = parse_anchor_list(argv[idx + 1])
                idx += 2
            else:
                die(f"unexpected argument {argv[idx]!r} in --pkg-prereqs")
        return run_pkg_prereqs(
            pkg, spec, exclude=exclude, anchor_pkgs=anchor_pkgs, anchor_feats=anchor_feats, only_tests=only_tests
        )
    if argv == ["--waiver-prereqs"]:
        return run_waiver_prereqs(run_test=False)
    if argv == ["--run-waivers"]:
        return run_waiver_prereqs(run_test=True)
    if len(argv) == 2 and argv[0] == "--prep" and argv[1] in ("linux", "macos"):
        return run_prep(argv[1])
    if len(argv) >= 4 and argv[0] == "--units-only":
        idx, _, anchor_pkgs, anchor_feats, _, _, test_env, _, _, build_bins, no_core_helper, no_default_features, _ = _parse_common_opts(
            argv, 1, allow_build_and_run=True
        )
        if idx >= len(argv) or argv[idx] != "--":
            die("expected `-- cargo test ...` after --units-only options")
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[idx + 1 :])
        has_lib, has_bins, _ = package_targets(pkg)
        print(f"ci_pkg_shard: --units-only {pkg} (lib={has_lib} bins={has_bins} doc={has_lib} anchors={anchor_pkgs})", flush=True)
        return run_build_and_run_targets(
            pkg,
            [],
            has_lib,
            has_bins,
            has_lib,
            cargo_flags,
            libtest_args,
            anchor_pkgs=anchor_pkgs,
            anchor_feats=anchor_feats,
            build_bins=build_bins,
            test_env=test_env,
            no_core_helper=no_core_helper,
            no_default_features=no_default_features,
            units_only=True,
        )
    if len(argv) >= 4 and argv[0] == "--run-pkg":
        idx, _, anchor_pkgs, anchor_feats, lib_anchor_pkgs, lib_anchor_feats, test_env, _, build_and_run, build_bins, no_core_helper, no_default_features, no_lib = _parse_common_opts(
            argv, 1, allow_exclude=False, allow_lib_anchor=True, allow_build_and_run=True, allow_no_lib=True
        )
        if idx >= len(argv) or argv[idx] != "--":
            die("expected `-- cargo test ...` after --run-pkg options")
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[idx + 1 :])
        has_lib, has_bins, weighted = package_targets(pkg)
        rl = False if no_lib else has_lib
        rb = False if no_lib else has_bins
        rd = False if no_lib else has_lib
        all_tests = [name for name, _ in weighted]
        if build_and_run:
            print(f"ci_pkg_shard: --run-pkg --build-and-run {pkg} (lib={rl} bins={rb} doc={rd} tests={len(all_tests)} anchors={anchor_pkgs})", flush=True)
            return run_build_and_run_targets(
                pkg,
                all_tests,
                rl,
                rb,
                rd,
                cargo_flags,
                libtest_args,
                anchor_pkgs=anchor_pkgs,
                anchor_feats=anchor_feats,
                build_bins=build_bins,
                test_env=test_env,
                no_core_helper=no_core_helper,
                no_default_features=no_default_features,
            )
        cmds = build_commands(
            cargo_flags,
            libtest_args,
            rl,
            rb,
            rd,
            all_tests,
            pkg=pkg,
            anchor_pkgs=anchor_pkgs,
            anchor_feats=anchor_feats,
            lib_anchor_pkgs=lib_anchor_pkgs,
            lib_anchor_feats=lib_anchor_feats,
            force_exec_filter=bool(test_env),
        )
        print(f"ci_pkg_shard: --run-pkg {pkg} (lib={rl} bins={rb} doc={rd} tests={len(all_tests)} anchors={anchor_pkgs})", flush=True)
        return _run_cmd_list(pkg, cmds, test_env=test_env)
    if len(argv) >= 4 and argv[0] == "--run-tests-only":
        idx, _, anchor_pkgs, anchor_feats, _, _, test_env, _, build_and_run, build_bins, no_core_helper, no_default_features, _ = _parse_common_opts(
            argv, 1, allow_build_and_run=True
        )
        if idx >= len(argv) or argv[idx] != "--":
            die("expected `-- cargo test ...` after --run-tests-only options")
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[idx + 1 :])
        meta = cargo_metadata_no_deps()
        pkg_dirs = {p["name"]: os.path.dirname(p["manifest_path"]) for p in meta.get("packages", [])}
        has_lib, has_bins, weighted = package_targets(pkg, meta=meta)
        all_tests = [name for name, _ in weighted]
        if not all_tests:
            die(f"--run-tests-only found no integration tests in {pkg}")
        if has_bins:
            die(f"--run-tests-only cannot skip binary targets in {pkg}")
        if has_lib:
            sdir = os.path.join(pkg_dirs[pkg], "src")
            src_paths = []
            if os.path.isdir(sdir):
                for root, _, files in os.walk(sdir):
                    for fn in files:
                        if fn.endswith(".rs"):
                            src_paths.append(os.path.join(root, fn))
            src_txt = _read_concat(src_paths)
            if re.search(r"#\[(?:[\w:]+::)?test\b|\bmod\s+tests\b", src_txt):
                die(f"--run-tests-only refuses to skip unit tests present in {pkg}/src/")
        if build_and_run:
            print(f"ci_pkg_shard: --run-tests-only --build-and-run {pkg} (tests={len(all_tests)} anchors={anchor_pkgs})", flush=True)
            return run_build_and_run_targets(
                pkg,
                all_tests,
                False,
                False,
                False,
                cargo_flags,
                libtest_args,
                anchor_pkgs=anchor_pkgs,
                anchor_feats=anchor_feats,
                build_bins=build_bins,
                test_env=test_env,
                no_core_helper=no_core_helper,
                no_default_features=no_default_features,
            )
        cmds = build_commands(
            cargo_flags,
            libtest_args,
            False,
            False,
            False,
            all_tests,
            pkg=pkg,
            anchor_pkgs=anchor_pkgs,
            anchor_feats=anchor_feats,
            force_exec_filter=bool(test_env),
        )
        print(f"ci_pkg_shard: --run-tests-only {pkg} (tests={len(all_tests)} anchors={anchor_pkgs})", flush=True)
        return _run_cmd_list(pkg, cmds, test_env=test_env)
    if len(argv) >= 5 and argv[0] == "--split-test":
        test_name, spec = argv[1], argv[2]
        idx, _, anchor_pkgs, anchor_feats, _, _, test_env, sync_prereqs, build_and_run, build_bins, no_core_helper, no_default_features, _ = _parse_common_opts(
            argv, 3, allow_sync_prereqs=True, allow_build_and_run=True
        )
        if idx >= len(argv) or argv[idx] != "--":
            die("expected `-- cargo test ...` after --split-test options")
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[idx + 1 :])
        if build_and_run:
            return run_build_and_run_test(
                test_name,
                pkg,
                cargo_flags,
                libtest_args,
                anchor_pkgs=anchor_pkgs,
                anchor_feats=anchor_feats,
                build_bins=build_bins,
                split_spec=spec,
                test_env=test_env,
                no_core_helper=no_core_helper,
                no_default_features=no_default_features,
            )
        if sync_prereqs:
            meta = cargo_metadata_no_deps()
            anchor_pkgs, anchor_feats = _merge_sync_prereqs(
                pkg, [test_name], False, False, meta, anchor_pkgs, anchor_feats
            )
        return run_split_test(
            test_name, spec, cargo_flags, libtest_args, pkg,
            anchor_pkgs=anchor_pkgs, anchor_feats=anchor_feats, test_env=test_env,
        )
    if len(argv) >= 4 and argv[0] == "--only":
        only_names = parse_name_list(argv[1])
        idx, _, anchor_pkgs, anchor_feats, _, _, test_env, sync_prereqs, build_and_run, build_bins, no_core_helper, no_default_features, _ = _parse_common_opts(
            argv, 2, allow_sync_prereqs=True, allow_build_and_run=True
        )
        if idx >= len(argv) or argv[idx] != "--":
            die("expected `-- cargo test ...` after --only options")
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[idx + 1 :])
        if build_and_run:
            if len(only_names) != 1:
                die("--only --build-and-run accepts exactly one test target")
            return run_build_and_run_test(
                only_names[0],
                pkg,
                cargo_flags,
                libtest_args,
                anchor_pkgs=anchor_pkgs,
                anchor_feats=anchor_feats,
                build_bins=build_bins,
                split_spec=None,
                test_env=test_env,
                no_core_helper=no_core_helper,
                no_default_features=no_default_features,
            )
        meta = cargo_metadata_no_deps()
        _, _, weighted = package_targets(pkg, meta=meta)
        known = {name for name, _ in weighted}
        missing = [t for t in only_names if t not in known]
        if missing:
            die(f"--only names unknown test target(s) in {pkg}: {', '.join(missing)}")
        if sync_prereqs:
            anchor_pkgs, anchor_feats = _merge_sync_prereqs(
                pkg, only_names, False, False, meta, anchor_pkgs, anchor_feats
            )
        cmds = build_commands(
            cargo_flags,
            libtest_args,
            False,
            False,
            False,
            only_names,
            pkg=pkg,
            anchor_pkgs=anchor_pkgs,
            anchor_feats=anchor_feats,
            force_exec_filter=bool(test_env),
        )
        print(f"ci_pkg_shard: {pkg} --only {','.join(only_names)} anchors={anchor_pkgs}", flush=True)
        return _run_cmd_list(pkg, cmds, test_env=test_env)
    if len(argv) >= 4 and argv[0] == "--shard":
        k, n = parse_shard(argv[1])
        idx, exclude, anchor_pkgs, anchor_feats, lib_anchor_pkgs, lib_anchor_feats, test_env, sync_prereqs, build_and_run, build_bins, no_core_helper, no_default_features, no_lib = _parse_common_opts(
            argv, 2, allow_exclude=True, allow_lib_anchor=True, allow_sync_prereqs=True, allow_build_and_run=True, allow_no_lib=True
        )
        if idx >= len(argv) or argv[idx] != "--":
            die("expected `-- cargo test ...` after --shard options")
        pkg, cargo_flags, libtest_args = split_cargo_cmd(argv[idx + 1 :])
        meta = cargo_metadata_no_deps()
        has_lib, has_bins, weighted = package_targets(pkg, meta=meta)
        rl, rb, rd, sel = shard_targets(has_lib, has_bins, weighted, k, n, exclude=exclude, pkg=pkg, no_lib=no_lib)
        if build_and_run:
            print(
                f"ci_pkg_shard: --build-and-run {pkg} shard {k}/{n}: lib={rl} bins={rb} doc={rd} tests={len(sel)}/{len(weighted) - len(exclude)} (excluded={len(exclude)} anchors={anchor_pkgs})",
                flush=True,
            )
            if not (rl or rb or rd or sel):
                print(f"ci_pkg_shard: {pkg} shard {k}/{n}: no targets in this shard", flush=True)
                return 0
            return run_build_and_run_targets(
                pkg,
                sel,
                rl,
                rb,
                rd,
                cargo_flags,
                libtest_args,
                anchor_pkgs=anchor_pkgs,
                anchor_feats=anchor_feats,
                build_bins=build_bins,
                test_env=test_env,
                no_core_helper=no_core_helper,
                no_default_features=no_default_features,
            )
        if sync_prereqs:
            anchor_pkgs, anchor_feats = _merge_sync_prereqs(
                pkg, sel, rl, rb, meta, anchor_pkgs, anchor_feats
            )
        cmds = build_commands(
            cargo_flags,
            libtest_args,
            rl,
            rb,
            rd,
            sel,
            pkg=pkg,
            anchor_pkgs=anchor_pkgs,
            anchor_feats=anchor_feats,
            lib_anchor_pkgs=lib_anchor_pkgs,
            lib_anchor_feats=lib_anchor_feats,
            force_exec_filter=bool(test_env),
        )
        print(
            f"ci_pkg_shard: {pkg} shard {k}/{n}: lib={rl} bins={rb} doc={rd} tests={len(sel)}/{len(weighted) - len(exclude)} (excluded={len(exclude)} anchors={anchor_pkgs})",
            flush=True,
        )
        if not cmds:
            print(f"ci_pkg_shard: {pkg} shard {k}/{n}: no targets in this shard", flush=True)
            return 0
        return _run_cmd_list(pkg, cmds, test_env=test_env)
    die("usage: ci_pkg_shard.py (--self-test | --check-workflow <file> | --core-prereqs <k>/<n> | --pkg-prereqs <pkg> (<k>/<n>|--only <t>) [...] | --waiver-prereqs | --run-waivers | --prep linux|macos | --units-only [...] -- cargo test ... | --run-pkg [...] -- cargo test ... | --run-tests-only [...] -- cargo test ... | --split-test <t> <k>/<n> [...] -- cargo test ... | --only <t1,t2> [...] -- cargo test ... | --shard <k>/<n> [...] -- cargo test ...)")


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
