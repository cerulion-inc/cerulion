#!/usr/bin/env python3

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
from unittest.mock import patch

from check_debt_ratchet import CannotRun, git, resolve_base
from policy_toml import PolicyReader, tomllib

ROOT = Path(__file__).resolve().parents[2]
PIN = Path("tools/ci/rust_stable.txt")
MSRV = (1, 95, 0)
STATUSES = {0: "pass", 1: "fail", 2: "inconclusive"}
RUST_CHECKS = ("cargo_fmt", "clippy_default", "clippy_extra", "clippy_bans", "rustdoc", "arch_contracts")
PYTHON_TOOLS = ("ruff", "pyright")
ARCH = (
    ("cerulion_cli_engine", "workspace_lints_manifest_test"),
    ("cerulion_cli_engine", "library_print_ban_test"),
    ("cerulion_cli_engine", "dependency_door_test"),
    ("cerulion_cli_engine", "ci_test_coverage_test"),
    ("cerulion_hygiene", "dependency_rules_test"),
    ("cerulion_hygiene", "user_api_doc_test"),
    ("cerulion_node_abi", "frozen_layout"),
    ("cerulion_rcp", "frame_oracle_test"),
)


@dataclass(frozen=True)
class Check:
    name: str
    commands: tuple
    requires: tuple = ()
    inconclusive: tuple = ()
    overrides: tuple = ()


def gate(name, *command, requires=(), inconclusive=(), overrides=()):
    return Check(name, (command,), requires, inconclusive, overrides)


def python_gate(name, script, *args, inconclusive=(), requires=()):
    return gate(name, sys.executable, "-B", f"tools/scripts/{script}", *args,
                inconclusive=inconclusive, requires=requires)


def first_error(codes):
    return 1 if 1 in codes else 2 if 2 in codes else 0


def result(check, start, code, raw, summary):
    return {
        "name": check.name, "status": STATUSES[code], "exit_code": code,
        "raw_exit_code": raw, "duration_sec": round(time.monotonic() - start, 3),
        "command": " && ".join(shlex.join(command) for command in check.commands),
        "summary": summary,
    }


def exec_check(check, root, env, absent_dependencies=(), preparation_errors=None):
    start = time.monotonic()
    preparation_errors = preparation_errors or {}
    if check.name in preparation_errors:
        return result(check, start, 2, None, preparation_errors[check.name]), ""
    required = dict.fromkeys([*check.requires, *(command[0] for command in check.commands)])
    def executable(tool):
        return shutil.which(str(root / tool) if "/" in tool else tool,
                            path=env.get("PATH", os.defpath))

    missing = [tool for tool in required if tool in absent_dependencies or not executable(tool)]
    if missing:
        return result(check, start, 2, None, f"Missing required executable(s): {', '.join(missing)}"), ""
    normalized, raw_codes, logs = [], [], []
    for command in check.commands:
        try:
            run = subprocess.run(command, cwd=root, capture_output=True, text=True, errors="replace",
                                 env={**env, **dict(check.overrides)})
            raw = run.returncode
            code = 0 if raw == 0 else 2 if raw in check.inconclusive else 1
            logs.append(run.stderr + run.stdout)
        except FileNotFoundError as exc:
            logs.append(f"Missing required executable: {exc}")
            raw, code = None, 2
        except OSError as exc:
            logs.append(f"Could not execute {command[0]}: {exc}")
            raw, code = None, 1
        raw_codes.append(raw)
        normalized.append(code)
        if len(check.commands) > 1:
            logs[-1] = f"$ {shlex.join(command)} (exit {raw})\n{logs[-1]}"
    code = first_error(normalized)
    index = normalized.index(code)
    raw = raw_codes[index]
    lines = [line.strip() for line in logs[index].splitlines() if line.strip()]
    salient = [line for line in lines if re.match(r"(error\b|fatal\b|cannot\b|missing\b)", line, re.I)]
    summary = (salient[0] if salient and code else lines[-1]) if lines else f"Exit {raw}"
    if code == 0 and len(check.commands) > 1:
        summary = f"All {len(check.commands)} contract tests passed"
    return result(check, start, code, raw, summary[:480]), "\n".join(logs).rstrip()


def shellcheck_files(root):
    start = time.monotonic()
    check = gate("shellcheck", "shellcheck", "-x", "-P", "SCRIPTDIR")
    scopes = ("tools/scripts", "tools/hooks", "tools/ci")
    found = set()
    for scope in scopes:
        for path in (root / scope).rglob("*"):
            if not path.is_symlink() and path.is_file() and (scope == "tools/hooks" or path.suffix == ".sh"):
                found.add(path.relative_to(root).as_posix())
    globs = ("tools/scripts/*.sh", "tools/hooks/*", "tools/ci/*.sh")
    tracked = git(root, "ls-files", "-z", "--", *globs)
    expected = {path for path in os.fsdecode(tracked).split("\0") if path
                and (root / path).is_file() and not (root / path).is_symlink()}
    wrapper = "tools/scripts/verdict.sh"
    if wrapper in found and git(root, "ls-files", "--others", "--exclude-standard", "--", wrapper):
        expected.add(wrapper)
    if not found or found != expected:
        summary = (f"shellcheck file set mismatch: found {len(found)}, Git expects {len(expected)}; "
                   f"extra={sorted(found - expected)}, missing={sorted(expected - found)}")
        return result(check, start, 1, None, summary), ""
    nonexecutables = sorted(path for path in found if path.startswith("tools/scripts/")
                            and Path(path).parent != Path("tools/scripts/benchmarks/lib")
                            and not os.access(root / path, os.X_OK))
    if nonexecutables:
        summary = f"Make scripts executable with chmod +x: {', '.join(nonexecutables)}"
        return result(check, start, 1, None, summary), ""
    return gate("shellcheck", "shellcheck", "-x", "-P", "SCRIPTDIR", *sorted(found))


def toolchain(root, env, strict):
    metadata = {"pinned_stable": None, "active_rustc": None, "matched_pin": False}
    unavailable = set()
    try:
        pinned = (root / PIN).read_text(encoding="utf-8").strip()
        if not re.fullmatch(r"[0-9]+\.[0-9]+\.[0-9]+", pinned):
            raise ValueError("expected a stable version number")
        metadata["pinned_stable"] = pinned
        rustup = shutil.which("rustup", path=env.get("PATH", os.defpath))
        if rustup and not strict and "RUSTUP_TOOLCHAIN" not in env:
            listing = subprocess.run([rustup, "toolchain", "list"], cwd=root,
                                     env=env, text=True, capture_output=True)
            if listing.returncode == 0 and any(
                line.split()[0].split("-")[0] == pinned for line in listing.stdout.splitlines() if line.strip()
            ):
                env["RUSTUP_TOOLCHAIN"] = pinned
        rustc = shutil.which("rustc", path=env.get("PATH", os.defpath))
        if not rustc:
            raise CannotRun("rustc is missing; install the toolchain in " + str(PIN))
        active = subprocess.run([rustc, "--version"], cwd=root, env=env, text=True, capture_output=True)
        match = re.match(r"rustc\s+(\d+\.\d+\.\d+)(\S*)", active.stdout)
        if active.returncode or not match:
            raise CannotRun(f"rustc --version failed; install the toolchain in {PIN}: {active.stderr.strip()}")
        version, suffix = match.groups()
        metadata["active_rustc"] = active.stdout.strip()
        metadata["matched_pin"] = version == pinned and not suffix
        if strict and not metadata["matched_pin"]:
            raise CannotRun(f"active rustc does not match {PIN} ({pinned}); select that toolchain")
        if tuple(map(int, version.split("."))) < MSRV:
            raise CannotRun(f"active rustc is below 1.95.0; install the toolchain in {PIN} ({pinned})")
        if not metadata["matched_pin"]:
            print(f"verdict: using rustc {version}{suffix}; {PIN} pins {pinned}")
        elif env.get("RUSTUP_TOOLCHAIN"):
            print(f"verdict: using rustc {pinned} from {PIN}")
        if rustup and Path(rustc).parent == Path(rustup).parent and os.path.samefile(rustc, rustup):
            for tool in ("cargo-fmt", "cargo-clippy"):
                located = subprocess.run([rustup, "which", tool], cwd=root, env=env, capture_output=True)
                if located.returncode:
                    unavailable.add(tool)
        return metadata, unavailable, None
    except (OSError, ValueError, CannotRun) as exc:
        return metadata, unavailable, f"{PIN}: {exc}"


SHELL_TOOLS = ("bash", "cat", "dirname", "grep", "sed", "sort", "awk")
HOT_TOOLS = ("bash", "awk", "cat", "dirname", "basename", "grep", "sed", "wc", "tr")


def fast_checks(base, require_python_tools):
    checks = [
        gate("cargo_fmt", "cargo", "fmt", "--all", "--", "--check", requires=("cargo-fmt",)),
        gate("hot_path_allocs", "./tools/scripts/check_hot_path_allocs.sh",
             requires=HOT_TOOLS, inconclusive=(2,)),
        gate("agents_md", "./tools/scripts/check_agents_md.sh", requires=(*SHELL_TOOLS, "git", "python3")),
        gate("version_sync", "./tools/scripts/check_version_sync.sh", requires=(*SHELL_TOOLS, "git")),
        python_gate("added_lines", "check_added_lines.py", "--base", base or "origin/main",
                    requires=("git",), inconclusive=(2,)),
        python_gate("leak_scan", "leak_scan.py", "tree", "--no-private", "--offline",
                    requires=("git",), inconclusive=(3,)),
        gate("shellcheck", "shellcheck", "-x", "-P", "SCRIPTDIR", requires=("git",)),
        gate("actionlint", "actionlint"),
        python_gate("workflow_hygiene", "check_workflows.py", requires=("ruby",), inconclusive=(2,)),
        python_gate("ci_cache_policy", "ci_cache_policy_check.py", ".github/workflows"),
        gate("rust_stable_pin", "ruby", "tools/ci/check_rust_stable.rb"),
        python_gate("doc_oracle", "check_doc_oracle.py", requires=("git", "ruby", "bash"), inconclusive=(2,)),
        python_gate("debt_ratchet", "check_debt_ratchet.py", "--base-ref", base or "origin/main", "--with-public-surface",
                    requires=("git", *HOT_TOOLS), inconclusive=(2,)),
        python_gate("python_hygiene", "check_python_hygiene.py",
                    *(("--require-external-tools",) if require_python_tools else ()), inconclusive=(2,)),
    ]
    if base is None:
        checks.extend((
            gate("public_surface", "./tools/scripts/check_public_surface.sh",
                 requires=("bash", "dirname", "git", "python3"), inconclusive=(3,)),
            python_gate("prose_comments", "check_no_prose_comments.py", requires=("git",), inconclusive=(2,)),
        ))
    return checks


def extra_clippy(root, env):
    raw = subprocess.check_output(["cargo", "metadata", "--locked", "--no-deps", "--format-version", "1"],
                                  cwd=root, env=env)
    metadata = json.loads(raw)
    ids = set(metadata["workspace_members"]) - set(metadata["workspace_default_members"])
    names = {package["id"]: package["name"] for package in metadata["packages"]}
    packages = sorted(names[member] for member in ids)
    if not packages:
        raise ValueError("Cargo reported no extra workspace members")
    return gate("clippy_extra", "cargo", "clippy", "--locked", "--timings",
                *(arg for package in packages for arg in ("-p", package)),
                "--all-targets", "--", "-D", "warnings", requires=("cargo-clippy",))


def full_checks(online):
    selected = ("licenses", "bans", "sources")
    return [
        python_gate("clippy_bans", "check_clippy_bans.py", requires=("cargo", "cargo-clippy", "cargo-deny"),
                    inconclusive=(2,)),
        gate("clippy_default", "cargo", "clippy", "--locked", "--all-targets", "--", "-D", "warnings",
             requires=("cargo-clippy",)),
        gate("clippy_extra", "cargo", requires=("cargo-clippy",)),
        gate("harness_tests", sys.executable, "-I", "-B", "tools/scripts/run_harness_tests.py",
             requires=("git",), inconclusive=(2,)),
        gate("cargo_deny", "cargo", "deny", "--locked", "--config", "tools/release/deny.toml", "check",
             *((*selected, "advisories") if online else selected), requires=("cargo-deny",),
             overrides=(("CARGO_NET_OFFLINE", "false" if online else "true"),)),
        gate("rustdoc", "cargo", "doc", "--locked", "--no-deps", requires=("rustdoc",),
             overrides=(("RUSTDOCFLAGS", "-D warnings"),)),
        Check("arch_contracts", tuple(
            ("cargo", "test", "--locked", "-p", crate, "--test", test, "--", "--test-threads=1")
            for crate, test in ARCH
        )),
    ]


def self_checks():
    flag = "--self-test"
    return [
        gate("workspace_version", "bash", "tools/scripts/test_workspace_version.sh", requires=(*SHELL_TOOLS, "git")),
        gate("rust_stable_pin", "ruby", "tools/ci/check_rust_stable.rb"),
        gate("cargo_fmt", "cargo", "fmt", "--all", "--", "--check", requires=("cargo-fmt",)),
        gate("shellcheck", "shellcheck", "-x", "-P", "SCRIPTDIR", requires=("git",)),
        gate("actionlint", "actionlint"),
        gate("public_surface", "./tools/scripts/check_public_surface.sh", flag,
             requires=("bash", "dirname", "git", "python3"), inconclusive=(3,)),
        gate("hot_path_allocs", "./tools/scripts/check_hot_path_allocs.sh", flag,
             requires=HOT_TOOLS, inconclusive=(2,)),
        gate("agents_md", "./tools/scripts/check_agents_md.sh", flag,
             requires=(*SHELL_TOOLS, "git", "python3")),
        python_gate("added_lines", "check_added_lines.py", flag, requires=("git",), inconclusive=(2,)),
        python_gate("leak_scan", "leak_scan.py", flag, requires=("git",), inconclusive=(3,)),
        python_gate("ci_cache_policy", "ci_cache_policy_check.py", flag),
        python_gate("workflow_hygiene", "check_workflows.py", flag, requires=("ruby",), inconclusive=(2,)),
        python_gate("changes_output_contract", "ci_check_changes_outputs.py", flag, inconclusive=(2,)),
        python_gate("harness_test_runner", "run_harness_tests.py", flag, requires=("git",), inconclusive=(2,)),
        python_gate("doc_oracle", "check_doc_oracle.py", flag, requires=("git", "ruby", "bash"), inconclusive=(2,)),
        python_gate("prose_comments", "check_no_prose_comments.py", flag, requires=("git",), inconclusive=(2,)),
        python_gate("debt_ratchet", "check_debt_ratchet.py", flag,
                    requires=("git", *HOT_TOOLS), inconclusive=(2,)),
        python_gate("clippy_bans", "check_clippy_bans.py", flag,
                    requires=("cargo", "cargo-clippy", "cargo-deny"), inconclusive=(2,)),
        python_gate("python_hygiene", "check_python_hygiene.py", flag, inconclusive=(2,)),
        python_gate("verdict_contract_selftest", "verdict.py", "--contract-selftest", requires=("bash",)),
    ]


def policy_selftest():
    if tomllib is None:
        print("verdict fixture: TOML parity needs Python 3.11 or newer")
        return
    paths = ("Cargo.toml", "clippy.toml", "tools/release/deny.toml", "crates/cerulion_py/pyproject.toml")
    for path in paths:
        source = (ROOT / path).read_text(encoding="utf-8")
        expected = tomllib.loads(source)
        if any(PolicyReader(text).parse() != expected for text in (source, source.replace("\n", "\r\n"))):
            raise AssertionError(f"{path}: fallback differs from tomllib")
    for source in (
        'a = { b = 1 }\n[a]\nc = 2',
        'a = { b = { c = 1 } }\n[a.b.d]\ne = 2',
        'a = { b = { c = 1 }, b.d = 2 }',
        'a.b = 1\n[a]\nc = 2',
        'a.b.c = 1\n[a.b]\nd = 2',
        'x = []\n[[x]]\na = 1',
        '[[x]]\n[x]\na = 1',
    ):
        for read in (tomllib.loads, lambda text: PolicyReader(text).parse()):
            try:
                read(source)
            except ValueError:
                continue
            raise AssertionError(f"TOML accepted a reopened namespace: {source!r}")
    for source in ('a.b = 1\na.c = 2\n[a.d]\ne = 3', '[[x]]\n[x.y]\nz = 0\n[[x]]\n[x.y]\nz = 1'):
        if PolicyReader(source).parse() != tomllib.loads(source):
            raise AssertionError(f"TOML rejected a valid namespace: {source!r}")
    print("verdict fixture: four TOML policies match tomllib with LF and CRLF; namespace fixtures passed")


def strict_toolchain_selftest(root):
    (root / PIN).parent.mkdir(parents=True)
    (root / PIN).write_text("1.100.1\n", encoding="utf-8")
    rustc = root / "rustc"
    rustc.write_text("#!/bin/sh\nprintf '%s\\n' 'rustc 1.95.0'\n", encoding="utf-8")
    rustc.chmod(0o755)
    output = root / "report.json"
    flags = ["--fast", "--strict-toolchain", "--json-out", str(output)]
    for non_rust_exit, expected in ((0, 2), (1, 1)):
        checks = [gate(name, sys.executable, "-c", "raise SystemExit(99)") for name in RUST_CHECKS]
        checks.append(gate("public_surface", sys.executable, "-c", f"raise SystemExit({non_rust_exit})"))
        with patch.dict(os.environ, {"PATH": str(root), "CI": ""}), patch.multiple(
            sys.modules[__name__], ROOT=root, resolve_base=lambda *_: "fixture", fast_checks=lambda *_: checks,
        ):
            code = main(flags)
        report = json.loads(output.read_text(encoding="utf-8"))
        exits = {row["name"]: row["exit_code"] for row in report["checks"]}
        want = dict.fromkeys(("rust_toolchain", *RUST_CHECKS), 2)
        want["public_surface"] = non_rust_exit
        if code != expected or report["exit_code"] != expected or exits != want:
            raise AssertionError(f"strict toolchain: expected exit {expected} and {want}, got {code} and {exits}")
        print(f"verdict fixture: strict mismatch with non-Rust exit {non_rust_exit}: exit {code}")


def missing_base_selftest(root):
    paths = ("check_public_surface.sh", "check_public_surface.py", "check_no_prose_comments.py",
             "source_lexers.py", "leak_scan.py")

    def put(path, content):
        target = root / path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(content, encoding="utf-8")

    git(root, "init", "-q")
    put(".git/info/exclude", "/tools/\n/out/\n")
    for path in paths:
        target = root / "tools/scripts" / path
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / "tools/scripts" / path, target)
    put("tools/scripts/public_surface_entity.txt", "Oak Meadow Inc.\n")
    put("tools/scripts/public_surface_phrases.txt", "an unrelated fixture phrase\n")
    put("tools/scripts/public_surface_workstate.txt", "fixture | unrelated pattern | use a precise word\n")
    put("lint/baselines/prose_comments.json", "{}\n")
    put("LICENSE", "Oak Meadow Inc.\n")
    cli = "crates/cerulion_cli/src/cli.rs"
    put(cli, "#[derive(Subcommand)]\npub enum Commands {\n    Sample,\n}\n")
    git(root, "add", "LICENSE", cli)
    expected_checks = {"added_lines", "debt_ratchet", "public_surface", "prose_comments"}
    plan = fast_checks
    flags = ["--fast", "--base-ref", "nonexistent-ref-xyz", "--json-out", str(root / "out/result.json")]

    def selected(base, require_python_tools):
        return [check for check in plan(base, require_python_tools) if check.name in expected_checks]

    with patch.multiple(sys.modules[__name__], ROOT=root, fast_checks=selected,
                        toolchain=lambda *_: ({}, set(), None)):
        for probe, public, prose in (("clean", 0, 0), ("prose", 0, 1), ("named marker", 1, 0)):
            if probe == "prose":
                put("extra.sh", "# prose\n")
            elif probe == "named marker":
                (root / "extra.sh").unlink()
                put("LICENSE", "Oak Meadow Inc.\n" + "TODO" + "(alice)\n")
            expected = 1 if public or prose else 2
            code = main(flags)
            report = json.loads((root / "out/result.json").read_text(encoding="utf-8"))
            exits = {row["name"]: row["exit_code"] for row in report["checks"]}
            want = {"added_lines": 2, "debt_ratchet": 2, "public_surface": public, "prose_comments": prose}
            if code != expected or report["exit_code"] != expected or exits != want:
                raise AssertionError(f"missing base: expected exit {expected} and {want}, got {code} and {exits}")
            print(f"verdict fixture: missing base with {probe}: exit {code}")


def contract_selftest():
    policy_selftest()
    with tempfile.TemporaryDirectory(prefix="verdict-contract-") as directory:
        root = Path(directory)
        bash = shutil.which("bash")
        if not bash:
            return 2
        wrapper = root / "verdict.sh"
        shutil.copyfile(ROOT / "tools/scripts/verdict.sh", wrapper)
        fixture = root / "verdict.py"
        fixture.write_text(
            "import os, sys\n"
            f"sys.path.insert(0, {str(Path(__file__).parent)!r})\n"
            "from verdict import exec_check, first_error, gate, ROOT\n"
            "checks = [gate('actionlint', 'actionlint')]\n"
            "if sys.argv[1:] == ['red']:\n"
            "    checks.append(gate('failure', sys.executable, '-c', 'raise SystemExit(1)'))\n"
            "results = [exec_check(check, ROOT, os.environ)[0] for check in checks]\n"
            "print(','.join(f'{r[\"name\"]}={r[\"exit_code\"]}' for r in results))\n"
            "sys.exit(first_error([r['exit_code'] for r in results]))\n",
            encoding="utf-8",
        )

        def assert_run(flags, code, message):
            run = subprocess.run([bash, str(wrapper), *flags], env={**os.environ, "PATH": directory},
                                 capture_output=True, text=True)
            if run.returncode != code or message not in run.stdout + run.stderr:
                raise AssertionError(f"wrapper: expected exit {code} and {message!r}, "
                                     f"got {run.returncode}: {run.stdout}{run.stderr}")
            print(f"verdict fixture: {message}: exit {code}")

        assert_run([], 2, "python3 is required")
        old_python = root / "python3"
        old_python.write_text("#!/bin/sh\nexit 1\n", encoding="utf-8")
        old_python.chmod(0o755)
        assert_run([], 2, "Python 3.11 or newer is required")
        old_python.unlink()
        (root / "python3").symlink_to(sys.executable)
        assert_run([], 2, "actionlint=2")
        assert_run(["red"], 1, "actionlint=2,failure=1")
        strict_toolchain_selftest(root)
        fixture_root = root / "repo"
        fixture_root.mkdir()
        missing_base_selftest(fixture_root)
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description="Run the local verification gates")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--fast", "--lint", action="store_const", const="fast", dest="mode",
                       help="run the static checks")
    modes.add_argument("--selftest", action="store_const", const="selftest", dest="mode",
                       help="run the gates' isolated positive and negative fixtures")
    parser.set_defaults(mode="full")
    parser.add_argument("--base-ref", help="Git commit used for added lines and debt ceilings")
    parser.add_argument("--json-out", type=Path, default=Path("out/verdict/verdict.json"),
                        help="write the report to this path (default: out/verdict/verdict.json)")
    parser.add_argument("--strict-toolchain", action="store_true", help=f"require active rustc to match {PIN}")
    parser.add_argument("--require-python-tools", action="store_true", help="require Ruff and Pyright (also set by CI)")
    parser.add_argument("--online", action="store_true", help="include cargo-deny advisories")
    parser.add_argument("--contract-selftest", action="store_true", help=argparse.SUPPRESS)
    return parser


def main(argv=None):
    if sys.version_info < (3, 11):
        version = ".".join(str(part) for part in sys.version_info[:3])
        print(f"verdict: Python 3.11 or newer is required (found {version})", file=sys.stderr)
        return 2
    args = build_parser().parse_args(argv)
    if args.contract_selftest:
        return contract_selftest()

    start = time.monotonic()
    env = dict(os.environ)
    require_python_tools = args.require_python_tools or env.get("CI", "").lower() in ("1", "true", "yes")
    missing_python_tools = [name for name in PYTHON_TOOLS if not shutil.which(name, path=env.get("PATH"))]
    external_python_tools = {
        **{name: "missing" if name in missing_python_tools else "available" for name in PYTHON_TOOLS},
        "required": require_python_tools,
    }
    if missing_python_tools and (args.mode != "selftest" or require_python_tools):
        print(f"verdict: external Python tools missing on PATH: {', '.join(missing_python_tools)} "
              f"({'required' if require_python_tools else 'optional; missing tools will be skipped'})",
              flush=True)
    if args.mode != "selftest":
        workers = max(1, min(8, (os.cpu_count() or 2) // 2))
        env.setdefault("CHECK_PUBLIC_SURFACE_JOBS", str(workers))
    errors, results = {}, {}
    base = None
    if args.mode != "selftest" or args.base_ref is not None:
        try:
            base = resolve_base(ROOT, args.base_ref)
        except (OSError, CannotRun) as exc:
            errors.update({"added_lines": str(exc), "debt_ratchet": str(exc)})
            if args.mode == "selftest":
                errors["base_ref"] = str(exc)
    rust, unavailable, rust_error = toolchain(ROOT, env, args.strict_toolchain)
    if rust_error:
        print(f"verdict: rust_toolchain: inconclusive: {rust_error}", file=sys.stderr)
        setup = Check("rust_toolchain", (("rustc", "--version"),))
        results[setup.name] = result(setup, start, 2, None, rust_error)
        errors.update(dict.fromkeys(RUST_CHECKS, rust_error))
    checks = self_checks() if args.mode == "selftest" else fast_checks(base, require_python_tools)
    if args.mode == "full":
        checks.extend(full_checks(args.online))
    if "base_ref" in errors:
        setup = Check("base_ref", (("git", "rev-parse", "--verify"),))
        results[setup.name] = result(setup, start, 2, None, errors["base_ref"])
    if args.mode == "selftest" and require_python_tools and missing_python_tools:
        setup = Check("external_python_tools", ())
        results[setup.name] = result(setup, start, 2, None, f"Missing: {', '.join(missing_python_tools)}")

    def execute(check):
        if check.name == "clippy_extra" and check.name not in errors and not (
            "cargo" in unavailable or "cargo-clippy" in unavailable
        ) and shutil.which("cargo", path=env.get("PATH", os.defpath)):
            try:
                check = extra_clippy(ROOT, env)
            except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
                return result(check, time.monotonic(), 2, None, f"Could not select extra workspace members: {exc}"), ""
        if check.name == "shellcheck" and shutil.which("shellcheck", path=env.get("PATH", os.defpath)):
            try:
                prepared = shellcheck_files(ROOT)
            except (OSError, CannotRun) as exc:
                return result(check, start, 2, None, str(exc)), ""
            if not isinstance(prepared, Check):
                return prepared
            check = prepared
        return exec_check(check, ROOT, env, unavailable, errors)

    def announce(pair):
        report, log = pair
        results[report["name"]] = report
        print(f"verdict: {report['name']}: {report['status']} ({report['duration_sec']:.2f}s): "
              f"{report['summary']}", flush=True)
        if log and (report["exit_code"] or args.mode == "selftest"):
            print(log, flush=True)

    build_names = {"clippy_default", "clippy_extra", "rustdoc", "arch_contracts"}

    def builds():
        for check in checks:
            if check.name in build_names:
                announce(execute(check))

    with ThreadPoolExecutor(max_workers=8) as pool:
        build = pool.submit(builds) if any(c.name in build_names for c in checks) else None
        futures = [pool.submit(execute, check) for check in checks if check.name not in build_names]
        for future in as_completed(futures):
            announce(future.result())
        if build:
            build.result()

    order = list(dict.fromkeys(["rust_toolchain", "base_ref", "external_python_tools",
                                *(check.name for check in checks)]))
    records = [results[name] for name in order if name in results]
    code = first_error([entry["exit_code"] for entry in records])
    report = {
        "schema_version": 1, "mode": args.mode, "status": STATUSES[code], "exit_code": code,
        "base_ref": base, "rust_toolchain": rust, "duration_sec": round(time.monotonic() - start, 3),
        "external_python_tools": external_python_tools, "checks": records,
    }
    try:
        destination = args.json_out.resolve()
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    except OSError as exc:
        print(f"verdict: cannot write {args.json_out}: {exc}", file=sys.stderr)
        return first_error([code, 2])
    print(f"verdict: {report['status']} in {report['duration_sec']:.2f}s; report: {args.json_out}")
    return code


if __name__ == "__main__":
    sys.exit(main())
