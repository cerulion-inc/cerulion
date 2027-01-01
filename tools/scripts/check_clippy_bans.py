#!/usr/bin/env python3
"""Exercise the workspace compiler and dependency bans with negative fixtures."""

import argparse
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

from policy_toml import load, loads

ROOT = Path(__file__).resolve().parents[2]
DENY = Path("tools/release/deny.toml")
RUST = {
    "dead_code": "fn unused() {}",
    "unused_imports": "use std::iter::once;",
    "unused_variables": "pub fn f() { let unused = 1; }",
}
CLIPPY = {
    "dbg_macro": "pub fn f() -> usize { std::dbg!(1) }",
    "todo": "pub fn f() { todo!() }",
    "unimplemented": "pub fn f() { unimplemented!() }",
}
FORMS = {
    "std::dbg": ("disallowed-macros", CLIPPY["dbg_macro"], "tracing::debug!"),
    "std::process::exit": ("disallowed-methods", "pub fn f() { std::process::exit(1) }", "CLI boundary"),
    "std::env::vars": ("disallowed-methods", "pub fn f() -> usize { std::env::vars().count() }",
                       "std::env::vars_os"),
    "std::env::args": ("disallowed-methods", "pub fn f() -> usize { std::env::args().count() }",
                       "std::env::args_os"),
}
CLEAN = "pub fn ok() -> usize { std::env::args_os().count() + std::env::vars_os().count() }"
OFFLINE = {"CARGO_NET_OFFLINE": "true", "CARGO_TERM_COLOR": "never"}


class CannotRun(Exception):
    """A required tool or policy input is unavailable."""


class PolicyFailure(Exception):
    """A readable policy no longer enforces a required ban."""


def run(cwd, command, env=None):
    return subprocess.run(command, cwd=cwd, text=True, capture_output=True,
                          env={**os.environ, **(env or {})})


def toml_value(value):
    if isinstance(value, dict):
        return "{ " + ", ".join(f"{key} = {toml_value(val)}" for key, val in value.items()) + " }"
    if isinstance(value, (str, int, list, bool)):
        return json.dumps(value, ensure_ascii=False)
    raise ValueError(f"unsupported Cargo.toml lint value {value!r}")


def fixture_manifest(policy):
    manifest = '[package]\nname = "lint-fixture"\nversion = "0.0.0"\nedition = "2024"\n[workspace]\n'
    for family in ("rust", "clippy"):
        manifest += f"[lints.{family}]\n"
        for name, value in policy[family].items():
            if not re.fullmatch(r"[a-z][a-z0-9_]*", name):
                raise ValueError(f"Cargo.toml: invalid {family} lint name {name!r}")
            manifest += f"{name} = {toml_value(value)}\n"
    return manifest


def bans(config):
    result = {}
    for family in ("disallowed-macros", "disallowed-methods"):
        entries = config.get(family, [])
        if not isinstance(entries, list):
            raise PolicyFailure(f"clippy.toml: {family} must be an array")
        for entry in entries:
            if not isinstance(entry, dict) or not isinstance(entry.get("path"), str):
                raise PolicyFailure(f"clippy.toml: give each {family} entry a path and reason")
            path = entry["path"]
            if path in result:
                raise PolicyFailure(f"clippy.toml: duplicate ban for {path}")
            result[path] = (family, entry.get("reason"))
    for path, (family, _, fix) in FORMS.items():
        section, reason = result.get(path, (None, None))
        if section != family:
            raise PolicyFailure(f"clippy.toml: restore the {family} entry for {path}")
        if not isinstance(reason, str) or fix not in reason:
            raise PolicyFailure(f"clippy.toml: name the replacement {fix} in the reason for {path}")
    for path in sorted(result.keys() - FORMS.keys()):
        raise PolicyFailure(f"clippy.toml: add a compiler fixture for {path}")
    return result


def lint_level(setting):
    return setting.get("level") if isinstance(setting, dict) else setting


def lint_policy(data):
    workspace = data.get("workspace", {})
    policy = workspace.get("lints", {}) if isinstance(workspace, dict) else {}
    for family, names in (("rust", set(RUST)),
                          ("clippy", set(CLIPPY) | {"disallowed_macros", "disallowed_methods"})):
        table = policy.get(family, {}) if isinstance(policy, dict) else {}
        if not isinstance(table, dict):
            table = {}
        for name in sorted(names):
            if lint_level(table.get(name)) not in ("deny", "forbid"):
                raise PolicyFailure(f"Cargo.toml: restore the [workspace.lints.{family}] deny for {name}")
        for name in sorted(table.keys() - names):
            if lint_level(table[name]) in ("deny", "forbid"):
                raise PolicyFailure(f"Cargo.toml: add a compiler fixture for {family} deny {name}")
    return policy


def mutated_deny(source):
    # Work from the TOML object, then change only the matching wrapper array.
    data = loads(source)
    config = data.get("bans", {})
    deny = config.get("deny", []) if isinstance(config, dict) else []
    entries = [entry for entry in (deny if isinstance(deny, list) else [])
               if isinstance(entry, dict) and entry.get("name") == "rerun"]
    if len(entries) != 1 or entries[0].keys() - {"name", "wrappers", "reason"}:
        raise PolicyFailure(f"{DENY}: restore the unconditional rerun ban")
    original = entries[0].get("wrappers")
    if (not isinstance(original, list) or not all(isinstance(item, str) for item in original)
            or sorted(original) != ["cerulion_viz", "cerulion_vizd"]):
        raise PolicyFailure(f"{DENY}: rerun may only be wrapped by cerulion_viz and cerulion_vizd")
    sections = re.split(r"(?=^\[\[?[^\n]+\]\]?\s*(?:#.*)?$)", source, flags=re.M)
    for i, section in enumerate(sections):
        if not section.startswith("[[bans.deny]]"):
            continue
        if not re.search(r'^name\s*=\s*["\x27]rerun["\x27]\s*(?:#.*)?$', section, flags=re.M):
            continue
        changed, count = re.subn(
            r"^wrappers\s*=\s*\[[^\]]*\]",
            "wrappers = " + json.dumps([item for item in original if item != "cerulion_viz"]),
            section, count=1, flags=re.M,
        )
        if count:
            sections[i] = changed
            candidate = "".join(sections)
            entries[0]["wrappers"] = [item for item in original if item != "cerulion_viz"]
            if loads(candidate) == data:
                return candidate
    raise ValueError(f"{DENY}: could not isolate the rerun wrapper array for the fixture")


def check(clippy_path, workspace_path, deny_config, env=None):
    env = os.environ if env is None else env
    policy = lint_policy(load(workspace_path))
    manifest = fixture_manifest(policy)
    configured = bans(load(clippy_path))
    deny = mutated_deny(deny_config.read_text(encoding="utf-8"))

    for tool in ("cargo", "cargo-clippy", "cargo-deny"):
        if not shutil.which(tool, path=env.get("PATH", os.defpath)):
            raise CannotRun(f"{tool} is missing; install it for the pinned toolchain")
    # A rustup shim can resolve on PATH without its component being installed.
    cargo = Path(shutil.which("cargo", path=env.get("PATH", os.defpath)))
    rustup = cargo.with_name("rustup")
    if rustup.exists() and os.path.samefile(cargo, rustup):
        if run(ROOT, [str(rustup), "which", "cargo-clippy"], env).returncode:
            raise CannotRun("install the pinned toolchain's clippy component")
    failures = 0

    def refuse(name, fix, diagnostic=""):
        nonlocal failures
        failures += 1
        print(f"check_clippy_bans: {name}: {fix}", file=sys.stderr)
        if diagnostic:
            print(diagnostic.rstrip(), file=sys.stderr)

    with tempfile.TemporaryDirectory(prefix="compiler-bans-", dir="/tmp") as directory:
        temp = Path(directory)
        (temp / "src").mkdir()
        (temp / "Cargo.toml").write_text(manifest, encoding="utf-8")
        shutil.copyfile(clippy_path, temp / "clippy.toml")
        fixture_env = {**env, **OFFLINE, "CARGO_TARGET_DIR": str(temp / "target"),
                       "CLIPPY_CONF_DIR": str(temp), "RUSTFLAGS": "", "CARGO_ENCODED_RUSTFLAGS": ""}

        def compile_case(name, source):
            (temp / "src/lib.rs").write_text(f"// {name}\n{source}\n", encoding="utf-8")
            return run(temp, ["cargo", "clippy", "--offline", "--lib", "--", "-D", "warnings"],
                       fixture_env)

        clean = compile_case("clean", CLEAN)
        if clean.returncode:
            refuse("clean", "restore the dependency-free compiler control", clean.stderr)
        for name, (family, source, fix) in FORMS.items():
            _, reason = configured[name]
            result = compile_case(name, source)
            diagnostic = "use of a disallowed " + ("macro" if family.endswith("macros") else "method")
            if (result.returncode == 0 or not re.search(
                    rf"(?m)^error: {diagnostic}[^\n]*`{re.escape(name)}`", result.stderr)
                    or reason not in result.stderr or fix not in result.stderr):
                refuse(name, f"restore the disallowed diagnostic naming {fix} and the exact clippy.toml reason",
                       result.stderr)

        for family, forms in (("rust", RUST), ("clippy", CLIPPY)):
            for name, source in forms.items():
                result = compile_case(name, source)
                lint = f"clippy::{name}" if family == "clippy" else name
                spellings = "|".join(map(re.escape, {lint, lint.replace("_", "-")}))
                if result.returncode == 0 or not re.search(
                    rf"(?:^|[^\w:])(?:{spellings})(?:[^\w:]|$)", result.stderr
                ):
                    refuse(name, f"restore the deny in Cargo.toml and its {lint} diagnostic", result.stderr)

        deny_path = temp / "deny.toml"
        deny_path.write_text(deny, encoding="utf-8")
        result = run(ROOT, ["cargo", "deny", "--locked", "--config", str(deny_path), "check", "bans"],
                     {**env, **OFFLINE, "NO_COLOR": "1"})
        diagnostic = result.stdout + result.stderr
        if (result.returncode == 0 or "error[banned]" not in diagnostic
                or not re.search(r"error\[banned\]:[^\n]*\brerun\b[\s\S]*?\bcerulion_viz\b", diagnostic)):
            refuse(str(DENY), "restore the rerun ban and verify offline access to locked dependencies",
                   diagnostic)

    if failures:
        return 1
    print("check_clippy_bans: clean control, compiler bans, and rerun wrapper refusal verified")
    return 0


def self_test():
    with tempfile.TemporaryDirectory(prefix="compiler-policy-", dir="/tmp") as directory:
        root = Path(directory)

        def expect(code, name, match, *flags, env=None):
            result = run(ROOT, [sys.executable, "-B", __file__, *flags], env)
            output = result.stdout + result.stderr
            if result.returncode != code or match not in output:
                raise AssertionError(f"{name}: expected exit {code} and {match!r}; got {result.returncode}\n{output}")
            print(f"check_clippy_bans fixture: {name}: exit {code}")

        expect(0, "repository policy", "wrapper refusal verified")
        temp = root / "clippy.toml"
        source = (ROOT / temp.name).read_text(encoding="utf-8")
        vars_entry = r'^([ \t]*\{ path = "std::env::vars", reason = )"[^"]*" \},\n'
        for name, replacement, match in (
            ("removed vars ban", "", "restore the disallowed-methods entry for std::env::vars"),
            ("weakened vars reason", r'\g<1>"do not use" },' + "\n", "replacement std::env::vars_os"),
            ("empty vars reason", r'\g<1>"" },' + "\n", "replacement std::env::vars_os"),
        ):
            changed, count = re.subn(vars_entry, replacement, source, flags=re.M)
            if count != 1:
                raise AssertionError("expected one std::env::vars entry to mutate")
            temp.write_text(changed, encoding="utf-8")
            expect(1, name, match, "--clippy-config", str(temp))
        temp.write_text("[", encoding="utf-8")
        expect(2, "invalid TOML", "restore readable TOML", "--clippy-config", str(temp))

        temp = root / "Cargo.toml"
        source = (ROOT / temp.name).read_text(encoding="utf-8")
        temp.write_text(source.replace('dead_code = "deny"\n', ""), encoding="utf-8")
        expect(1, "removed workspace deny", "deny for dead_code", "--workspace-config", str(temp))

        temp = root / DENY.name
        source = (ROOT / DENY).read_text(encoding="utf-8")
        removed, count = re.subn(
            r'^\[\[bans\.deny\]\]\nname = "rerun"\n(?:#[^\n]*\n)*wrappers = [^\n]*\n',
            "", source, flags=re.M,
        )
        if count != 1:
            raise AssertionError("expected one rerun entry to mutate")
        temp.write_text(removed, encoding="utf-8")
        expect(1, "removed rerun ban", "restore the unconditional rerun ban", "--deny-config", str(temp))
        temp.write_text(source.replace('"cerulion_viz", "cerulion_vizd"',
                                       '"cerulion_viz", "cerulion_vizd", "rogue"'), encoding="utf-8")
        expect(1, "weakened rerun ban", "rerun may only be wrapped", "--deny-config", str(temp))
        expect(2, "missing cargo", "cargo is missing", env={"PATH": directory})
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--clippy-config", type=Path, default=ROOT / "clippy.toml",
                        help=argparse.SUPPRESS)
    parser.add_argument("--workspace-config", type=Path, default=ROOT / "Cargo.toml",
                        help=argparse.SUPPRESS)
    parser.add_argument("--deny-config", type=Path, default=ROOT / DENY, help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        return self_test() if args.self_test else check(args.clippy_config, args.workspace_config, args.deny_config)
    except PolicyFailure as exc:
        print(f"check_clippy_bans: {exc}", file=sys.stderr)
        return 1
    except (CannotRun, OSError, ValueError, RecursionError) as exc:
        print(f"check_clippy_bans: cannot run; repair the tool or policy input: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
