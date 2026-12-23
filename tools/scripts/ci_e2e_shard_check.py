#!/usr/bin/env python3
"""Fail when a hand-sharded CI test is in no shard or in more than one.

Python client CLI e2e: the collection main runs is every test in
tests/test_cli_pynode.py plus
tests/test_node_decl.py::test_rust_period_node_metadata_matches_python_declaration.
The shard lists in the python-client-cli-e2e job must name each of those once.

Period park x86 tests: every crates/rmw_cerulion/tests/*.rs integration target
must be named by --test on exactly one leg, and leg 0 must run --lib, --bins
and --doc.
"""
from __future__ import annotations

import ast
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
WORKFLOW = ROOT / ".github/workflows/ci.yml"
PY_TESTS = ROOT / "crates/cerulion_py/tests"
RMW_TESTS = ROOT / "crates/rmw_cerulion/tests"

NODE_DECL = "test_node_decl.py::test_rust_period_node_metadata_matches_python_declaration"


def job_block(text: str, job_id: str) -> str:
    m = re.search(rf"^  {re.escape(job_id)}:\n", text, re.M)
    if not m:
        raise SystemExit(f"job {job_id} not found")
    start = m.start()
    n = re.search(r"^  [A-Za-z0-9_-]+:\n", text[m.end():], re.M)
    end = m.end() + n.start() if n else len(text)
    return text[start:end]


def python_collection() -> set[str]:
    src = (PY_TESTS / "test_cli_pynode.py").read_text()
    tree = ast.parse(src)
    names = set()
    for node in tree.body:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith("test_"):
            names.add(f"test_cli_pynode.py::{node.name}")
        elif isinstance(node, ast.ClassDef) and node.name.startswith("Test"):
            for child in node.body:
                if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)) and child.name.startswith("test_"):
                    names.add(f"test_cli_pynode.py::{node.name}::{child.name}")
    decl = ast.parse((PY_TESTS / "test_node_decl.py").read_text())
    found = any(
        isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef)) and n.name == "test_rust_period_node_metadata_matches_python_declaration"
        for n in decl.body
    )
    if not found:
        raise SystemExit("source test missing: " + NODE_DECL)
    names.add(NODE_DECL)
    return names


def python_shard_names(block: str) -> list[str]:
    return re.findall(r'\$tests/([A-Za-z0-9_./]+\.py(?:::[A-Za-z0-9_]+)*)', block)


def check_python(text: str) -> list[str]:
    expected = python_collection()
    listed = python_shard_names(job_block(text, "python-client-cli-e2e"))
    problems = []
    counts = {}
    for name in listed:
        counts[name] = counts.get(name, 0) + 1
    for name in sorted(expected):
        n = counts.get(name, 0)
        if n == 0:
            problems.append(f"python e2e test in no shard: {name}")
        elif n > 1:
            problems.append(f"python e2e test in {n} shards: {name}")
    for name in sorted(set(listed) - expected):
        problems.append(f"python e2e shard names a test main does not collect: {name}")
    return problems


def check_period_park(text: str) -> list[str]:
    block = job_block(text, "period-park-x86-tests")
    files = sorted(p.stem for p in RMW_TESTS.glob("*.rs"))
    listed = re.findall(r"--test ([A-Za-z0-9_]+)", block)
    problems = []
    counts = {}
    for name in listed:
        counts[name] = counts.get(name, 0) + 1
    for name in files:
        n = counts.get(name, 0)
        if n == 0:
            problems.append(f"period-park integration target in no shard: {name}")
        elif n > 1:
            problems.append(f"period-park integration target in {n} shards: {name}")
    for name in sorted(set(listed) - set(files)):
        problems.append(f"period-park shard names a missing target: {name}")
    if "--lib --bins" not in block or "--doc" not in block:
        problems.append("period-park shard 0 does not run lib, bins and doctests")
    return problems


def check(text: str) -> list[str]:
    return check_python(text) + check_period_park(text)


def self_test() -> int:
    text = WORKFLOW.read_text()
    problems = check(text)
    if problems:
        print("self-test: current workflow already fails:")
        print("\n".join(problems))
        return 1
    dropped = text.replace(
        '              "$tests/test_cli_pynode.py::test_cli_python_node_modify_lint_policies_and_state"\n',
        "",
        1,
    )
    if dropped == text:
        print("self-test: could not drop a python test from the shard list")
        return 1
    got = check(dropped)
    if not any("in no shard: test_cli_pynode.py::test_cli_python_node_modify_lint_policies_and_state" in p for p in got):
        print("self-test: dropping a python test was not reported")
        print("\n".join(got))
        return 1
    dup = text.replace(
        '              "$tests/test_cli_pynode.py::test_cli_python_node_builds_builtin_schema_without_workspace_schema"\n',
        '              "$tests/test_cli_pynode.py::test_cli_python_node_builds_builtin_schema_without_workspace_schema"\n'
        '              "$tests/test_cli_pynode.py::test_cli_python_node_builds_builtin_schema_without_workspace_schema"\n',
        1,
    )
    got = check(dup)
    if not any("in 2 shards: test_cli_pynode.py::test_cli_python_node_builds_builtin_schema_without_workspace_schema" in p for p in got):
        print("self-test: duplicating a python test was not reported")
        print("\n".join(got))
        return 1
    dropped_rs = text.replace("              --test rmw_wait_spin_test \\\n", "", 1)
    if dropped_rs == text:
        print("self-test: could not drop a period-park target")
        return 1
    got = check(dropped_rs)
    if not any("in no shard: rmw_wait_spin_test" in p for p in got):
        print("self-test: dropping a period-park target was not reported")
        print("\n".join(got))
        return 1
    print("ci_e2e_shard_check --self-test: OK")
    return 0


def main(argv: list[str]) -> int:
    if argv[1:] == ["--self-test"]:
        return self_test()
    path = Path(argv[1]) if len(argv) > 1 else WORKFLOW
    problems = check(path.read_text())
    if problems:
        for p in problems:
            print(f"::error::{p}")
        return 1
    print("ci_e2e_shard_check: every python e2e test and period-park integration target is in exactly one shard")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
