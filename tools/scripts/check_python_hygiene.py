#!/usr/bin/env python3

import argparse
import ast
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from textwrap import dedent

from policy_toml import load
from python_name_checks import check_names

ROOT = Path(__file__).resolve().parents[2]
PYPROJECT = Path("crates/cerulion_py/pyproject.toml")
PACKAGE = Path("crates/cerulion_py/python/cerulion")
TARGETS = ("crates/cerulion_py/python", "crates/cerulion_py/tests", "tools/scripts",
           "tools/ci", "docs/media/charts", "crates/cerulion_cli_engine/src",
           ".claude/skills", "harness")
FROZEN = {Path("harness/measured"), Path("harness/provenance")}
CACHE = {"__pycache__", ".git", ".venv", ".ruff_cache", ".pytest_cache", "target", "build"}


def maintained(root):
    def unreadable(exc):
        raise exc

    for scope in TARGETS:
        if not (root / scope).is_dir():
            raise OSError(f"{scope}: restore the maintained Python source directory")
        for directory, dirs, files in os.walk(root / scope, onerror=unreadable):
            parent = Path(directory).relative_to(root)
            generated = {"bx", "venv", "out"} if parent == Path("harness") else set()
            dirs[:] = sorted(d for d in dirs if parent / d not in FROZEN and d not in CACHE | generated)
            for name in sorted(files):
                if name.endswith((".py", ".pyi")):
                    yield parent / name


def target_names(target):
    if isinstance(target, ast.Name):
        yield target.id
    elif isinstance(target, (ast.Tuple, ast.List)):
        for item in target.elts:
            yield from target_names(item)
    elif isinstance(target, ast.Starred):
        yield from target_names(target.value)


def assignments(body, *, unpack=False):
    for node in body:
        if isinstance(node, ast.Assign):
            for name in node.targets:
                if isinstance(name, ast.Name):
                    yield name.id, node.value
                elif unpack:
                    for item in target_names(name):
                        yield item, None
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name):
            yield node.target.id, node.value


def runtime_exports(module, body=None):
    bindings = {}
    dependencies = set()
    for key, value in assignments(module.body if body is None else body):
        bindings.setdefault(key, []).append(value)

    def evaluate(node, seen):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            return {node.value}
        if isinstance(node, ast.Name) and node.id not in seen and len(bindings.get(node.id, [])) == 1:
            dependencies.add(node.id)
            return evaluate(bindings[node.id][0], seen | {node.id})
        if isinstance(node, (ast.List, ast.Tuple, ast.Set)):
            return set().union(*(evaluate(item, seen) for item in node.elts))
        if isinstance(node, ast.Starred):
            return evaluate(node.value, seen)
        if isinstance(node, ast.Dict):
            return set().union(*(evaluate(item, seen) for item in node.keys))
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "sorted":
            if len(node.args) == 1 and not node.keywords:
                return evaluate(node.args[0], seen)
        if isinstance(node, ast.IfExp):
            return evaluate(node.body, seen) | evaluate(node.orelse, seen)
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
            return evaluate(node.left, seen) | evaluate(node.right, seen)
        raise ValueError("declare __all__ using explicit names and static export collections")

    exports = evaluate(ast.Name(id="__all__"), set())
    mutations = {"append", "extend", "insert", "remove", "pop", "clear", "sort", "reverse",
                 "update", "setdefault", "popitem", "add", "discard", "difference_update",
                 "intersection_update", "symmetric_difference_update"}
    for node in ast.walk(module):
        if isinstance(node, ast.AugAssign) and isinstance(node.target, ast.Name):
            name = node.target.id
        elif isinstance(node, ast.Subscript) and isinstance(node.ctx, (ast.Store, ast.Del)):
            name = node.value.id if isinstance(node.value, ast.Name) else None
        elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Del):
            name = node.id
        elif isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) and node.attr in mutations:
            name = node.value.id
        else:
            name = None
        if name in dependencies:
            raise ValueError(f"declare exports statically instead of changing {name} after assignment")
    return exports


def stub_exports(module):
    def declarations(body):
        for node in body:
            if isinstance(node, ast.If):
                yield from declarations(node.body)
                yield from declarations(node.orelse)
            else:
                yield node

    body = list(declarations(module.body))
    assigned = {name for name, _ in assignments(body, unpack=True)}
    exports = set()
    symbols = set(assigned)
    for node in body:
        if isinstance(node, (ast.ImportFrom, ast.Import)):
            if any(alias.name == "*" for alias in node.names):
                raise ValueError("replace the stub wildcard import with explicit exports")
            symbols.update(alias.asname or alias.name.split(".")[0] for alias in node.names)
            exports.update(alias.asname for alias in node.names if alias.asname is not None
                           and (not alias.asname.startswith("_") or alias.asname.startswith("__")))
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            symbols.add(node.name)
            if not node.name.startswith("_"):
                exports.add(node.name)
    exports.update(name for name in assigned if not name.startswith("_"))
    if "__all__" in assigned:
        declared = runtime_exports(module, body)
        if missing := declared - symbols:
            raise ValueError(f"declare stub exports: {', '.join(sorted(missing))}")
        return declared
    return exports


def mutable_default(default):
    if default is None:
        return False
    containers = (ast.List, ast.Dict, ast.Set, ast.ListComp, ast.DictComp, ast.SetComp)
    constructors = {"list", "dict", "set", "bytearray", "deque", "defaultdict", "Counter", "OrderedDict", "ChainMap"}
    for node in ast.walk(default):
        if isinstance(node, containers):
            return True
        if isinstance(node, ast.Call):
            func = node.func
            if ((isinstance(func, ast.Name) and func.id in constructors)
                    or (isinstance(func, ast.Attribute) and func.attr in constructors)):
                return True
    return False


def check(root, require_external):
    tools = {name: shutil.which(name) for name in ("ruff", "pyright")}
    for name, command in tools.items():
        print(f"check_python_hygiene: {name} {'available' if command else 'unavailable on PATH'}")
    missing_tools = require_external and not all(tools.values())
    if missing_tools:
        print("check_python_hygiene: install both ruff and pyright for --require-external-tools",
              file=sys.stderr)

    failed = False

    def issue(path, message, line=1):
        nonlocal failed
        failed = True
        print(f"{path}:{line}: {message}", file=sys.stderr)

    paths = list(maintained(root))
    trees = {}
    for path in paths:
        data = (root / path).read_bytes()
        try:
            tree = ast.parse(data, filename=str(path))
            compile(tree, str(path), "exec", dont_inherit=True)
        except SyntaxError as exc:
            issue(path, f"fix Python syntax: {exc.msg}", exc.lineno or 1)
            continue
        if path.parent == PACKAGE and path.name in ("__init__.py", "__init__.pyi"):
            trees[path.name] = tree
        if path.suffix == ".py":
            for line, code, name in check_names(tree, data):
                fix = (f"define or import {name!r} before use" if code == "F821"
                       else f"assign local {name!r} on every path before reading it")
                issue(path, f"{code}: {fix}", line)
        for node in ast.walk(tree):
            if isinstance(node, ast.ExceptHandler) and node.type is None:
                issue(path, "replace bare except with an explicit exception type", node.lineno)
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
                for value in (*node.args.defaults, *node.args.kw_defaults):
                    if mutable_default(value):
                        issue(path, "replace the mutable default with None and initialize inside the function",
                              value.lineno)

    marker = PACKAGE / "py.typed"
    if not (root / marker).is_file():
        issue(marker, "restore the PEP 561 marker")
    for name in ("__init__.py", "__init__.pyi"):
        if not (root / PACKAGE / name).is_file():
            issue(PACKAGE / name, "restore the package export declaration")
    if len(trees) == 2:
        runtime = stub = None
        try:
            runtime = runtime_exports(trees["__init__.py"])
        except ValueError as exc:
            issue(PACKAGE / "__init__.py", str(exc))
        try:
            stub = stub_exports(trees["__init__.pyi"])
        except ValueError as exc:
            issue(PACKAGE / "__init__.pyi", str(exc))
        if runtime is not None and stub is not None:
            for name in sorted(runtime - stub):
                issue(PACKAGE / "__init__.pyi", f"declare public export {name} in the stub")
            for name in sorted(stub - runtime):
                issue(PACKAGE / "__init__.pyi", f"remove stub-only export {name} or export it from __init__.py")

    config = load(root / PYPROJECT).get("tool", {})
    ruff = config.get("ruff", {}) if isinstance(config, dict) else {}
    pyright = config.get("pyright", {}) if isinstance(config, dict) else {}
    if (not isinstance(ruff, dict) or ruff.get("target-version") != "py310"
            or not isinstance(ruff.get("lint"), dict) or not ruff["lint"].get("select")):
        issue(PYPROJECT, "configure [tool.ruff] and [tool.ruff.lint] for Python 3.10")
    if (not isinstance(pyright, dict) or pyright.get("typeCheckingMode") != "strict"
            or pyright.get("pythonVersion") != "3.10" or not pyright.get("include")):
        issue(PYPROJECT, "configure strict [tool.pyright] with explicit Python 3.10 targets")

    if tools["ruff"]:
        result = subprocess.run([tools["ruff"], "check", "--no-cache", "--config", str(PYPROJECT),
                                 *(str(file) for file in paths)], cwd=root)
        if result.returncode:
            issue(PYPROJECT, "fix the ruff diagnostics or repair its configuration")
    if tools["pyright"]:
        result = subprocess.run([tools["pyright"], "--project", str(PYPROJECT)], cwd=root)
        if result.returncode:
            issue(PYPROJECT, "fix the pyright diagnostics in the configured Python targets")
    if failed:
        return 1
    if missing_tools:
        return 2
    print(f"check_python_hygiene: {len(paths)} files and bidirectional package exports checked")
    return 0


def self_test():
    with tempfile.TemporaryDirectory(prefix="python-hygiene-") as directory:
        root = Path(directory)
        for scope in TARGETS:
            (root / scope).mkdir(parents=True, exist_ok=True)
        (root / PACKAGE).mkdir()
        for scope in FROZEN:
            (root / scope).mkdir()
            (root / scope / "ignored.py").write_text("syntax !\n", encoding="utf-8")
        (root / PACKAGE / "py.typed").touch()
        (root / PACKAGE / "__init__.py").write_text('__all__ = ["sample"]\n', encoding="utf-8")
        stub = root / PACKAGE / "__init__.pyi"
        declaration = "def sample() -> None: ...\n"
        stub.write_text(declaration, encoding="utf-8")
        shutil.copyfile(ROOT / PYPROJECT, root / PYPROJECT)
        planted = root / "tools/scripts/fixture.py"

        def expect(code, label, match, *args):
            run = subprocess.run([sys.executable, "-B", __file__, "--root", directory, *args],
                                 text=True, capture_output=True, env={**os.environ, "PATH": directory})
            output = run.stdout + run.stderr
            if code != run.returncode or match not in output:
                raise AssertionError(f"{label}: expected {code}, got {run.returncode}\n{output}")
            print(f"check_python_hygiene fixture: {label}: exit {code}")

        expect(0, "offline clean control", "bidirectional package exports")
        for label, body, message in (
            ("syntax", "def f(\n", "fix Python syntax"),
            ("bare handler", "try:\n    pass\nexcept:\n    pass\n", "explicit exception type"),
            ("undefined function name", "def f():\n    return completely_undefined_name\n",
             "F821: define or import 'completely_undefined_name'"),
            ("undefined module name", "x = completely_undefined_name\n",
             "F821: define or import 'completely_undefined_name'"),
            ("local read before assignment", "def f():\n    y = x\n    x = 1\n    return y\n",
             "F823: assign local 'x'"),
            ("local missing on one branch", "def f(flag):\n    if flag:\n        x = 1\n    return x\n",
             "F823: assign local 'x'"),
            ("local missing after an empty loop", "def f(items):\n    for x in items:\n        pass\n    return x\n",
             "F823: assign local 'x'"),
            ("local missing on exceptional path",
             "def f(work):\n    try:\n        work()\n        x = 1\n    finally:\n        print(x)\n",
             "F823: assign local 'x'"),
            ("exception name cleared",
             "def f():\n    try:\n        raise ValueError()\n    except ValueError as error:\n"
             "        pass\n    return error\n", "F823: assign local 'error'"),
            ("class namespace is not a closure",
             "class C:\n    field = 1\n    def f(self):\n        return field\n",
             "F821: define or import 'field'"),
            ("comprehension target does not leak", "xs = [x for x in ()]\nprint(x)\n",
             "F821: define or import 'x'"),
            ("noqa is code specific",
             "def f():\n    print(x)  # noqa: F821\n    x = 1\n", "F823: assign local 'x'"),
            ("noqa inside a string is not a comment", 'print(missing, "# noqa")\n',
             "F821: define or import 'missing'"),
            ("undefined quoted annotation", "def f(arg: 'Missing'): pass\n",
             "F821: define or import 'Missing'"),
            ("mutable default", "def f(x=[]):\n    return x\n", "replace the mutable default"),
            ("bytearray default", "def f(x=bytearray()): pass\n", "replace the mutable default"),
            ("qualified list default", "import builtins\ndef f(x=builtins.list()): pass\n",
             "replace the mutable default"),
            ("tuple with list", "def f(x=([],)): pass\n", "replace the mutable default"),
            ("list addition", "def f(x=[] + []): pass\n", "replace the mutable default"),
            ("deque passed to a call", "def f(x=wrap(collections.deque())): pass\n",
             "replace the mutable default"),
            ("Counter default", "from collections import Counter\ndef f(x=Counter()): pass\n",
             "replace the mutable default"),
            ("OrderedDict default", "import collections\ndef f(x=collections.OrderedDict()): pass\n",
             "replace the mutable default"),
            ("ChainMap default", "from collections import ChainMap\ndef f(x=ChainMap()): pass\n",
             "replace the mutable default"),
            ("set comprehension", "def f(x={i for i in ()}): pass\n", "replace the mutable default"),
        ):
            planted.write_text(body, encoding="utf-8")
            expect(1, label, message)
        planted.write_text(dedent("""
            from __future__ import annotations
            import math as m
            from typing import Literal as Choice, TYPE_CHECKING

            if TYPE_CHECKING:
                from collections import Counter as Counts

            state = 0
            class C:
                values = (1, 2)
                doubled = [i * 2 for i in values]
                def method(self, item: Later, counts: 'Counts[str]', choice: Choice["yes"]):
                    return self.values, item, counts, choice

            class Later:
                pass

            def outer(limit):
                closure = m.floor(limit)
                def inner():
                    nonlocal closure
                    global state
                    closure += 1
                    state = max(closure, state)
                    return [value for value in range(closure) if value % 2]
                return lambda value: inner()[:value]

            async def branches(items, manager, flag):
                async for item in items:
                    async with manager as instance:
                        if flag and (value := item):
                            return value, instance
                        break
                if flag:
                    result = 1
                else:
                    result = 2
                try:
                    result += outer(result)(0).__len__()
                except ValueError as error:
                    return str(error)
                match items:
                    case [first, *rest]:
                        return first, rest
                    case _:
                        return result

            def walrus():
                result = [(chosen := item) for item in (1,)]
                for last in (2, 3):
                    pass
                return chosen, last, result

            def suppress_local():
                print(x)  # noqa: F823
                x = 1

            print(injected)  # noqa: F821
            print(other_injected)  # noqa
        """), encoding="utf-8")
        expect(0, "offline scopes, bindings, annotations and noqa", "bidirectional package exports")
        if sys.version_info >= (3, 12):
            planted.write_text(dedent("""
                type Alias[T] = list[T]
                class Generic[T]:
                    type Other[U] = tuple[T, U]
                    def method[U](self, item: U) -> tuple[T, U]:
                        return self.value, item
                def make[T: Later](item: T) -> Alias[T]:
                    return [item]
                class Later:
                    pass
            """), encoding="utf-8")
            expect(0, "type parameter scopes", "bidirectional package exports")
            with planted.open("a", encoding="utf-8") as stream:
                stream.write("print(T)\n")
            expect(1, "type parameters do not leak", "F821: define or import 'T'")
        planted.unlink()
        stub.write_text("", encoding="utf-8")
        expect(1, "missing stub export", "declare public export sample")
        stub.write_text(declaration + "def extra() -> None: ...\n", encoding="utf-8")
        expect(1, "extra stub export", "remove stub-only export extra")
        stub.write_text(declaration + "from cerulion._api import _priv as extra\n", encoding="utf-8")
        expect(1, "aliased stub export", "remove stub-only export extra")
        stub.write_text(declaration + "if True:\n    from cerulion._api import *\n", encoding="utf-8")
        expect(1, "wildcard stub import", "__init__.pyi:1: replace the stub wildcard import")
        stub.write_text("if True:\n    sample, _private = 1, 2\nelse:\n    [extra, _private] = [1, 2]\n",
                        encoding="utf-8")
        expect(1, "conditional and unpacked stub exports", "remove stub-only export extra")
        stub.write_text("if True:\n    sample, _private = 1, 2\nelse:\n    [sample] = [1]\n", encoding="utf-8")
        expect(0, "unpacked stub parity", "bidirectional package exports")
        stub.write_text(declaration, encoding="utf-8")
        init = root / PACKAGE / "__init__.py"
        init.write_text('__all__ = ["sample"]\n__all__.append("extra")\n', encoding="utf-8")
        expect(1, "dynamic exports", "declare exports statically")
        init.write_text('__all__ = ["sample"]\n', encoding="utf-8")
        for generated in ("bx", "venv", "out"):
            third_party = root / "harness" / generated / "dep.py"
            third_party.parent.mkdir(parents=True, exist_ok=True)
            third_party.write_text("try:\n    pass\nexcept:\n    pass\n", encoding="utf-8")
        expect(0, "generated harness environments ignored", "bidirectional package exports")
        expect(2, "missing external tools", "--require-external-tools", "--require-external-tools")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description='Check Python source hygiene')
    parser.add_argument("--require-external-tools", action="store_true")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--root", type=Path, default=ROOT, help=argparse.SUPPRESS)
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    try:
        return self_test() if args.self_test else check(args.root.resolve(), args.require_external_tools)
    except (OSError, ValueError) as exc:
        print(f"check_python_hygiene: cannot run: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
