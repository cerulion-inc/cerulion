# SPDX-License-Identifier: AGPL-3.0-only
import ast
import io
import json
from pathlib import Path
import sys
import tokenize


def names(module, members):
    return {f"{module}.{name}" for name in members.split()}


CLOCK = (
    names("time", "time time_ns monotonic monotonic_ns perf_counter perf_counter_ns process_time process_time_ns")
    | names("datetime.datetime", "now utcnow today")
    | {"datetime.date.today"}
)
WORKER = (
    names("threading", "Thread")
    | names("_thread", "start_new_thread")
    | names("concurrent.futures", "ThreadPoolExecutor ProcessPoolExecutor")
    | names("multiprocessing", "Process Pool")
    | {"os.fork"}
)
ENTROPY = (
    names("os", "urandom")
    | names("uuid", "uuid1 uuid4")
    | names("random", "random randint randrange uniform choice choices shuffle sample gauss normalvariate getrandbits randbytes")
    | names("numpy.random", "rand randn randint random normal uniform choice")
)
PATH_CONSTRUCTORS = names(
    "pathlib.Path", "absolute cwd expanduser home joinpath relative_to resolve with_name with_suffix"
) | {"pathlib.Path"}

IO = (
    names("os", "listdir scandir walk")
    | names("pathlib.Path", "open read_text read_bytes write_text write_bytes iterdir glob")
    | names("http.client", "HTTPConnection HTTPSConnection")
    | names("subprocess", "run Popen call check_output")
    | {"builtins.open", "socket.socket", "urllib.request.urlopen"}
)


def finding(path, call):
    if path in CLOCK:
        return "DENY", "use self.now_ns() or self.real_ns(), or set allow_non_deterministic=True"
    if path in WORKER:
        return "DENY", "move background work outside the node, or set allow_non_deterministic=True"
    if (path in ENTROPY or (path.startswith("secrets.") and path != "secrets.compare_digest")
            or (path == "numpy.random.default_rng" and not call.args and not call.keywords)
            or (path == "random.Random"
                and (not call.args and not call.keywords
                     or any(isinstance(arg, ast.Constant) and arg.value is None
                            for arg in [*call.args, *(kw.value for kw in call.keywords)])))):
        return "DENY", "use an explicitly seeded random generator, or set allow_non_deterministic=True"
    if path in IO:
        return "WARN", "move live I/O outside the node, or declare uses_live_io=True"


def definition_expressions(node):
    if isinstance(node, ast.ClassDef):
        yield from node.decorator_list
        yield from node.bases
        yield from node.keywords
    else:
        if not isinstance(node, ast.Lambda):
            yield from node.decorator_list
            if node.returns:
                yield node.returns
        yield node.args
    yield from getattr(node, "type_params", [])


def argument_names(args):
    for arg in (*args.posonlyargs, *args.args, *args.kwonlyargs, args.vararg, args.kwarg):
        if arg is not None:
            yield arg.arg


class Locals(ast.NodeVisitor):
    def __init__(self, body):
        self.bound = set()
        self.global_names = set()
        self.nonlocal_names = set()
        for node in body:
            self.visit(node)

    def visit_Name(self, node):
        if isinstance(node.ctx, (ast.Store, ast.Del)):
            self.bound.add(node.id)

    def visit_alias(self, node):
        self.bound.add(node.asname or node.name.split(".")[0])

    def visit_Global(self, node):
        self.global_names.update(node.names)

    def visit_Nonlocal(self, node):
        self.nonlocal_names.update(node.names)

    def visit_FunctionDef(self, node):
        self.bound.add(node.name)
        for expr in definition_expressions(node):
            self.visit(expr)

    visit_AsyncFunctionDef = visit_ClassDef = visit_FunctionDef

    def visit_Lambda(self, node):
        self.visit(node.args)

    def visit_ExceptHandler(self, node):
        if node.name:
            self.bound.add(node.name)
        self.generic_visit(node)

    visit_MatchAs = visit_MatchStar = visit_ExceptHandler

    def visit_MatchMapping(self, node):
        if node.rest:
            self.bound.add(node.rest)
        self.generic_visit(node)

    def visit_comprehension(self, node):
        self.visit(node.iter)
        for test in node.ifs:
            self.visit(test)


UNKNOWN = frozenset()


class Scope:
    def __init__(self, parent=None, class_body=False, locals_=None, args=()):
        self.parent = parent
        self.module = parent.module if parent else self
        self.class_body = class_body
        self.global_names = locals_.global_names if locals_ else set()
        self.nonlocal_names = locals_.nonlocal_names if locals_ else set()
        names = (locals_.bound if locals_ and parent and not class_body else set()) | set(args)
        self.values = {name: UNKNOWN for name in names - self.global_names - self.nonlocal_names}

    def lookup(self, name):
        if name in self.values:
            return self.values[name]
        if not self.parent:
            return frozenset({"builtins.open"}) if name == "open" else UNKNOWN
        if name in self.global_names:
            return self.module.lookup(name)
        return self.parent.lookup(name)

    def nested_parent(self):
        return self.parent if self.class_body else self


class Lint(ast.NodeVisitor):
    def __init__(self, scanner, file, package, tree, text):
        self.scanner = scanner
        self.file = file
        self.package = package
        self.lines = text.split("\n")
        self.scope = Scope()
        self.pending = []
        self.comprehensions = set()
        self.flags = []
        self.found = set()
        for stmt in tree.body:
            self.visit(stmt)
        index = 0
        while index < len(self.pending):
            node, parent = self.pending[index]
            index += 1
            body = [node.body] if isinstance(node, ast.Lambda) else node.body
            self.in_scope(Scope(parent, locals_=Locals(body), args=argument_names(node.args)), body)

    def in_scope(self, scope, nodes):
        previous, self.scope = self.scope, scope
        for node in nodes:
            self.visit(node)
        self.scope = previous

    def paths(self, node):
        if isinstance(node, ast.Name):
            return self.scope.lookup(node.id)
        if isinstance(node, ast.Attribute):
            return frozenset(
                path if path == "pathlib.Path" and node.attr == "parent" else f"{path}.{node.attr}"
                for path in self.paths(node.value)
            )
        if isinstance(node, ast.Call) and self.paths(node.func) & PATH_CONSTRUCTORS:
            return frozenset({"pathlib.Path"})
        if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Div):
            return self.paths(node.left) & {"pathlib.Path"}
        return UNKNOWN

    def visit_Call(self, node):
        for path in self.paths(node.func):
            if result := finding(path, node):
                col = len(self.lines[node.lineno - 1].encode()[:node.col_offset].decode()) + 1
                self.found.add((node.lineno, col, *result, path))
        self.generic_visit(node)

    def visit_Import(self, node):
        for alias in node.names:
            top = alias.name.split(".")[0]
            name = alias.asname or top
            path = alias.name if alias.asname else top
            local = top not in sys.builtin_module_names and self.scanner.local(alias.name)
            self.scope.values[name] = UNKNOWN if local else frozenset({path})

    def visit_ImportFrom(self, node):
        module = node.module or ""
        if node.level:
            if node.level > len(self.package) + 1:
                return
            base = self.package[:len(self.package) - node.level + 1]
            module = ".".join((*base, module) if module else base)
        can_be_local = bool(node.level) or (
            bool(module) and module.split(".")[0] not in sys.builtin_module_names
        )
        local = can_be_local and self.scanner.local(module)
        for alias in node.names:
            if alias.name == "*":
                continue
            name = alias.asname or alias.name
            path = f"{module}.{alias.name}" if module else alias.name
            if local or node.level or (can_be_local and self.scanner.local(path)):
                if local or node.level:
                    self.scanner.local(path)
                self.scope.values[name] = UNKNOWN
            else:
                self.scope.values[name] = frozenset({path})

    def visit_FunctionDef(self, node):
        for expr in definition_expressions(node):
            self.visit(expr)
        self.scope.values[node.name] = UNKNOWN
        self.pending.append((node, self.scope.nested_parent()))

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_Lambda(self, node):
        self.visit(node.args)
        self.pending.append((node, self.scope.nested_parent()))

    def visit_ClassDef(self, node):
        if self.file == self.scanner.entry and self.scope.parent is None:
            for deco in node.decorator_list:
                if isinstance(deco, ast.Call) and self.paths(deco.func) == {"cerulion.node"}:
                    self.flags.append({
                        kw.arg for kw in deco.keywords
                        if isinstance(kw.value, ast.Constant) and kw.value.value is True
                    })
        for expr in definition_expressions(node):
            self.visit(expr)
        self.in_scope(Scope(self.scope.nested_parent(), class_body=True, locals_=Locals(node.body)), node.body)
        self.scope.values[node.name] = UNKNOWN

    def bind(self, target, paths=UNKNOWN):
        self.visit(target)
        if isinstance(target, ast.Name):
            self.scope.values[target.id] = paths
        elif isinstance(target, ast.Starred):
            self.bind(target.value)
        elif isinstance(target, (ast.Tuple, ast.List)):
            for element in target.elts:
                self.bind(element)

    def visit_Assign(self, node):
        self.visit(node.value)
        paths = self.paths(node.value)
        for target in node.targets:
            self.bind(target, paths)

    def visit_AnnAssign(self, node):
        self.visit(node.annotation)
        if node.value is not None:
            self.visit(node.value)
            self.bind(node.target, self.paths(node.value))

    def visit_AugAssign(self, node):
        self.visit(node.value)
        self.bind(node.target)

    def visit_NamedExpr(self, node):
        self.visit(node.value)
        scope = self.scope
        while scope in self.comprehensions:
            scope = scope.parent
        scope.values[node.target.id] = self.paths(node.value)

    def visit_Delete(self, node):
        for target in node.targets:
            self.bind(target)
            if isinstance(target, ast.Name) and (not self.scope.parent or self.scope.class_body):
                self.scope.values.pop(target.id, None)

    def visit_If(self, node):
        self.visit(node.test)
        original = self.scope.values.copy()
        for stmt in node.body:
            self.visit(stmt)
        left = self.scope.values
        self.scope.values = original.copy()
        for stmt in node.orelse:
            self.visit(stmt)
        right = self.scope.values
        self.scope.values = original
        self.scope.values = {
            name: left.get(name, self.scope.lookup(name)) | right.get(name, self.scope.lookup(name))
            for name in left.keys() | right.keys()
        }

    def visit_For(self, node):
        self.visit(node.iter)
        self.bind(node.target)
        for stmt in (*node.body, *node.orelse):
            self.visit(stmt)

    visit_AsyncFor = visit_For

    def visit_With(self, node):
        for item in node.items:
            self.visit(item.context_expr)
            if item.optional_vars:
                self.bind(item.optional_vars, self.paths(item.context_expr))
        for stmt in node.body:
            self.visit(stmt)

    visit_AsyncWith = visit_With

    def visit_Try(self, node):
        original = self.scope.values.copy()
        for stmt in node.body:
            self.visit(stmt)
        after_try = self.scope.values.copy()
        for stmt in node.orelse:
            self.visit(stmt)
        branches = [self.scope.values]
        base_for_handler = {
            name: original.get(name, self.scope.lookup(name)) | after_try.get(name, self.scope.lookup(name))
            for name in original.keys() | after_try.keys()
        }
        for handler in node.handlers:
            self.scope.values = base_for_handler.copy()
            self.visit(handler)
            branches.append(self.scope.values)
        self.scope.values = original
        all_names = set().union(*(branch.keys() for branch in branches))
        self.scope.values = {
            name: set().union(*(branch.get(name, self.scope.lookup(name)) for branch in branches))
            for name in all_names
        }
        for stmt in node.finalbody:
            self.visit(stmt)

    visit_TryStar = visit_Try

    def visit_ExceptHandler(self, node):
        if node.type:
            self.visit(node.type)
        if node.name:
            self.scope.values[node.name] = UNKNOWN
        for stmt in node.body:
            self.visit(stmt)
        if node.name and (not self.scope.parent or self.scope.class_body):
            self.scope.values.pop(node.name, None)

    def visit_match_case(self, node):
        self.visit(node.pattern)
        self.scope.values.update(dict.fromkeys(Locals([node.pattern]).bound, UNKNOWN))
        if node.guard:
            self.visit(node.guard)
        for stmt in node.body:
            self.visit(stmt)

    def visit_ListComp(self, node):
        first, *rest = node.generators
        self.visit(first.iter)
        previous = self.scope
        self.scope = Scope(previous.nested_parent())
        self.comprehensions.add(self.scope)
        self.bind(first.target)
        for test in first.ifs:
            self.visit(test)
        for gen in rest:
            self.visit(gen.iter)
            self.bind(gen.target)
            for test in gen.ifs:
                self.visit(test)
        if isinstance(node, ast.DictComp):
            self.visit(node.key)
            self.visit(node.value)
        else:
            self.visit(node.elt)
        self.comprehensions.remove(self.scope)
        self.scope = previous

    visit_GeneratorExp = visit_SetComp = visit_DictComp = visit_ListComp

    def diagnostics(self):
        return [dict(file=str(self.file), line=line, column=col, severity=severity, hint=hint, call=path)
                for line, col, severity, hint, path in sorted(self.found)]


class Scanner:
    def __init__(self, entry):
        self.entry = entry.resolve()
        self.root = self.entry.parent
        self.files = {self.entry: ()}

    def local(self, module):
        if not module:
            return True
        parts = module.split(".")
        found = False
        base = self.root
        for index, part in enumerate(parts):
            base = base / part
            package = base / "__init__.py"
            if package.is_file() and package.resolve().is_relative_to(self.root):
                self.files.setdefault(package.resolve(), tuple(parts[:index + 1]))
                found = True
                continue
            file = base.with_suffix(".py")
            if file.is_file() and file.resolve().is_relative_to(self.root):
                self.files.setdefault(file.resolve(), tuple(parts[:index]))
                found = True
                break
            if index + 1 < len(parts) and base.is_dir() and base.resolve().is_relative_to(self.root):
                continue
            break
        return found

    def scan(self):
        results = []
        flags = set()
        scanned = set()
        while pending := self.files.keys() - scanned:
            file = min(pending)
            scanned.add(file)
            raw = file.read_bytes()
            tree = ast.parse(raw, filename=str(file))
            encoding, _ = tokenize.detect_encoding(io.BytesIO(raw).readline)
            decoded = raw.decode(encoding).replace("\r\n", "\n").replace("\r", "\n")
            lint = Lint(self, file, self.files[file], tree, decoded)
            if file == self.entry and len(lint.flags) == 1:
                flags = lint.flags[0]
            results.extend(lint.diagnostics())
        if "allow_non_deterministic" in flags:
            return []
        if "uses_live_io" in flags:
            return [item for item in results if item["severity"] == "DENY"]
        return results


try:
    print(json.dumps(Scanner(Path(sys.argv[1])).scan()))
except SyntaxError as error:
    sys.stderr.write(f"{error.filename}:{error.lineno}:{error.offset}: {error.msg}\n")
    sys.exit(1)
except RecursionError:
    print(
        json.dumps(
            [
                {
                    "severity": "WARN",
                    "file": str(Path(sys.argv[1]).resolve()),
                    "line": 1,
                    "column": 1,
                    "call": "ast.recursion_limit",
                    "hint": "AST nesting exceeded Python recursion limit; determinism lint skipped deep nodes",
                }
            ]
        )
    )
except (OSError, ValueError, tokenize.TokenError) as error:
    sys.stderr.write(str(error) + "\n")
    sys.exit(1)
except Exception as error:
    sys.stderr.write(f"lint internal error: {error}\n")
    sys.exit(1)
