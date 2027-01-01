"""Offline F821 and F823 checks for the maintained Python sources.

The walk follows lexical scopes and local control flow. It does not infer
values across calls or guess what a dynamic import adds to a namespace.
"""

import ast
import builtins
import io
import re
import sys
import tokenize


PREDEFINED = frozenset(dir(builtins)) | {
    "__name__", "__file__", "__doc__", "__package__", "__spec__", "__loader__",
    "__cached__", "__builtins__", "__annotations__", "__all__", "__path__", "__dict__",
    "__class__", "__qualname__", "__module__", "__slots__", "__conditional_annotations__",
}
COMPREHENSIONS = (ast.ListComp, ast.SetComp, ast.DictComp, ast.GeneratorExp)
MAY_RAISE = (ast.Attribute, ast.Subscript, ast.Call, ast.BinOp, ast.UnaryOp, ast.Compare,
             ast.Import, ast.ImportFrom, ast.Assert, ast.Raise, ast.Await, ast.YieldFrom,
             ast.For, ast.AsyncFor, ast.With, ast.AsyncWith, ast.AugAssign, *COMPREHENSIONS)


def arguments(args):
    return (*args.posonlyargs, *args.args, *args.kwonlyargs,
            *(arg for arg in (args.vararg, args.kwarg) if arg is not None))


def import_name(alias):
    return alias.asname or alias.name.split(".")[0]


def captures(node):
    if isinstance(node, (ast.MatchAs, ast.MatchStar)):
        return (node.name,) if node.name else ()
    if isinstance(node, ast.MatchMapping):
        return (node.rest,) if node.rest else ()
    return ()


def irrefutable(pattern):
    if isinstance(pattern, ast.MatchAs):
        return pattern.pattern is None or irrefutable(pattern.pattern)
    return isinstance(pattern, ast.MatchOr) and any(map(irrefutable, pattern.patterns))


def nonempty_literal(expr):
    if isinstance(expr, (ast.Tuple, ast.List, ast.Set)):
        return any(not isinstance(item, ast.Starred) for item in expr.elts)
    if isinstance(expr, ast.Dict):
        return any(item is not None for item in expr.keys)
    return isinstance(expr, ast.Constant) and isinstance(expr.value, (bytes, str)) and bool(expr.value)


class Bindings(ast.NodeVisitor):
    """Collect lexical declarations without treating nested locals as our own."""

    def __init__(self, kind, scopes, parent=None):
        self.kind, self.scopes, self.parent = kind, scopes, parent
        self.names, self.globals, self.nonlocals = set(), set(), set()
        self.walrus, self.typing_forms = set(), {}
        self.star = False

    def child(self, node, kind):
        child = self.scopes[node] = Bindings(kind, self.scopes, self)
        if hasattr(node, "args"):
            child.names.update(arg.arg for arg in arguments(node.args))
        if kind == "comprehension":
            self.visit(node.generators[0].iter)
            for index, gen in enumerate(node.generators):
                if index:
                    child.visit(gen.iter)
                child.visit(gen.target)
                for condition in gen.ifs:
                    child.visit(condition)
            for item in ((node.key, node.value) if isinstance(node, ast.DictComp) else (node.elt,)):
                child.visit(item)
        else:
            for item in node.body if isinstance(node.body, list) else (node.body,):
                child.visit(item)

    def visit_Name(self, node):
        if isinstance(node.ctx, (ast.Store, ast.Del)):
            self.names.add(node.id)

    def visit_Global(self, node):
        self.globals.update(node.names)

    def visit_Nonlocal(self, node):
        self.nonlocals.update(node.names)

    def visit_Import(self, node):
        for alias in node.names:
            if alias.name == "*":
                self.star = True
            else:
                self.names.add(import_name(alias))

    def visit_ImportFrom(self, node):
        self.visit_Import(node)
        if node.module in ("typing", "typing_extensions") and node.level == 0:
            for alias in node.names:
                if alias.name in ("Annotated", "Literal"):
                    self.typing_forms[import_name(alias)] = alias.name

    def visit_ExceptHandler(self, node):
        if node.name:
            self.names.add(node.name)
        self.generic_visit(node)

    def visit_MatchAs(self, node):
        self.names.update(captures(node))
        self.generic_visit(node)

    visit_MatchStar = visit_MatchAs
    visit_MatchMapping = visit_MatchAs

    def visit_NamedExpr(self, node):
        self.visit(node.value)
        owner = self
        while owner.kind == "comprehension":
            owner.walrus.add(node.target.id)
            owner = owner.parent
        owner.names.add(node.target.id)

    def visit_FunctionDef(self, node):
        self.names.add(node.name)
        for item in node.decorator_list:
            self.visit(item)
        self.visit_Lambda(node)

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_Lambda(self, node):
        self.visit(node.args)
        if returns := getattr(node, "returns", None):
            self.visit(returns)
        self.child(node, "function")

    def visit_ClassDef(self, node):
        self.names.add(node.name)
        for item in (*node.decorator_list, *node.bases, *node.keywords):
            self.visit(item)
        self.child(node, "class")

    def visit_ListComp(self, node):
        self.child(node, "comprehension")

    visit_DictComp = visit_ListComp
    visit_SetComp = visit_ListComp
    visit_GeneratorExp = visit_ListComp


def noqa_lines(data):
    result = {}
    for tok in tokenize.tokenize(io.BytesIO(data).readline):
        if tok.type != tokenize.COMMENT:
            continue
        match = re.search(r"#\s*noqa\b\s*(:)?\s*([^#]*)", tok.string, re.I)
        if match:
            result[tok.start[0]] = (set(re.findall(r"\b[A-Z]+[0-9]+\b", match[2].upper()))
                                    if match[1] else {"F821", "F823"})
    return result


class Names(ast.NodeVisitor):
    """Walk in evaluation order; intersect the locals on paths that can join."""

    def __init__(self, bindings, emit, deferred, parent=None, *, late=False, bound=()):
        self.bindings, self.kind = bindings, bindings.kind
        self.emit, self.deferred, self.parent = emit, deferred, parent
        self.late, self.bound = late, set(bound)
        self.abrupt = []
        self.throws = None

    def visit(self, node):
        if self.throws is not None and self.bound is not None and (
            isinstance(node, MAY_RAISE)
            or isinstance(node, (ast.Tuple, ast.List)) and isinstance(node.ctx, ast.Store)
        ):
            self.throws.append(self.bound.copy())
        return super().visit(node)

    def join(self, *paths):
        live = [path for path in paths if path is not None]
        if not live:
            return None
        return set.intersection(*live) if self.kind in ("function", "comprehension") else set.union(*live)

    def run(self, bound, visit, node):
        previous, self.bound = self.bound, None if bound is None else bound.copy()
        try:
            visit(node)
            return self.bound
        finally:
            self.bound = previous

    def block(self, body):
        for stmt in body:
            self.visit(stmt)

    def fork(self, node, bound):
        return self.run(bound, self.block, node)

    def bind(self, name):
        if self.bound is not None:
            self.bound.add(name)

    def child(self, node, *, parent=None, late=False, bound=()):
        return Names(self.bindings.scopes[node], self.emit, self.deferred, parent or self,
                     late=late, bound=bound)

    def parameters(self, node):
        params = getattr(node, "type_params", ())
        if not params:
            return self
        scope = Bindings("annotation", self.bindings.scopes)
        scope.names.update(param.name for param in params)
        inner = Names(scope, self.emit, self.deferred, self, bound=scope.names)
        for param in params:
            for item in ast.iter_child_nodes(param):
                inner.annotation(item, late=True)
        return inner

    def read(self, name, line, *, typing=False, late=False):
        env = self
        skip_class = False
        while env is not None:
            scope = env.bindings
            if env is self and env.bound is not None and name in env.bound:
                return
            if name in scope.globals and env.kind != "module" and not (env.kind == "class" and skip_class):
                while env.parent is not None:
                    late |= env.late
                    env = env.parent
                continue
            if env.kind in ("function", "comprehension") and name in scope.names and name not in scope.nonlocals:
                if env is self and not late and not typing and env.bound is not None:
                    self.emit(line, "F823", name)
                return
            if env.kind != "class" or not skip_class:
                known = scope.names if late or typing or env.bound is None else env.bound
                if name in known or (env.kind == "module" and scope.star):
                    return
                if env.kind == "class" and name in scope.names and name not in scope.nonlocals:
                    # A class local read before its assignment falls back to globals.
                    while env.parent is not None:
                        late |= env.late
                        env = env.parent
                    continue
            skip_class |= env.kind in ("function", "comprehension", "class")
            late |= env.late
            env = env.parent
        if name not in PREDEFINED:
            self.emit(line, "F821", name)

    def annotation(self, node, *, late=False, typing=False):
        if node is None:
            return

        def check(part, line=None, strings=True):
            if isinstance(part, ast.Name):
                self.read(part.id, line or part.lineno, typing=typing or line is not None, late=late)
            elif isinstance(part, ast.Constant) and strings and isinstance(part.value, str):
                try:
                    expr = ast.parse(part.value, mode="eval").body
                except SyntaxError:
                    return
                check(expr, line or part.lineno)
            elif isinstance(part, ast.Subscript):
                check(part.value, line, strings)
                base = part.value
                name = base.attr if isinstance(base, ast.Attribute) else ""
                if isinstance(base, ast.Name):
                    name, env = base.id, self
                    while env is not None:
                        if name in env.bindings.names:
                            name = env.bindings.typing_forms.get(name, name)
                            break
                        env = env.parent
                if name == "Annotated" and isinstance(part.slice, ast.Tuple):
                    check(part.slice.elts[0], line, strings)
                    for item in part.slice.elts[1:]:
                        check(item, line, False)
                else:
                    check(part.slice, line, strings and name != "Literal")
            else:
                for item in ast.iter_child_nodes(part):
                    check(item, line, strings)

        check(node)

    def visit_Name(self, node):
        if isinstance(node.ctx, (ast.Load, ast.Del)):
            self.read(node.id, node.lineno)
        if isinstance(node.ctx, ast.Store):
            self.bind(node.id)
        if isinstance(node.ctx, ast.Del) and self.bound is not None:
            self.bound.discard(node.id)

    def visit_Import(self, node):
        for alias in node.names:
            if alias.name != "*":
                self.bind(import_name(alias))

    visit_ImportFrom = visit_Import

    def visit_Assign(self, node):
        self.visit(node.value)
        for target in node.targets:
            self.visit(target)

    def visit_AnnAssign(self, node):
        if node.value is not None:
            self.visit(node.value)
            self.visit(node.target)
        elif not isinstance(node.target, ast.Name):
            self.visit(node.target)
        self.annotation(node.annotation, late=self.deferred, typing=self.kind == "function")

    def visit_AugAssign(self, node):
        if isinstance(node.target, ast.Name):
            self.read(node.target.id, node.target.lineno)
            self.visit(node.value)
            self.bind(node.target.id)
        else:
            self.visit(node.target)
            self.visit(node.value)

    def visit_NamedExpr(self, node):
        self.visit(node.value)
        self.bind(node.target.id)

    def visit_TypeAlias(self, node):
        self.bind(node.name.id)
        self.parameters(node).annotation(node.value, late=True)

    def visit_FunctionDef(self, node):
        for expr in node.decorator_list:
            self.visit(expr)
        signature = self.parameters(node)
        args = arguments(node.args)
        for expr in (*node.args.defaults, *node.args.kw_defaults):
            if expr is not None:
                self.visit(expr)
        for arg in args:
            signature.annotation(arg.annotation, late=self.deferred)
        signature.annotation(node.returns, late=self.deferred)
        self.bind(node.name)
        self.child(node, parent=signature, late=True, bound=(arg.arg for arg in args)).block(node.body)

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_Lambda(self, node):
        for expr in (*node.args.defaults, *node.args.kw_defaults):
            if expr is not None:
                self.visit(expr)
        self.child(node, late=True, bound=(arg.arg for arg in arguments(node.args))).visit(node.body)

    def visit_ClassDef(self, node):
        for expr in node.decorator_list:
            self.visit(expr)
        header = self.parameters(node)
        for expr in (*node.bases, *node.keywords):
            header.visit(expr)
        self.child(node, parent=header).block(node.body)
        self.bind(node.name)

    def visit_ListComp(self, node):
        self.visit(node.generators[0].iter)
        initial = self.bound
        inner = self.child(node, late=isinstance(node, ast.GeneratorExp))
        guaranteed = True
        for index, gen in enumerate(node.generators):
            guaranteed &= nonempty_literal(gen.iter)
            if index:
                inner.visit(gen.iter)
            inner.visit(gen.target)
            for condition in gen.ifs:
                yes, no = inner.condition(condition)
                guaranteed &= no is None
                inner.bound = yes
        for item in ((node.key, node.value) if isinstance(node, ast.DictComp) else (node.elt,)):
            inner.visit(item)
        if not isinstance(node, ast.GeneratorExp) and initial is not None and inner.bound is not None:
            written = inner.bound & inner.bindings.walrus
            self.bound = initial | written if guaranteed else self.join(initial, initial | written)

    visit_DictComp = visit_ListComp
    visit_SetComp = visit_ListComp
    visit_GeneratorExp = visit_ListComp

    def visit_Dict(self, node):
        for key, value in zip(node.keys, node.values):
            if key is not None:
                self.visit(key)
            self.visit(value)

    def condition(self, expr):
        if isinstance(expr, ast.BoolOp):
            is_and = isinstance(expr.op, ast.And)
            continuing, done = self.bound, []
            for item in expr.values:
                self.bound = continuing
                yes, no = self.condition(item)
                continuing, exiting = (yes, no) if is_and else (no, yes)
                done.append(exiting)
            return (continuing, self.join(*done)) if is_and else (self.join(*done), continuing)
        if isinstance(expr, ast.UnaryOp) and isinstance(expr.op, ast.Not):
            yes, no = self.condition(expr.operand)
            return no, yes
        if isinstance(expr, ast.NamedExpr):
            yes, no = self.condition(expr.value)
            name = {expr.target.id}
            return tuple(path | name if path is not None else None for path in (yes, no))
        self.visit(expr)
        if isinstance(expr, ast.Constant):
            return (self.bound, None) if expr.value else (None, self.bound)
        return self.bound, self.bound

    def visit_BoolOp(self, node):
        self.bound = self.join(*self.condition(node))

    def visit_Compare(self, node):
        self.visit(node.left)
        paths = []
        for expr in node.comparators:
            self.visit(expr)
            paths.append(self.bound.copy() if self.bound is not None else None)
        self.bound = self.join(*paths)

    def visit_If(self, node):
        yes, no = self.condition(node.test)
        self.bound = self.join(self.fork(node.body, yes), self.fork(node.orelse, no))

    def visit_IfExp(self, node):
        yes, no = self.condition(node.test)
        self.bound = self.join(self.run(yes, self.visit, node.body), self.run(no, self.visit, node.orelse))

    def visit_Assert(self, node):
        yes, no = self.condition(node.test)
        if node.msg is not None:
            self.run(no, self.visit, node.msg)
        self.bound = yes

    def visit_With(self, node):
        for item in node.items:
            self.visit(item.context_expr)
            if item.optional_vars is not None:
                self.visit(item.optional_vars)
        self.block(node.body)

    visit_AsyncWith = visit_With

    def exit(self, kind):
        if self.bound is not None:
            self.abrupt.append((kind, self.bound))
            self.bound = None

    def visit_Break(self, node):
        self.exit("break")

    def visit_Continue(self, node):
        self.exit("continue")

    def visit_Return(self, node):
        self.generic_visit(node)
        self.exit("return")

    def visit_Raise(self, node):
        self.generic_visit(node)
        self.bound = None

    def loop(self, node, start, exhausted, *, may_skip=True):
        first = len(self.abrupt)
        normal = self.fork(node.body, start)
        breaks, repeats = [], [normal]
        for kind, state in self.abrupt[first:]:
            if kind == "break":
                breaks.append(state)
            elif kind == "continue":
                repeats.append(state)
        self.abrupt[first:] = [(kind, state) for kind, state in self.abrupt[first:]
                               if kind not in ("break", "continue")]
        if exhausted is not None:
            exhausted = self.join(exhausted if may_skip else None, *repeats)
        self.bound = self.join(self.fork(node.orelse, exhausted), *breaks)

    def visit_For(self, node):
        self.visit(node.iter)
        self.loop(node, self.run(self.bound, self.visit, node.target), self.bound,
                  may_skip=not nonempty_literal(node.iter))

    visit_AsyncFor = visit_For

    def visit_While(self, node):
        self.loop(node, *self.condition(node.test))

    def visit_Try(self, node):
        first = len(self.abrupt)
        outer_throws, self.throws = self.throws, []
        normal = self.fork(node.body, self.bound)
        failed = self.join(*self.throws)
        self.throws = [failed] if failed is not None else []
        if node.handlers:
            # A typed handler might not catch the exception.
            if any(handler.type is None for handler in node.handlers):
                self.throws.clear()
        paths = [self.fork(node.orelse, normal)]
        paths.extend(self.run(failed, self.visit, handler) for handler in node.handlers)
        self.bound = self.join(*paths)
        raised, self.throws = self.join(*self.throws), outer_throws
        if node.finalbody:
            exits = self.abrupt[first:]
            del self.abrupt[first:]
            self.block(node.finalbody)
            for kind in ("break", "continue", "return"):
                state = self.join(*(state for exit_kind, state in exits if exit_kind == kind))
                aftermath = self.fork(node.finalbody, state) if state is not None else None
                if aftermath is not None:
                    self.abrupt.append((kind, aftermath))
            if raised is not None:
                raised = self.fork(node.finalbody, raised)
        if raised is not None and outer_throws is not None:
            outer_throws.append(raised)

    visit_TryStar = visit_Try

    def visit_ExceptHandler(self, node):
        if node.type is not None:
            self.visit(node.type)
        first = len(self.abrupt)
        first_throw = len(self.throws) if self.throws is not None else 0
        if node.name:
            self.bind(node.name)
        self.block(node.body)
        if node.name:
            if self.bound is not None:
                self.bound.discard(node.name)
            for _, state in self.abrupt[first:]:
                state.discard(node.name)
            if self.throws is not None:
                for state in self.throws[first_throw:]:
                    state.discard(node.name)

    def visit_Match(self, node):
        self.visit(node.subject)
        remaining, paths = self.bound, []
        for case in node.cases:
            self.bound = remaining.copy() if remaining is not None else None
            self.visit(case.pattern)
            for part in ast.walk(case.pattern):
                for name in captures(part):
                    self.bind(name)
            if irrefutable(case.pattern):
                remaining = None
            if case.guard is not None:
                self.bound, failed = self.condition(case.guard)
                remaining = self.join(remaining, failed)
            paths.append(self.fork(case.body, self.bound))
        self.bound = self.join(remaining, *paths)


def check_names(tree, data):
    scopes = {}
    module = Bindings("module", scopes)
    module.visit(tree)
    # An explicit global store can supply a name to a separate function.
    for scope in scopes.values():
        module.names.update(scope.names & scope.globals)
    deferred = sys.version_info >= (3, 14) or any(
        isinstance(node, ast.ImportFrom) and node.module == "__future__"
        and any(alias.name == "annotations" for alias in node.names)
        for node in tree.body
    )
    suppressions, findings = noqa_lines(data), set()

    def emit(line, code, name):
        if code not in suppressions.get(line, ()):
            findings.add((line, code, name))

    Names(module, emit, deferred).visit(tree)
    return sorted(findings)
