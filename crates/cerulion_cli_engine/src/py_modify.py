# SPDX-License-Identifier: AGPL-3.0-only
import ast
import json
import sys
import tokenize


class Source:
    def __init__(self, raw, path):
        self.path = path
        lines = iter(raw.splitlines(keepends=True))
        encoding, _ = tokenize.detect_encoding(lambda: next(lines, b""))
        if encoding not in {"utf-8", "utf-8-sig"}:
            raise ValueError("node modify requires UTF-8 source")
        self.bom = b"\xef\xbb\xbf" if raw.startswith(b"\xef\xbb\xbf") else b""
        self.raw = raw[len(self.bom):]
        crlf_count = self.raw.count(b"\r\n")
        if self.raw.count(b"\r") != crlf_count:
            raise ValueError("node modify requires LF or CRLF line endings")
        self.lines = self.raw.decode("utf-8").split("\n")
        self.starts = [0]
        for line in self.raw.split(b"\n"):
            self.starts.append(self.starts[-1] + len(line) + 1)
        lf_only_count = self.raw.count(b"\n") - crlf_count
        self.newline = b"\r\n" if crlf_count > lf_only_count else b"\n"
        self.tree = ast.parse(raw, path)
        lines = iter(line + "\n" for line in self.lines)
        self.tokens = [
            (self.offset(token.start), self.offset(token.end), token.string)
            for token in tokenize.generate_tokens(lambda: next(lines, ""))
            if token.type not in {
                tokenize.COMMENT, tokenize.NL, tokenize.NEWLINE, tokenize.INDENT,
                tokenize.DEDENT, tokenize.ENDMARKER,
            }
        ]
        self.edits = []

    def offset(self, position):
        row, col = position
        return self.starts[row - 1] + len(self.lines[row - 1][:col].encode("utf-8"))

    def start(self, node):
        return self.starts[node.lineno - 1] + node.col_offset

    def end(self, node):
        return self.starts[node.end_lineno - 1] + node.end_col_offset

    def tokens_between(self, start, end):
        return [(a, b, token) for a, b, token in self.tokens if start <= a < end]

    def edit(self, start, end, text):
        self.edits.append((start, end, text.encode("utf-8")))

    def finish(self):
        cursor = 0
        parts = [self.bom]
        for start, end, replacement in sorted(self.edits, key=lambda edit: edit[:2]):
            if start < cursor:
                raise ValueError("source edits overlap; edit the declaration by hand")
            parts.extend((self.raw[cursor:start], replacement))
            cursor = end
        parts.append(self.raw[cursor:])
        updated = b"".join(parts)
        ast.parse(updated, self.path)
        return updated

    def call_tokens(self, call):
        tokens = self.tokens_between(self.end(call.func), self.end(call))
        first = next(i for i, (_, _, token) in enumerate(tokens) if token == "(")
        return tokens[first:]

    def append_arg(self, call, arg):
        opening, *args, _ = self.call_tokens(call)
        if not args:
            self.edit(opening[1], opening[1], arg)
        else:
            last = args[-2] if args[-1][2] == "," else args[-1]
            self.edit(last[1], last[1], ", " + arg)

    def replace_value(self, node, value):
        start, end = self.start(node), self.end(node)
        if b"\n" not in self.raw[start:end]:
            self.edit(start, end, value)
        else:
            for i, (a, b, _) in enumerate(self.tokens_between(start, end)):
                self.edit(a, b, "" if i else value)

    def remove_kwarg(self, call, keyword):
        start = self.start(keyword)
        tokens = self.call_tokens(call)
        i = next(i for i, (a, _, _) in enumerate(tokens) if a == start)
        depth = 0
        arg_tokens = []
        for a, b, token in tokens[i:]:
            if depth == 0 and token in {")", ","}:
                break
            depth += (token in {"(", "[", "{"}) - (token in {")", "]", "}"})
            arg_tokens.append((a, b))
        end = arg_tokens[-1][1]
        if token == ",":
            end = b
            while end < len(self.raw) and self.raw[end:end + 1] in {b" ", b"\t"}:
                end += 1
            arg_tokens.append((a, end))
        elif tokens[i - 1][2] == "," and not self.raw[tokens[i - 1][1]:start].strip(b" \t"):
            start = tokens[i - 1][0]
            arg_tokens.insert(0, tokens[i - 1][:2])
        if b"\n" not in self.raw[start:end]:
            self.edit(start, end, "")
        else:
            for left, right in arg_tokens:
                self.edit(left, right, "")

    def after_line(self, node):
        line_end = min(self.starts[node.end_lineno], len(self.raw))
        if self.tokens_between(self.end(node), line_end):
            raise ValueError(
                "cannot insert port after a multi-statement line; put each port on its own line"
            )
        return line_end

    def insert_lines(self, anchor, lines):
        newline = self.newline.decode()
        prefix = newline if anchor and self.raw[anchor - 1:anchor] != b"\n" else ""
        self.edit(anchor, anchor, prefix + newline.join(lines) + newline)


def call_name(expr, modules, direct):
    if isinstance(expr, ast.Attribute) and isinstance(expr.value, ast.Name):
        return expr.attr if expr.value.id in modules else None
    if isinstance(expr, ast.Name):
        return direct.get(expr.id)
    return None


def args_of(call, description):
    kwargs = {kw.arg: kw for kw in call.keywords}
    if None in kwargs or any(isinstance(a, ast.Starred) for a in call.args):
        raise ValueError(f"{description} uses *args or **kwargs; edit it by hand")
    if len(kwargs) != len(call.keywords):
        raise ValueError(f"{description} has duplicate keyword arguments")
    return kwargs


def literal(value, types, name):
    if not isinstance(value, ast.Constant) or type(value.value) not in types:
        raise ValueError(f"{name} must be a literal; edit the declaration by hand")
    return value.value


def py_value(value):
    return json.dumps(value, ensure_ascii=False) if isinstance(value, str) else repr(value)


_BINDING_NODES = tuple(
    cls
    for cls in (
        getattr(ast, "MatchAs", None),
        getattr(ast, "MatchStar", None),
        ast.ExceptHandler,
    )
    if cls is not None
)
_MATCH_MAPPING = getattr(ast, "MatchMapping", None)


def class_bindings(nodes):
    for node in nodes:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
            yield node.name
        elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Store):
            yield node.id
        elif isinstance(node, ast.alias):
            yield node.asname or node.name.split(".")[0]
        elif isinstance(node, _BINDING_NODES) and node.name:
            yield node.name
            yield from class_bindings(ast.iter_child_nodes(node))
        elif _MATCH_MAPPING is not None and isinstance(node, _MATCH_MAPPING) and node.rest:
            yield node.rest
            yield from class_bindings(ast.iter_child_nodes(node))
        else:
            yield from class_bindings(ast.iter_child_nodes(node))


def find_node(tree):
    modules = {"cerulion"}
    direct = {"node": "node"}
    for stmt in tree.body:
        if isinstance(stmt, ast.Import):
            modules.update(a.asname or a.name for a in stmt.names if a.name == "cerulion")
        elif isinstance(stmt, ast.ImportFrom) and not stmt.level and stmt.module == "cerulion":
            direct.update((a.asname or a.name, a.name) for a in stmt.names)
    candidates = []
    for cls in (item for item in ast.walk(tree) if isinstance(item, ast.ClassDef)):
        for deco in cls.decorator_list:
            if isinstance(deco, ast.Call) and call_name(deco.func, modules, direct) == "node":
                candidates.append((cls, deco))
            elif any(call_name(part, modules, direct) == "node" for part in ast.walk(deco)):
                raise ValueError("computed @cerulion.node decorator; edit it by hand")
    if len(candidates) != 1 or candidates[0][0] not in tree.body:
        raise ValueError("expected one top-level @cerulion.node(...) or @node(...) class")
    (cls, deco), = candidates
    preceding = tree.body[:tree.body.index(cls)]
    binding = deco.func.id if isinstance(deco.func, ast.Name) else deco.func.value.id
    imports = [
        a for stmt in preceding
        if (isinstance(stmt, ast.Import)
            or (isinstance(stmt, ast.ImportFrom) and not stmt.level and stmt.module == "cerulion"))
        for a in stmt.names
        if (a.asname or a.name) == binding
        and a.name == ("node" if isinstance(deco.func, ast.Name) else "cerulion")
    ]
    if list(class_bindings(preceding)).count(binding) != len(imports) or len(imports) > 1:
        raise ValueError("ambiguous @cerulion.node binding; edit the decorator by hand")
    return cls, deco, modules, direct


POLICY_TYPES = {
    "period_ms": (int, type(None)),
    "sync_window_ms": (int, type(None)),
    "trigger": (str, type(None)),
    "unbounded_sync": (bool,),
    "external": (bool,),
}
SYNC = {"sync_window_ms", "unbounded_sync"}


def policy_of(call, kwargs):
    if len(call.args) > 1 or (call.args and "period_ms" in kwargs):
        raise ValueError("ambiguous @cerulion.node policy arguments")
    nodes = {key: kw.value for key, kw in kwargs.items() if key in POLICY_TYPES}
    if call.args:
        nodes["period_ms"] = call.args[0]
    active = []
    for key, node in nodes.items():
        value = literal(node, POLICY_TYPES[key], key)
        if type(value) is int and value < 1:
            raise ValueError(f"{key} must be a positive integer")
        if value is not False and value is not None:
            active.append((key, value))
    if len(active) > 1:
        raise ValueError("more than one policy in @cerulion.node")
    return nodes, active[0] if active else (None, None)


def choose_policy(request, current):
    key, _ = current
    if request == "clear_trigger":
        return current if key in {"period_ms", "external"} else ("period_ms", 100)
    if request == "disable_external":
        return ("period_ms", 100) if key == "external" else current
    if not request:
        return current
    (key, value), = request.items()
    if key == "data_trigger":
        return "trigger", value["input_name"]
    return key, value


def edit_policy(source, call, kwargs, nodes, current, desired):
    key, value = desired
    if current == desired:
        return
    old, _ = current
    if key in nodes:
        source.replace_value(nodes[key], py_value(value))
        if old is None or old == key:
            return
        if old in kwargs:
            source.remove_kwarg(call, kwargs[old])
        else:
            source.replace_value(nodes[old], "None")
    elif old in kwargs:
        offset = source.start(kwargs[old])
        source.edit(offset, offset + len(old), key)
        source.replace_value(nodes[old], py_value(value))
    elif old is not None:
        opening = source.call_tokens(call)[0]
        source.edit(opening[1], opening[1], key + "=")
        source.replace_value(nodes[old], py_value(value))
    else:
        source.append_arg(call, f"{key}={py_value(value)}")


def identify_ports(cls, modules, direct):
    ports = {}
    for stmt in cls.body:
        if not isinstance(stmt, (ast.Assign, ast.AnnAssign)) or stmt.value is None:
            continue
        call = stmt.value
        kind = call_name(call.func, modules, direct) if isinstance(call, ast.Call) else None
        if kind not in {"input", "output"}:
            continue
        targets = stmt.targets if isinstance(stmt, ast.Assign) else [stmt.target]
        if len(targets) != 1 or not isinstance(targets[0], ast.Name):
            raise ValueError("computed port assignment; edit it by hand")
        name = targets[0].id
        if name in ports:
            raise ValueError(f"duplicate port name '{name}'")
        kwargs = args_of(call, f"port '{name}'")
        trigger = kwargs.get("trigger")
        accumulate = kwargs.get("accumulate")
        marked = trigger is not None and literal(trigger.value, (bool,), f"{name}.trigger")
        eligible = kind == "input" and (
            accumulate is None or not literal(accumulate.value, (bool,), f"{name}.accumulate")
        )
        ports[name] = (stmt, call, trigger, marked, eligible)
    return ports


def importable(name):
    if not name.isascii() or not name.isidentifier():
        return False
    try:
        ast.parse(f"from {name} import {name}")
    except SyntaxError:
        return False
    return True


def insert_ports(source, cls, ports, bound, by_kind, marked, modules):
    imports = {}
    preceding = source.tree.body[:source.tree.body.index(cls)]
    writes = list(class_bindings(source.tree.body))
    used = set(writes) | {node.id for node in ast.walk(source.tree) if isinstance(node, ast.Name)}
    cerulion = next((name for stmt in preceding if isinstance(stmt, ast.Import)
                     for a in stmt.names if a.name == "cerulion"
                     if (name := a.asname or a.name) in modules and name not in bound
                     and writes.count(name) == 1), None)
    if cerulion is None:
        cerulion = "_cerulion_cli"
        while cerulion in used or cerulion in bound:
            cerulion += "_"
        imports[""] = [f"import cerulion as {cerulion}"]

    def schema_ref(schema):
        pkg, _, leaf = schema.rpartition("/")
        pkg = pkg.replace("-", "_")
        if not importable(leaf) or (pkg and not importable(pkg)) or pkg == "cerulion":
            return py_value(schema)
        module = f"cerulion.msgs.{pkg}" if pkg else "cerulion.msgs"
        for stmt in preceding:
            if isinstance(stmt, ast.ImportFrom) and not stmt.level and stmt.module == module:
                for a in stmt.names:
                    name = a.asname or a.name
                    if a.name == leaf and name not in bound and writes.count(name) == 1:
                        return name
        if leaf in bound or leaf in used:
            if leaf not in imports.get(module, []):
                return py_value(schema)
        else:
            imports.setdefault(module, []).append(leaf)
            used.add(leaf)
        return leaf

    body = cls.body
    first = body[0]
    indent = source.raw[source.starts[first.lineno - 1]:source.start(first)].decode()
    if not indent or indent.strip():
        raise ValueError("inline class body; put port declarations on their own lines")
    lines = [
        f"{indent}{name} = {cerulion}.{kind}({schema_ref(schema)}"
        + (", trigger=True" if name in marked else "") + ")"
        for kind, added in by_kind for name, schema in added
    ]
    if ports:
        anchor = source.after_line(next(reversed(ports.values()))[0])
    elif ast.get_docstring(cls, clean=False) is not None:
        anchor = source.after_line(first)
    else:
        decorations = getattr(first, "decorator_list", [])
        anchor = source.starts[(decorations[0] if decorations else first).lineno - 1]
    source.insert_lines(anchor, lines)

    extra_imports = imports.pop("", [])
    for module, names in imports.items():
        existing = next((stmt for stmt in reversed(preceding)
                         if isinstance(stmt, ast.ImportFrom) and not stmt.level
                         and stmt.module == module and stmt.names[-1].name != "*"), None)
        if existing is None:
            extra_imports.append(f"from {module} import {', '.join(names)}")
        else:
            end = source.end(existing.names[-1])
            source.edit(end, end, ", " + ", ".join(names))
    if extra_imports:
        source.insert_lines(source.starts[cls.decorator_list[0].lineno - 1], extra_imports)


def modify(source, request):
    cls, call, modules, direct = find_node(source.tree)
    kwargs = args_of(call, "@cerulion.node")
    nodes, current = policy_of(call, kwargs)
    ports = identify_ports(cls, modules, direct)
    bound = list(class_bindings(cls.body))
    for name in ports:
        if bound.count(name) != 1:
            raise ValueError(f"duplicate port name '{name}'")
    by_kind = [("input", request["inputs"]), ("output", request["outputs"])]
    eligible = {name for name, port in ports.items() if port[4]}
    marked = {name for name, port in ports.items() if port[3]}
    for kind, added in by_kind:
        for name, _ in added:
            if name in bound:
                raise ValueError(f"port name '{name}' already exists on the node")
            bound.append(name)
            if kind == "input":
                eligible.add(name)

    desired = choose_policy(request["policy"], current)
    if current[0] is None and desired[0] == "trigger" and marked == {desired[1]} and marked <= eligible:
        desired = current
    key, value = desired
    new_marked = marked
    if request["policy"] is not None:
        if type(value) is int and value < 1:
            raise ValueError(f"{key} must be a positive integer")
        if key == "trigger":
            if value not in eligible:
                raise ValueError(f"data_trigger input '{value}' must name an existing non-accumulating input")
            if desired != current or not marked <= {value}:
                new_marked = {value}
        elif key in SYNC:
            new_marked = marked if current[0] in SYNC and len(marked) >= 2 else eligible
            if len(new_marked) < 2 or not new_marked <= eligible:
                raise ValueError(f"{key} requires at least two non-accumulating inputs")
        elif key is not None:
            new_marked = set()

    edit_policy(source, call, kwargs, nodes, current, desired)
    for name in sorted(marked ^ new_marked):
        if name not in ports:
            continue
        _, input_call, trigger, _, _ = ports[name]
        if name not in new_marked:
            source.remove_kwarg(input_call, trigger)
        elif trigger is not None:
            source.replace_value(trigger.value, "True")
        else:
            source.append_arg(input_call, "trigger=True")
    if request["inputs"] or request["outputs"]:
        insert_ports(source, cls, ports, bound, by_kind, new_marked, modules)
    return source.finish()


try:
    filename, payload = sys.argv[1:]
    updated = modify(Source(sys.stdin.buffer.read(), filename), json.loads(payload))
    sys.stdout.buffer.write(updated)
except (SyntaxError, ValueError, tokenize.TokenError) as error:
    sys.stderr.write(str(error) + "\n")
    sys.exit(1)
except Exception as error:
    sys.stderr.write(f"node modify internal error: {error}\n")
    sys.exit(1)
