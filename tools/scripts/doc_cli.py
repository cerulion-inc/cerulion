import argparse
import ast
from contextlib import redirect_stderr, redirect_stdout
import importlib.util
import io
import re
import sys
from dataclasses import dataclass, field

from source_lexers import rust_lex

CLI_FILE = "crates/cerulion_cli/src/cli.rs"
FAMILIES = "crates/cerulion_cli/src/families"
REGISTRY = re.compile(r"static (FAMILIES|NESTED): [^=]+?=\s*&\[(.*?)\];", re.S)
PAIR = {"[": "]", "{": "}", "(": ")"}


def groups(tokens):
    stack, ends = [], {}
    for i, token in enumerate(tokens):
        if token in PAIR:
            stack.append(i)
        elif token in PAIR.values() and stack and PAIR[tokens[stack[-1]]] == token:
            ends[stack.pop()] = i
    return ends


def fields(tokens):
    ends = groups(tokens)
    start, i, angle = 0, 0, 0
    while i < len(tokens):
        if tokens[i] == "<":
            angle += 1
        elif tokens[i] == ">" and angle:
            angle -= 1
        elif tokens[i] == "," and not angle:
            yield tokens[start:i]
            start = i + 1
        i = ends.get(i, i) + 1
    if start < len(tokens):
        yield tokens[start:]


def attributes(tokens, start=0, ends=None):
    if ends is None:
        ends = groups(tokens)
    attrs = {}
    i = start
    while tokens[i:i + 2] == ["#", "["] and i + 1 in ends:
        close = ends[i + 1]
        name = tokens[i + 2]
        if tokens[i + 3:i + 4] == ["("]:
            args = fields(tokens[i + 4:close - 1])
            for arg in args:
                if arg:
                    attrs.setdefault(name, {})[arg[0]] = arg[2:] if arg[1:2] == ["="] else arg[1:]
        i = close + 1
    return attrs, i


def clap_items(source):
    tokens = [raw for tag, raw, _ in rust_lex(source) if tag != "comment"]
    ends = groups(tokens)
    i = 0
    while i < len(tokens):
        attrs, start = attributes(tokens, i, ends)
        if not attrs:
            i = ends.get(i, i) + 1
            continue
        if tokens[start:start + 1] == ["pub"]:
            start += 1
            if tokens[start:start + 1] == ["("]:
                start = ends[start] + 1
        derives = attrs.get("derive", {})
        if (set(derives) & {"Parser", "Subcommand", "Args"} or
                any("Args" in value for value in derives.values())) and tokens[start] in ("enum", "struct"):
            typ, name, brace = tokens[start], tokens[start + 1], start + 2
            if tokens[brace] == "{" and brace in ends:
                yield name, typ, fields(tokens[brace + 1:ends[brace]])
                i = ends[brace] + 1
                continue
        i = start


def values(attrs, key, default=None):
    if key not in attrs:
        return []
    return [text[1:-1] for text in attrs[key] if text.startswith(('"', "'")) and len(text) > 1] or (
        [] if default is None else [default]
    )


def kebab(name):
    return re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "-", name).replace("_", "-").lower()


@dataclass
class Command:
    children: dict = field(default_factory=dict)
    flags: dict = field(default_factory=lambda: {"--help": 0, "-h": 0})
    global_flags: dict = field(default_factory=dict)
    positionals: bool = False
    forwarded_after: int | None = None

    def read_fields(self, args, definitions):
        for item in args:
            attrs, start = attributes(item)
            rest = item[start:]
            if rest[:1] == ["pub"]:
                rest = rest[1:]
            if rest[1:2] != [":"]:
                continue
            field_name, typ = rest[0], rest[2]
            cmd = attrs.get("command", {})
            if "subcommand" in cmd:
                sub = rest[4] if typ == "Option" else typ
                self.children.update(variants(sub, definitions))
                continue
            if "flatten" in cmd:
                self.read_fields(definitions[typ][1], definitions)
                continue
            arg = attrs.get("arg", {})
            long_names = (values(arg, "long", kebab(field_name)) + values(arg, "visible_alias")
                          + values(arg, "visible_aliases") + values(arg, "alias") + values(arg, "aliases")
                          + values(arg, "long_alias") + values(arg, "visible_long_alias"))
            short_names = (values(arg, "short", field_name[0]) + values(arg, "short_alias")
                           + values(arg, "visible_short_alias"))
            if not long_names and not short_names and "skip" not in arg:
                self.positionals = True
            count = 0 if typ == "bool" or "Count" in arg.get("action", []) else 1
            if (number := arg.get("num_args", [])) and number[0].isdigit():
                count = int(number[0])
            for flag in ["--" + name for name in long_names] + ["-" + name for name in short_names]:
                self.flags[flag] = count
                if arg.get("global") in ([], ["true"]):
                    self.global_flags[flag] = count


def variants(name, definitions):
    result = {}
    for item in definitions[name][1]:
        attrs, start = attributes(item)
        rest = item[start:]
        if not rest:
            continue
        cmd = attrs.get("command", {})
        node = Command()
        if rest[1:2] == ["{"]:
            node.read_fields(fields(rest[2:-1]), definitions)
        elif rest[1:2] == ["("]:
            typ = rest[4:-2] if rest[2] == "Box" else rest[2:-1]
            sub = typ[-1]
            if "flatten" in cmd:
                result.update(variants(sub, definitions))
                continue
            node.read_fields(definitions[sub][1], definitions)
        names = (values(cmd, "name") or [kebab(rest[0])]) + sum(
            (values(cmd, key) for key in ("alias", "aliases", "visible_alias", "visible_aliases")), []
        )
        if cmd.get("disable_help_flag") == ["true"]:
            node.flags.clear()
        for alias in names:
            existing = result.get(alias)
            if existing is None:
                result[alias] = node
            else:
                existing.flags.update(node.flags)
                existing.children.update(node.children)
                existing.positionals |= node.positionals
    return result


def definitions(source):
    return {name: (kind, list(items)) for name, kind, items in clap_items(source)}


def cli_tree(root):
    cli = definitions((root / CLI_FILE).read_text(encoding="utf-8"))
    bagd = root / "crates/cerulion_bagd/src"
    for source in bagd.rglob("*.rs"):
        contents = source.read_text(encoding="utf-8")
        if "struct BagdArgs" in contents:
            cli.update(definitions(contents))
    command = Command()
    command.read_fields(cli["Cli"][1], cli)
    command.flags.update({"--version": 0, "-V": 0})
    for folder, registry_name, factory in ((FAMILIES, "FAMILIES", "derived_verb"),
                                            (FAMILIES + "/nested", "NESTED", "derived_verbs")):
        registry = root / folder / "mod.rs"
        if not registry.is_file():
            continue
        source = (root / folder / "mod.rs").read_text(encoding="utf-8")
        listing = next((body for name, body in REGISTRY.findall(source) if name == registry_name), None)
        if listing is None:
            raise ValueError(f"{folder}/mod.rs: cannot read the clap registry")
        for module in re.findall(r"&\s*(\w+)::\w+", listing):
            path = root / folder / (module + ".rs")
            if not path.is_file():
                path = root / folder / module / "mod.rs"
            source = path.read_text(encoding="utf-8")
            declaration = re.search(rf"\b{factory}::<(\w+)>\(\)", source)
            if declaration is None:
                raise ValueError(f"{path.name}: cannot read the clap factory")
            children = variants(declaration[1], definitions(source))
            if registry_name == "NESTED":
                parent = re.search(r'^const PARENT: &str = "([^"]+)";', source, re.M)
                if parent is None:
                    raise ValueError(f"{path.name}: cannot read the clap parent")
                command.children[parent[1]].children.update(children)
            else:
                command.children.update(children)
    if "ros2" in command.children:
        ros2_flags(root, command.children["ros2"])
    return command


def ros2_flags(root, ros2):
    engine = root / "crates/cerulion_cli_engine/src"
    source = (engine / "ros2_cmd.rs").read_text(encoding="utf-8")
    resume = (engine / "ros2_resume.rs").read_text(encoding="utf-8")
    constants = dict(re.findall(r'^.*?\bconst (\w+): &str = "(--[a-z-]+)";', source + "\n" + resume, re.M))
    flags = re.search(r'fn delivery_flag_token\([^\n]+\n[^\[]+\[([^]]+)\]', source)
    switches = re.search(r'if matches!\(flag, ([^)]+)\)', source[source.index("pub fn split_delivery_flags"):])
    if flags is None or switches is None:
        raise ValueError("ros2_cmd.rs: cannot read delivery flag dispatch")
    no_values = set(switches[1].split(" | ")) | {"ADOPT_TAKE_FLAG"}
    names = [item.strip().split("::")[-1] for item in flags[1].split(",") if item.strip()]
    names.append("ADOPT_TAKE_FLAG")
    for verb in ("run", "launch"):
        node = ros2.children[verb]
        permitted = names if verb == "run" else ["ADOPT_TAKE_FLAG", "RECORD_DELIVERIES_FLAG"]
        node.flags.update({constants[name]: int(name not in no_values) for name in permitted})
        node.forwarded_after = 2


def cargo_subcommand_args(args):
    switches = {"--locked", "--offline", "--frozen", "--quiet", "--verbose"}
    with_value = {"--color", "--manifest-path", "--config", "-C", "-Z"}
    i = 0
    while i < len(args):
        word = args[i]
        flag, equal, _ = word.partition("=")
        if flag in with_value:
            i += 1 if equal else 2
        elif (word.startswith(("+", "-Z", "-C")) or word in switches or re.fullmatch(r"-[qv]+", word)):
            i += 1
        else:
            break
    return args[i:]


def cli_error(root, args):
    node, global_flags, path = root, dict(root.global_flags), ["cerulion"]
    help_verb = args[:1] == ["help"]
    i, positionals = int(help_verb), 0
    while i < len(args):
        word = args[i]
        i += 1
        if (node.forwarded_after is not None and positionals >= node.forwarded_after
                or word in ("--", "...", chr(0x2026))):
            break
        if word.startswith("-") and word != "-" and not re.fullmatch(r"-\d+(?:\.\d+)?", word):
            flag, equal, _ = word.partition("=")
            known = node.flags | global_flags
            if flag not in known:
                attached = len(flag) > 2 and not flag.startswith("--") and flag[:2] in known
                if attached and (known[flag[:2]] or all("-" + char in known and not known["-" + char] for char in flag[1:])):
                    continue
                return f"{' '.join(path)} has no {flag} option; use its clap option name"
            if not equal:
                i += known[flag]
        elif word in node.children:
            node = node.children[word]
            global_flags.update(node.global_flags)
            path.append(word)
            positionals = 0
        elif node.children and (not node.positionals or help_verb) and not word.startswith("DOC_"):
            return f"{' '.join(path)} has no {word!r} subcommand; use a registered clap command"
        else:
            positionals += 1
    return None


def python_parser(root, relative, *, required=False):
    path = root / relative
    tree = ast.parse(path.read_bytes(), filename=str(relative))
    uses_argparse = any(
        isinstance(node, ast.ImportFrom) and node.module == "argparse"
        or isinstance(node, ast.Import) and any(alias.name == "argparse" for alias in node.names)
        for node in tree.body
    )
    if not required and not uses_argparse:
        return None
    name = "_doc_oracle_" + path.stem
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ValueError(f"{relative}: cannot import the argument parser")
    module = importlib.util.module_from_spec(spec)
    before = sys.path[:]
    try:
        sys.path.insert(0, str(path.parent))
        sys.modules[name] = module
        spec.loader.exec_module(module)
        builder = getattr(module, "build_parser", None)
        if not callable(builder):
            raise ValueError(f"{relative}: expose the argparse factory as build_parser()")
        return builder()
    finally:
        sys.modules.pop(name, None)
        sys.path[:] = before


def python_error(parser, args):
    if parser is None:
        return None
    message = None

    class InvalidArguments(Exception):
        pass

    def invalid(detail):
        raise InvalidArguments(detail)

    pending = [parser]
    while pending:
        current = pending.pop()
        current.error = invalid
        for action in current._actions:
            if isinstance(action, argparse._SubParsersAction):
                pending.extend(action.choices.values())
    with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
        try:
            parser.parse_args(args)
        except InvalidArguments as exc:
            message = str(exc)
        except SystemExit as exc:
            if exc.code:
                message = f"argument parser exited {exc.code}"
    return message
