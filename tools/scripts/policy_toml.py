"""Read repository policy using tomllib, with a restricted Python 3.10 reader."""

import json
import re

try:
    import tomllib
except ModuleNotFoundError:
    tomllib = None


TOKEN = re.compile(
    r'''[ \t]+|\#[^\n]*|\n|"(?:[^"\\\n]|\\.)*"|'[^'\n]*'|[+-]?(?:0|[1-9][0-9]*)\.[0-9]+(?:[eE][+-]?[0-9]+)?|[A-Za-z0-9_+-]+|[\[\]{},.=]'''
)
INTEGER = re.compile(r"[+-]?(?:0|[1-9][0-9]*)")
FLOAT = re.compile(r"[+-]?(?:0|[1-9][0-9]*)\.[0-9]+(?:[eE][+-]?[0-9]+)?")
BARE = re.compile(r"[A-Za-z0-9_-]+")


class PolicyReader:
    """The subset used by the policy files: tables, arrays, scalars and comments.

    Unrecognized syntax is an error. This reader is only used on Python 3.10.
    """

    def __init__(self, source):
        source = source.replace("\r\n", "\n")
        self.tokens = []
        pos = 0
        while pos < len(source):
            match = TOKEN.match(source, pos)
            if not match:
                raise ValueError(f"unsupported TOML token at character {pos + 1}")
            token = match[0]
            if token[0] not in " \t#":
                self.tokens.append((token, pos))
            pos = match.end()
        self.tokens.append(("", pos))
        self.index = 0
        self.namespaces = {}
        self.table_arrays = set()

    def peek(self):
        return self.tokens[self.index][0]

    def take(self, expected=None):
        token, pos = self.tokens[self.index]
        if not token or (expected is not None and expected != token):
            raise ValueError(f"expected {expected or 'TOML token'} at character {pos + 1}")
        self.index += 1
        return token

    def newlines(self):
        while self.peek() == "\n":
            self.take()

    @staticmethod
    def quoted(token):
        return json.loads(token) if token.startswith('"') else token[1:-1]

    def keys(self):
        keys = []
        while True:
            key = self.take()
            if key.startswith(('"', "'")):
                keys.append(self.quoted(key))
            elif BARE.fullmatch(key):
                keys.append(key)
            else:
                raise ValueError(f"invalid TOML key: {key!r}")
            if self.peek() != ".":
                return keys
            self.take()

    def value(self):
        token = self.take()
        if token == "[":
            values = []
            self.newlines()
            while self.peek() != "]":
                values.append(self.value())
                self.newlines()
                if self.peek() != ",":
                    break
                self.take()
                self.newlines()
            self.take("]")
            return values
        if token == "{":
            values = {}
            if self.peek() != "}":
                self.field(values)
                while self.peek() == ",":
                    self.take()
                    self.field(values)
            self.take("}")
            self.namespaces[id(values)] = "inline"
            return values
        if token.startswith(('"', "'")):
            return self.quoted(token)
        if token in ("true", "false"):
            return token == "true"
        if FLOAT.fullmatch(token):
            return float(token)
        if INTEGER.fullmatch(token):
            return int(token)
        raise ValueError(f"unsupported TOML value: {token!r}")

    def descend(self, table, keys, *, dotted=False):
        for key in keys:
            table = table.setdefault(key, {})
            if not dotted and id(table) in self.table_arrays:
                table = table[-1]
            if not isinstance(table, dict):
                raise ValueError(f"TOML key {key!r} is not a table")
            kind = self.namespaces.get(id(table))
            if kind == "inline" or (dotted and kind == "explicit"):
                raise ValueError(f"cannot reopen {kind} TOML table: {key!r}")
            if dotted:
                self.namespaces[id(table)] = "dotted"
        return table

    def field(self, target):
        *parents, name = self.keys()
        self.take("=")
        parent = self.descend(target, parents, dotted=True)
        if name in parent:
            raise ValueError(f"duplicate TOML key: {name!r}")
        parent[name] = self.value()

    def parse(self):
        root = current = {}
        self.newlines()
        while self.peek():
            if self.peek() == "[":
                self.take()
                array = self.peek() == "["
                if array:
                    self.take()
                keys = self.keys()
                self.take("]")
                if array:
                    self.take("]")
                    parent = self.descend(root, keys[:-1])
                    if keys[-1] not in parent:
                        parent[keys[-1]] = []
                        self.table_arrays.add(id(parent[keys[-1]]))
                    rows = parent[keys[-1]]
                    if id(rows) not in self.table_arrays:
                        raise ValueError(f"TOML key {keys[-1]!r} is not an array of tables")
                    current = {}
                    rows.append(current)
                else:
                    parent = self.descend(root, keys[:-1])
                    if id(parent.get(keys[-1])) in self.table_arrays:
                        raise ValueError(f"cannot reopen TOML array of tables: {'.'.join(keys)}")
                    current = self.descend(parent, keys[-1:])
                    if id(current) in self.namespaces:
                        raise ValueError(f"duplicate TOML table: {'.'.join(keys)}")
                    self.namespaces[id(current)] = "explicit"
            else:
                self.field(current)
            if self.peek():
                self.take("\n")
                self.newlines()
        return root


def loads(source):
    return tomllib.loads(source) if tomllib else PolicyReader(source).parse()


def load(path):
    try:
        return loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, RecursionError) as exc:
        raise ValueError(f"{path}: restore readable TOML: {exc}") from exc
