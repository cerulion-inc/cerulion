#!/usr/bin/env python3
import argparse
import ast
from bisect import bisect_left
from collections import Counter
from functools import cache
import io
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import tokenize

from leak_scan import PRAGMA_RX, REF_CLASSES, STRUCT_CLASSES, build_classes
from source_lexers import ShellLexer, line_resolver, rust_lex, shell_comments, toml_comments, yaml_comments

ROOT = Path(__file__).resolve().parents[2]
BASELINE = "lint/baselines/prose_comments.json"
SCOPE_VERSION = 2
EXCLUDED = (
    "Cargo.lock",
    "crates/cerulion_py/Cargo.lock",
    "examples/*/Cargo.lock",
    "harness/measured/",
    "harness/provenance/",
    "**/vendored_bindings.rs",
)
SHEBANG = re.compile(r"^#![ \t]*(?:[^\s]*[/ ])?(?:(?:env)(?:[ \t]+-S)?[ \t]+)?(?:ba|da|z|k|a)?sh(?:\s|$)")
RUFF_CODES = r"[A-Z]+\d+(?:\s*,\s*[A-Z]+\d+)*"
NOQA = rf"noqa(?::\s*{RUFF_CODES})?"
TYPE_CODES = r"[a-zA-Z0-9_-]+(?:\s*,\s*[a-zA-Z0-9_-]+)*"
PYRIGHT_IGNORE = rf"ignore(?:\[\s*{TYPE_CODES}\s*\])?"
PYRIGHT_OPTION = r"(?:report|strict)[A-Za-z0-9_]+\s*=\s*(?:true|false|none|error|warning|information)"
SHELLCHECK_OPTION = r"(?:disable=SC\d{4}(?:,SC\d{4})*|source=[^\s#]+|shell=(?:sh|bash|dash|ksh))"
DIRECTIVES = {
    "license identifier": ((), r"SPDX-License-Identifier:\s*[A-Za-z0-9.+-]+(?:\s+(?:OR|AND|WITH)\s+[A-Za-z0-9.+-]+)*"),
    "ShellCheck": (("shell",), rf"shellcheck\s+{SHELLCHECK_OPTION}(?:\s+{SHELLCHECK_OPTION})*"),
    "Ruff": (("python",), rf"(?:ruff:\s*)?{NOQA}"),
    "type ignore": (("python",), rf"type:\s*ignore(?:\[\s*{TYPE_CODES}\s*\])?"),
    "Pyright": (("python",), rf"pyright:\s*(?:strict|basic|standard|off|{PYRIGHT_IGNORE}"
                            rf"|{PYRIGHT_OPTION}(?:\s*,\s*{PYRIGHT_OPTION})*)"),
    "Pyright and Ruff": (("python",), rf"pyright:\s*{PYRIGHT_IGNORE}\s+#\s*{NOQA}"),
    "Ruff and Black formatters": (("python",), r"fmt:\s*(?:off|on)"),
    "rustfmt": (("rust",), r"rustfmt::skip"),
    "added-lines gate": ((), r"dash-ok"),
}
MACHINE_COMMENTS = {
    language: re.compile("|".join(f"(?:{pattern})" for readers, pattern in DIRECTIVES.values()
                                  if not readers or language in readers))
    for language in ("python", "rust", "shell", "yaml", "toml", "docker")
}
PIN_VERSION = re.compile(r"^\s*(?:-\s*)?uses:\s*['\"]?[^\s'\"@]+@[0-9a-fA-F]{40}['\"]?\s+$")
VERSION_TAG = re.compile(r"#\s*(?:v?\d+(?:\.\d+){0,2}(?:-(?:alpha|beta|rc)\.\d+)?|main|master)\s*")
DOCKER_DIRECTIVE = re.compile(r"#\s*(?:syntax\s*=\s*[^\s#]+|escape\s*=\s*[\\`]|check\s*=\s*[^\s#]+)\s*",
                              re.IGNORECASE)
ENCODING_COOKIE = re.compile(r"#\s*(?:(?:-\*-\s*coding[:=]\s*[-\w.]+\s*-\*-)|"
                             r"coding[:=]\s*[-\w.]+|vim:\s*set\s+fileencoding=[-\w.]+\s*:)\s*")
COPYRIGHT = re.compile(r"Copyright\s+(?:(?:\(c\)|©)\s*)?\d{4}(?:-\d{4})?\s+[\w.,& -]+")


def git_files(root):
    return set(os.fsdecode(subprocess.check_output(
        ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"], cwd=root
    )).split("\0")) - {""}


ALLOC_MARKER = re.compile(r"hot-path-alloc-(?:ok-fn|known|ok):[ \t]*[^ \t\r\n][^\r\n]*")
SAFETY_REASON = re.compile(r"(?:^|[.!?] )SAFETY:[ \t]+\S")
SAFETY_WINDOW = 14
ITEM_SCOPE = frozenset(("mod", "impl", "trait", "struct", "enum", "union", "extern", "macro"))
DELIMITERS = {"(": ")", "[": "]", "{": "}"}
STATEMENT_SCOPE = {"fn_body", "other"}
PREFIX_KEYWORDS = {"if", "while", "return", "break", "yield", "match", "else", "in"}


def kind(path, *, legacy=False):
    if path in EXCLUDED[:2] or re.fullmatch(r"examples/.+/Cargo\.lock", path):
        return None
    if path.startswith(EXCLUDED[3:5]) or Path(path).name == "vendored_bindings.rs":
        return None
    name = Path(path).name
    suffix = Path(path).suffix
    if suffix in (".rs", ".py", ".pyi", ".sh", ".bash", ".toml"):
        return {".rs": "rust", ".py": "python", ".pyi": "python", ".sh": "shell",
                ".bash": "shell", ".toml": "toml"}[suffix]
    if suffix in (".yml", ".yaml") and (
        not legacy or path.startswith(".github/workflows/")
        or name in ("action.yml", "action.yaml") and path.startswith(".github/actions/")
    ):
        return "yaml"
    if name == "Dockerfile" or name.startswith("Dockerfile.") or name.endswith(".Dockerfile"):
        return "docker"
    if path.startswith("tools/hooks/"):
        return "shell"
    if not suffix:
        return "maybe shell"
    return None


def comment_body(raw):
    body = re.sub(r"^(?://+!?|/\*+!?|#+)\s*", "", raw)
    return (body.removesuffix("*/") if raw.startswith("/*") else body).strip()


@cache
def leak_classes():
    return {rule.id for rule in build_classes()} | {row[0] for row in STRUCT_CLASSES + REF_CLASSES}


def notice_header(source, pos, lineno):
    if lineno > 5:
        return False
    prefix = source[:pos].split("\n")
    return not prefix[-1].strip() and all(
        not line.strip() or line.lstrip().startswith(("//", "/*", "*")) or
        (line.lstrip().startswith("#") and not line.lstrip().startswith("#["))
        for line in prefix[:-1]
    )


def machine_comment(raw, language, *, header=None):
    body = comment_body(raw)
    if header and COPYRIGHT.fullmatch(body) and notice_header(*header):
        return True
    if match := PRAGMA_RX.fullmatch(body):
        name, reason = match.groups()
        return name in leak_classes() and not name.startswith("private") and len(reason.strip()) >= 12
    if language in ("python", "shell") and raw.startswith("##"):
        return False
    return bool(MACHINE_COMMENTS[language].fullmatch(body))


def has_doc_attribute(words, first):
    if words[first:first + 2] == ["doc", "="]:
        return True
    if words[first:first + 2] != ["cfg_attr", "("]:
        return False
    closing = {"(": ")", "[": "]", "{": "}"}
    groups = [")"]
    for i in range(first + 2, len(words)):
        token = words[i]
        if token == groups[-1]:
            groups.pop()
            if not groups:
                return False
        elif token in closing:
            groups.append(closing[token])
        elif token == "," and len(groups) == 1 and has_doc_attribute(words, i + 1):
            return True
    return False


def rust_findings(path, source, *, legacy=False):
    tokens, comments = [], []
    stack = []
    closing, scope, pending_scope, angles = None, "mod", None, 0
    enum_value = pending_unsafe = inside_unsafe = False
    unsafe_positions = []
    third, second, previous = "", "", ""
    for tag, raw, pos in rust_lex(source):
        if tag == "comment":
            comments.append((raw, pos, scope in STATEMENT_SCOPE, inside_unsafe))
            continue
        tokens.append((raw, pos))
        if tag == "token":
            item_level = closing in (None, "}") and scope != "macro"
            if raw == "unsafe" and source[max(0, pos - 2):pos] != "r#":
                unsafe_positions.append(pos)
                pending_unsafe = True
            elif item_level and not angles:
                if raw in ("(", "<") and second == "fn" and previous.isidentifier():
                    pending_scope = "fn_body"
                elif raw in ITEM_SCOPE and not pending_scope and source[max(0, pos - 2):pos] != "r#":
                    pending_scope = raw
            if raw in DELIMITERS:
                macro = (scope == "macro" or
                         previous == "!" and second.isidentifier() and second not in PREFIX_KEYWORDS or
                         third == "macro_rules" and second == "!" and previous.isidentifier())
                inner = scope
                if macro:
                    inner = "macro"
                elif raw == "(" and pending_scope == "struct" and not angles:
                    inner = "struct"
                elif raw == "{":
                    if pending_scope and not angles:
                        inner = pending_scope
                    elif scope == "enum" and not enum_value and closing == "}":
                        inner = "struct"
                    else:
                        inner = "other"
                keep_header = raw != "{" or angles or macro
                stack.append((closing, scope, pending_scope if keep_header else None, angles, enum_value,
                              pending_unsafe if keep_header else False, inside_unsafe))
                closing, scope, pending_scope, angles = DELIMITERS[raw], inner, None, 0
                inside_unsafe = inside_unsafe or raw == "{" and pending_unsafe
                enum_value = pending_unsafe = False
            elif raw == closing:
                closing, scope, pending_scope, angles, enum_value, pending_unsafe, inside_unsafe = stack.pop()
            elif raw == "<" and pending_scope:
                angles += 1
            elif raw == ">" and angles and previous != "-":
                angles -= 1
            elif item_level and not angles:
                if raw in (";", "="):
                    pending_scope, pending_unsafe = None, False
                if scope == "enum" and raw in ("=", ","):
                    enum_value = raw == "="
        third, second, previous = second, previous, raw
    line = line_resolver(source)
    words = [raw for raw, _ in tokens]
    if source.startswith("#!") and words[:3] != ["#", "!", "["]:
        yield 1, "remove the Rust shebang"
    for raw, pos, block, inside_unsafe in comments:
        lineno = line(pos)
        if raw.startswith("//!") or (raw.startswith("///") and not raw.startswith("////")):
            if block and not legacy:
                yield lineno, "move the Rust doc comment outside the statement block"
            continue
        body = comment_body(raw)
        if ALLOC_MARKER.fullmatch(body) and (legacy or raw.startswith("//") and path.startswith("crates/")):
            continue
        if legacy and body.startswith("SAFETY:") and unsafe_positions:
            continue
        if not legacy and SAFETY_REASON.search(body):
            i = bisect_left(unsafe_positions, pos)
            same_line = i > 0 and line(unsafe_positions[i - 1]) == lineno
            nearby = i < len(unsafe_positions) and line(unsafe_positions[i]) <= lineno + SAFETY_WINDOW
            if inside_unsafe or same_line or nearby:
                continue
        if not machine_comment(raw, "rust", header=(source, pos, lineno)):
            yield lineno, "remove the Rust prose comment"
    for i, (word, pos) in enumerate(tokens):
        if word == "#" and not (pos == 0 and source.startswith("#!") and words[:3] != ["#", "!", "["]):
            opening = i + 1 + (words[i + 1:i + 2] == ["!"])
            if words[opening:opening + 1] == ["["] and has_doc_attribute(words, opening + 1):
                yield line(pos), "use compiler-checked line API docs in place of the doc attribute"


def public_docstrings(tree):
    allowed = set()
    pending = [tree]
    while pending:
        node = pending.pop()
        if node.body and isinstance(node.body[0], ast.Expr):
            value = node.body[0].value
            if isinstance(value, ast.Constant) and isinstance(value.value, str):
                allowed.add(node.body[0])
        if isinstance(node, (ast.Module, ast.ClassDef)):
            for child in node.body:
                if isinstance(child, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
                    if not child.name.startswith("_") or (
                        isinstance(node, ast.ClassDef) and child.name.startswith("__") and child.name.endswith("__")
                    ):
                        pending.append(child)
    return allowed


def python_findings(path, source):
    offsets = [0, *(match.end() for match in re.finditer("\n", source))]
    for token in tokenize.generate_tokens(io.StringIO(source).readline):
        if token.type != tokenize.COMMENT:
            continue
        lineno = token.start[0]
        if (lineno == 1 and token.start[1] == 0 and Path(path).suffix == ".py"
                and re.match(r"^#![ \t]*/\S+", token.string)):
            continue
        header = not token.line[:token.start[1]].strip()
        if lineno <= 2 and header and ENCODING_COOKIE.fullmatch(token.string):
            continue
        if not machine_comment(token.string, "python", header=(source, offsets[lineno - 1] + token.start[1], lineno)):
            yield lineno, "remove the Python prose comment"
    tree = ast.parse(source, filename=path)
    allowed = public_docstrings(tree) if path.startswith("crates/cerulion_py/python/") or path.endswith(".pyi") else set()
    for node in ast.walk(tree):
        if not isinstance(node, ast.Expr) or node in allowed:
            continue
        value = node.value
        if isinstance(value, ast.JoinedStr) or isinstance(value, ast.Constant) and isinstance(value.value, str):
            yield node.lineno, "remove the standalone Python string or use a named value"


def docker_findings(source):
    lines = source.splitlines(keepends=True)
    i, escape, directives = 0, "\\", True
    starts = [0, *(match.end() for match in re.finditer("\n", source))]
    while i < len(lines):
        start = i
        entry = lines[i].strip()
        i += 1
        if not entry:
            directives = False
            continue
        if entry.startswith("#"):
            if directives and DOCKER_DIRECTIVE.fullmatch(entry):
                if match := re.fullmatch(r"#\s*escape\s*=\s*([\\`])", entry, re.IGNORECASE):
                    escape = match[1]
                continue
            directives = False
            if not machine_comment(entry, "docker", header=(source, starts[start], i)):
                yield i, "remove the Dockerfile prose comment"
            continue
        directives = False
        script = lines[start]
        offsets = [i]
        while script.rstrip().endswith(escape) and i < len(lines):
            script = script.rstrip()[:-1]
            while i < len(lines) and lines[i].lstrip().startswith("#"):
                i += 1
                if not machine_comment(lines[i - 1].lstrip(), "docker"):
                    yield i, "remove the Dockerfile prose comment"
            if i == len(lines):
                break
            script += "\\\n" + lines[i]
            i += 1
            offsets.append(i)
        if match := re.match(r"\s*RUN\s+(?:--\S+\s+)*", script, re.IGNORECASE):
            command = script[match.end():]
            if not command.lstrip().startswith("["):
                line = line_resolver(script)
                lexer = ShellLexer(command)
                lexer.shell()
                for left, right in lexer.comments:
                    if not machine_comment(command[left:right], "shell"):
                        yield offsets[line(match.end() + left) - 1], "remove the shell prose comment from RUN"
                for delimiter, tabs in lexer.heredocs:
                    body_start = i
                    while i < len(lines):
                        candidate = lines[i].rstrip("\r\n")
                        if (candidate.lstrip("\t") if tabs else candidate) == delimiter:
                            break
                        i += 1
                    body = "".join(lines[body_start:i])
                    body_line = line_resolver(body)
                    for left, right in shell_comments(body):
                        if not machine_comment(body[left:right], "shell"):
                            yield body_start + body_line(left), "remove the shell prose comment from RUN"
                    i += 1


def findings(path, data, *, legacy=False):
    language = kind(path, legacy=legacy)
    if language is None or language == "maybe shell" and not SHEBANG.match(os.fsdecode(data.split(b"\n", 1)[0])):
        return []
    if language == "python":
        encoding, _ = tokenize.detect_encoding(io.BytesIO(data).readline)
        return sorted(python_findings(path, data.decode(encoding)))
    source = data.decode("utf-8")
    if language == "rust":
        return sorted(rust_findings(path, source, legacy=legacy))
    if language == "docker":
        return sorted(docker_findings(source))
    line = line_resolver(source)
    if language == "maybe shell":
        language = "shell"
    lexer = {"shell": shell_comments, "toml": toml_comments, "yaml": yaml_comments}[language]
    result = []
    for left, right in lexer(source):
        raw = source[left:right]
        prefix = source[source.rfind("\n", 0, left) + 1:left]
        if language == "shell" and left == 0 and re.match(r"^#![ \t]*/\S+", raw):
            continue
        if language == "yaml" and PIN_VERSION.fullmatch(prefix) and VERSION_TAG.fullmatch(raw):
            continue
        if not machine_comment(raw, language, header=(source, left, line(left))):
            result.append((line(left), "remove the prose comment"))
    return result


def measure(root, paths):
    reports = {}
    for path in sorted(paths):
        target = root / path
        language = kind(path)
        if language and not target.is_symlink() and target.is_file():
            try:
                if hits := findings(path, target.read_bytes()):
                    reports[path] = hits
            except (OSError, UnicodeError, ValueError, SyntaxError, tokenize.TokenError) as exc:
                raise ValueError(f"{path}: cannot scan source: {exc}") from exc
    return reports


def check(root):
    reports = measure(root, git_files(root))
    raw = json.loads((root / BASELINE).read_bytes(), object_pairs_hook=tuple)
    if not isinstance(raw, tuple):
        raise ValueError(f"{BASELINE}: expected an object of paths and counts")
    ledger = dict(raw)
    if (list(ledger) != sorted(ledger) or len(ledger) != len(raw)
            or any(type(count) is not int or count <= 0 for count in ledger.values())):
        raise ValueError(f"{BASELINE}: use sorted unique paths with positive integer counts")
    counts = Counter({path: len(hits) for path, hits in reports.items()})
    if counts != ledger:
        for path in sorted(counts.keys() | ledger.keys()):
            if counts[path] > ledger.get(path, 0):
                for lineno, remedy in reports[path]:
                    print(f"{path}:{lineno}: {remedy} ({counts[path]} found; limit {ledger.get(path, 0)})",
                          file=sys.stderr)
            elif counts[path] < ledger.get(path, 0):
                print(f"{path}:1: lower {BASELINE} to {counts[path]} via check_debt_ratchet.py --ratchet-down",
                      file=sys.stderr)
        return 1
    print(f"check_no_prose_comments: {sum(counts.values())} ledger findings across {len(counts)} files")
    return 0


def self_test():
    fixtures = [
        ("src/lib.rs", "// prose\n"), ("src/lib.rs", "/* outer /* nested */ */\n"),
        ("src/lib.rs", "//// prose\n"), ("src/lib.rs", "/** block */\n"),
        ("src/lib.rs", '#[doc = "text"]\n'), ("src/lib.rs", '#![doc = "text"]\n'),
        ("src/lib.rs", '#[cfg_attr(all(), doc = "prose")]\n'),
        ("src/lib.rs", '#![cfg_attr(all(), cfg_attr(any(unix, windows), doc = "prose"))]\n'),
        ("src/lib.rs", "// SPDX-License-Identifier: not a license just prose\n"),
        ("src/lib.rs", "// Copyright is a word I use to smuggle prose\n"),
        ("src/lib.rs", "fn sample() {}\n// Copyright 2026 Example Foundation\n"),
        ("src/lib.rs", "fn sample() {}\n\n\n\n\n// Copyright 2026 Example Foundation\n"),
        ("src/lib.rs", "// leak-scan: allow arbitrary prose here\n"),
        ("src/lib.rs", "// leak-scan: allow invented-class a sufficiently long reason\n"),
        ("src/lib.rs", "// leak-scan: allow host-field short\n"),
        ("src/lib.rs", "#!/bin/sh\n"), ("src/lib.rs", '// SAFETY: dead\nlet s = "unsafe";\n'),
        ("src/lib.rs", '// SAFETY: dead\nlet r#unsafe = 1;\n'),
        ("crates/sample/src/lib.rs", "// SAFETY: unrelated\nfn plain() {}\n" + "\n" * 24 + "unsafe fn f() {}\n"),
        ("src/lib.rs", "// hot-path-alloc-ok: outside the crate scope\n"),
        ("test.py", "# hot-path-alloc-ok: wrong language\n"),
        ("crates/sample/src/lib.rs", "// hot-path-alloc-known: \n"),
        ("src/lib.rs", "pub fn f() { /// bad prose\n let _ = 1; }\n"),
        ("src/lib.rs", "fn f<T>() where T: From<fn() -> u8> { //! bad prose\n let _ = 1; }\n"),
        ("src/lib.rs", "fn f() { quote! { /// docs\n struct S; }; //! bad prose\n let _ = 1; }\n"),
        ("src/lib.rs", "fn f() { if !{ /// bad prose\n false } {} }\n"),
        ("src/lib.rs", "enum E { A = { /// bad prose\n 1 } }\n"),
        ("src/lib.rs", "fn f() {\n    if true {\n        /// ignored prose\n        f();\n    }\n}\n"),
        ("src/lib.rs", "const C: i32 = {\n    /// ignored prose\n    0\n};\n"),
        ("examples/foo/graph.yaml", "# example prose\nnodes: []\n"),
        ("test.py", "# prose\n"), ("test.py", '"prose"\n'), ("test.py", 'f"prose {x}"\n'),
        ("test.py", "# noqa: this is completely fake prose\n"),
        ("test.py", "# noqa: F821 because I want to write prose here\n"),
        ("test.py", "# type: ignore because I want to smuggle prose\n"),
        ("test.py", "# pyright: totally fake directive prose\n"),
        ("test.py", "# pyright: ignore[reportUndefinedVariable]  # noqa: F821 because prose\n"),
        ("test.py", "# ruff: totally fake directive prose\n"),
        ("test.py", "# fmt: off for some prose\n"),
        ("test.py", "# This long prose comment explains coding: utf-8 and architecture\n"),
        ("script.sh", "# prose\n"),
        ("script.sh", "# shellcheck disable=not a real code just prose\n"),
        ("script.sh", "# shellcheck disable=SC2086 # prose\n"),
        ("tools/hooks/pre-push", "# prose\n"),
        ("script.sh", 'x=$(case x in a) echo hi # prose\n;; esac)\n'),
        ("script.sh", 'cat <<EOF\n$(echo hi # prose\n)\nEOF\n'),
        ("script.sh", 'x=$(case x in a) :;; esac; echo hi # prose\n)\n'),
        *(("script.sh", f'x="$({body})"\n# prose\n') for body in (
            """{ case a in a) echo '"';; esac; }""",
            """! case a in a) echo '"';; esac""",
            """f() { case a in a) echo '"';; esac; }; f""",
            """time case a in a) echo '"';; esac""",
            """(case a in a) echo '"';; esac)""",
        )),
        ("script.sh", "msg=\"${user:-don't}\"\n# prose\n"),
        ("script.sh", 'x="${var:-"}"}"\n# prose\n'),
        ("script.sh", "x=${var:-'}'}\n# prose\n"),
        ("script.sh", "x=${var:-$'\\'}'}\n# prose\n"),
        ("script.sh", 'x="${var:-${other:-$(printf %s "}")}}"\n# prose\n'),
        (".github/workflows/build.yml", "name: x # prose\n"),
        (".github/workflows/build.yml", f"- uses: actions/checkout@{'0' * 40} # v1-arbitrary_prose_smuggled\n"),
        ("Cargo.toml", 'key = "# text" # prose\n'),
        ("Dockerfile", "# prose\n"), ("Dockerfile", "RUN echo hi # prose\n"),
        ("Dockerfile", "RUN echo \\\n  hi # prose\n"),
        ("Dockerfile", "# syntax=docker/dockerfile:1 arbitrary smuggled prose\n"),
        ("Dockerfile", "FROM scratch\n# syntax=docker/dockerfile:1\n"),
        ("Dockerfile", "RUN <<EOF\necho hi # prose\nEOF\n"),
        ("Dockerfile", "RUN <<-'EOF'\n\techo hi # prose\n\tEOF\n"),
        ("Dockerfile", 'RUN <<"EOF"\necho hi # prose\nEOF\n'),
    ]
    rust_items = (
        "pub enum Sample { Variant { /// doc\n field: u8 } }",
        "macro_rules! make_item { () => { /// doc\n pub struct Generated; }; }",
        "fn f() { quote! { /// doc\n pub struct Generated; }; }",
        "fn q() { quote!([ { /// doc\n pub struct Generated; } ]); }",
        "pub struct S<const N: usize = 1> { /// doc\n pub x: u8 }",
        "pub struct W<T> where T: From<fn()> { /// doc\n pub x: T }",
        "pub trait Convert<T> where T: From<fn() -> Vec<u8>> { /// doc\n fn convert(); }",
        "pub fn g() { enum Local { Named { /// doc\n x: u8 } } }",
    )
    yaml_cases = (
        ("- run: |\n  echo hi\n  # prose\n  env:\n    FOO: bar # prose\n", (3, 5)),
        ("run: |\n    echo hi\n  # prose\n", (3,)),
        ("- run: |\n\n    echo hi\n    # text\n  # prose\n  env:\n    FOO: bar # prose\n", (5, 7)),
        ("- run: |\n  # prose\n  env: {}\n", (2,)),
        ("- run: |+2\n    # text\n  # prose\n  env: {}\n", (3,)),
        ("- - run: >2-\n      # text\n    # prose\n    env: {}\n", (3,)),
        ("- |2\n  # text\n# prose\n", (3,)),
    )
    clean = {
        "src/lib.rs": '// Copyright (c) 2026 Example Foundation\n// SPDX-License-Identifier: MIT OR Apache-2.0\n'
                      '//! API\n/// API\n// SAFETY: yes\nunsafe {}\nlet s = br#"// text"#;\n'
                      '// leak-scan: allow host-field an invented fixture name\n'
                      '#[cfg_attr(any(unix, windows), allow(dead_code, reason = "doc = text"))]\n'
                      'let s = cr#"/* text */"#;\nlet s = \'/\';\nfn f<\'a>() {}\n',
        "test.py": "# -*- coding: utf-8 -*-\n# ruff: noqa: E402, F401\n# fmt: off\n"
                   "# pyright: reportMissingImports=warning, strictListInference=true\n"
                   "print(x)  # noqa: F821\nx = 1  # type: ignore[assignment, attr-defined]\n"
                   "print(y)  # pyright: ignore[reportUndefinedVariable]  # noqa: F821\n# fmt: on\n",
        "crates/cerulion_py/python/sample.py": '"""API."""\ndef api():\n    """API."""\n',
        "crates/sample/src/lib.rs": (
            "struct Node;\nunsafe impl Send for Node {\n" + "\n" * 12
            + "// SAFETY: no fields are shared\n}\n"
            "fn call() {\n// SAFETY: the pointer is valid\n" + "\n" * 12
            + "unsafe { step() }\n}\n"
            "fn close() {\n// The caller owns the descriptor. SAFETY: it has not been closed.\n"
            "unsafe { close_fd() }\n}\n"
            "fn sample() { let x = Vec::<u8>::new(); } // hot-path-alloc-ok: runs at startup\n"
            "mod nested {\n/// API declaration\npub fn f() {}\n}\n"
        ),
        "api.pyi": '"""API."""\ndef api() -> int: ...\n',
        "script": '#!/usr/bin/env bash\n# shellcheck disable=SC2086\necho \'#\' \\# $\'#\' "${x#p}"\n'
                  '# shellcheck source=/dev/null shell=bash\n'
                  "cat <<'EOF'\n$(echo hi # text)\nEOF\ncat <<EOF\n# text\nEOF\n",
        ".github/workflows/build.yml": "a: '# literal'\nb: |\n  # text\n"
                                       f"c:\n- uses: actions/checkout@{'0' * 40} # v4.2.2\n"
                                       f"- uses: actions/checkout@{'0' * 40} # master\n",
        "Cargo.toml": 'key = "# literal"\nother = """a\n# text\n"""\n',
        "Dockerfile": "# syntax=docker/dockerfile:1\nRUN echo '# safe'\nRUN <<-'EOF'\n\techo '# safe'\n\tEOF\n",
        "harness/measured/test.py": "# ignored\n",
        "harness/provenance/test.yaml": "# ignored\n",
    }
    with tempfile.TemporaryDirectory(prefix="prose-", dir="/tmp") as directory:
        root = Path(directory)
        subprocess.run(["git", "init", "-q", root], check=True)

        def put(path, source):
            destination = root / path
            destination.parent.mkdir(parents=True, exist_ok=True)
            destination.write_text(source, encoding="utf-8")
            return destination

        put(BASELINE, "{}\n")
        for path, source in clean.items():
            put(path, source)
        command = [sys.executable, "-B", __file__, "--repo", root]

        def expect(code, path=None, lines=()):
            run = subprocess.run(command, text=True, capture_output=True)
            found = tuple(int(match) for match in re.findall(rf"^{re.escape(path or '')}:(\d+):", run.stderr, re.M))
            if run.returncode != code or (path and not found) or (lines and found != lines):
                raise AssertionError(f"{path}: expected exit {code}, got {run.returncode}\n{run.stdout}{run.stderr}")

        expect(0)
        for source in rust_items:
            put("src/lib.rs", source + "\n")
            expect(0)
        put("src/lib.rs", clean["src/lib.rs"])
        for path, source in fixtures:
            target = put(path, source)
            expect(1, path)
            if path in clean:
                put(path, clean[path])
            else:
                target.unlink()
        workflow = ".github/workflows/fake.yml"
        for source, lines in yaml_cases:
            target = put(workflow, source)
            expect(1, workflow, lines)
            target.unlink()
        expect(0)
    from check_debt_ratchet import self_test as ratchet_fixtures

    ratchet_fixtures(only_prose=True)
    count = len(fixtures) + len(yaml_cases) + len(rust_items)
    print(f"check_no_prose_comments: {count} lexer fixtures and Git ceiling controls passed")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description="Check prose comment counts against their ledger")
    parser.add_argument("--repo", type=Path, default=ROOT)
    parser.add_argument("--self-test", action="store_true")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return self_test() if args.self_test else check(args.repo.resolve())
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f"check_no_prose_comments: cannot run: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
