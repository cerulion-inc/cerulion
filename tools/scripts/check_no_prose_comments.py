#!/usr/bin/env python3
import argparse
import ast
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
    "allocation gate": (("rust",), r"hot-path-alloc-(?:ok-fn|known|ok):\s*\S[^\r\n]*"),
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


def kind(path):
    if path in EXCLUDED[:2] or re.fullmatch(r"examples/.+/Cargo\.lock", path):
        return None
    if path.startswith(EXCLUDED[3:5]) or Path(path).name == "vendored_bindings.rs":
        return None
    name = Path(path).name
    suffix = Path(path).suffix
    if suffix in (".rs", ".py", ".pyi", ".sh", ".bash", ".toml"):
        return {".rs": "rust", ".py": "python", ".pyi": "python", ".sh": "shell",
                ".bash": "shell", ".toml": "toml"}[suffix]
    if (suffix in (".yml", ".yaml") and path.startswith(".github/workflows/")
            or name in ("action.yml", "action.yaml") and path.startswith(".github/actions/")):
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


def rust_findings(source):
    lexemes = list(rust_lex(source))
    tokens = [(raw, pos) for tag, raw, pos in lexemes if tag != "comment"]
    has_unsafe = any(raw == "unsafe" and (pos < 2 or source[pos - 2:pos] != "r#")
                     for raw, pos in tokens)
    line = line_resolver(source)
    if source.startswith("#!") and [raw for raw, _ in tokens[:3]] != ["#", "!", "["]:
        yield 1, "remove the Rust shebang"
    for tag, raw, pos in lexemes:
        if tag != "comment":
            continue
        if raw.startswith("//!") or (raw.startswith("///") and not raw.startswith("////")):
            continue
        lineno = line(pos)
        if not machine_comment(raw, "rust", header=(source, pos, lineno)) and not (
                has_unsafe and comment_body(raw).startswith("SAFETY:")):
            yield lineno, "remove the Rust prose comment"
    words = [raw for raw, _ in tokens]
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


def findings(path, data):
    language = kind(path)
    if language is None or language == "maybe shell" and not SHEBANG.match(os.fsdecode(data.split(b"\n", 1)[0])):
        return []
    if language == "python":
        encoding, _ = tokenize.detect_encoding(io.BytesIO(data).readline)
        return sorted(python_findings(path, data.decode(encoding)))
    source = data.decode("utf-8")
    if language == "rust":
        return sorted(rust_findings(source))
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
    print(f"check_no_prose_comments: {len(fixtures) + len(yaml_cases)} lexer fixtures and Git ceiling controls passed")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description="Check prose comment counts against their ledger")
    parser.add_argument("--repo", type=Path, default=ROOT)
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args(argv)
    try:
        return self_test() if args.self_test else check(args.repo.resolve())
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f"check_no_prose_comments: cannot run: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
