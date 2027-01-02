#!/usr/bin/env python3
import argparse
import ast
from bisect import bisect_left, bisect_right
from collections import defaultdict
from functools import cached_property
import html
import io
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import tokenize
import unicodedata
from urllib.parse import unquote, urlsplit

from doc_cli import cargo_subcommand_args, cli_error, cli_tree, python_error, python_parser
from source_lexers import ShellLexer, rust_lex, shell_comments, toml_comments, yaml_comments

ROOT = Path(__file__).resolve().parents[2]
ROOT_GUIDES = {"AGENTS.md", "CLAUDE.md"}
CORE_DOC = "docs/internals/core-testing.md"
WORKFLOW = ".github/workflows/ci.yml"
HV = ".claude/skills/verify-harness/scripts/hv.py"
VERDICT = "tools/scripts/verdict.py"
SHARD = "tools/scripts/ci_test_shard.sh"
SKILLS = (".agents/skills/", ".claude/skills/")
FENCE = re.compile(r"^\s{0,3}(`{3,}|~{3,})([^\r\n]*)$")
HEADING = re.compile(r"^ {0,3}(#{1,6})(?:[ \t]+(.*?)\s*$|$)")
SETEXT = re.compile(r"^ {0,3}(=+|-+)[ \t]*$")
CODE = re.compile(r"(?<!`)(`+)(?!`)(.*?)(?<!`)\1(?!`)")
LINK = re.compile(r"(?<!\\)\]\(\s*(<[^>\n]*>|(?:\\.|\([^()\n]*\)|[^\s()])+)|"
                  r"^\s{0,3}\[[^\]\n]+\]:[ \t]+(<[^>\n]*>|\S+)", re.M)
PATH = re.compile(r"(?:\./|/)?" +
                  r"(?:tools|crates|docs|\.github|\.agents|\.claude|\.cargo|\.config|lint|harness|src|tests|benches|examples)/" +
                  r"[A-Za-z0-9_./@+~-]*")
IGNORED = ("harness/bx/", "harness/venv/", "harness/out/", "out/", "target/")
ENV_REGEX = r"(CERULION_[A-Z0-9_]+|HV_[A-Z0-9_]+|CI_TEST_SHARD_[A-Z0-9_]+|CI_SELECTED_PACKAGES|AGENTS_TOKENS_FILE|LEAK_PATTERNS[A-Z0-9_]*)"
ENV = re.compile(r"\b" + ENV_REGEX + r"\b(?!\*)")
TEMPLATE = re.compile(r"(?<![\w.])<([A-Za-z][A-Za-z0-9_-]*(?: [A-Za-z][A-Za-z0-9_-]*)*)>(?![\w.])")
PLACEHOLDER = re.compile(r"\*|\{[^}]*\}|<[^>]*>|\.\.\.|" + chr(0x2026))
SHELL = {"bash", "sh", "shell", "zsh", "console", ""}
SHELL_PREFIXES = frozenset(("if", "then", "elif", "else", "do", "while", "until", "!", "(", "{", "export"))
WRAPPER_OPTIONS = {
    "env": ("uC", {"--unset", "--chdir"}),
    "sudo": ("aCDghprtTUuR", {"--auth-type", "--chdir", "--chroot", "--close-from", "--group",
              "--host", "--other-user", "--prompt", "--role", "--type", "--command-timeout", "--user"}),
    "exec": ("a", set()),
    "command": ("", set()),
    "time": ("fo", {"--format", "--output"}),
    "nohup": ("", set()),
}
ASSIGNMENT = re.compile(r"^([A-Za-z_][A-Za-z_0-9]*)=(.*)$", re.S)
RUBY_YAML = """
require 'psych'
require 'date'
require 'json'
source = STDIN.read
if ARGV[0] == 'workflow'
  tree = Psych.safe_load(source, permitted_classes: [Date, Time], aliases: true)
  STDOUT.write(JSON.generate(tree))
else
  Psych.parse_stream(source).children.each do |doc|
    stream = Psych::Nodes::Stream.new
    stream.children << doc
    Psych.safe_load(stream.to_yaml, permitted_classes: [Date, Time], aliases: true)
  end
end
"""


class CannotRun(Exception):
    pass


def run(root, argv, *, source=None):
    try:
        return subprocess.run(argv, cwd=root, input=source, capture_output=True, text=True, check=False)
    except OSError as exc:
        raise CannotRun(f"{argv[0]}: install the required parser or repair the checkout: {exc}") from exc


def read(path):
    return path.read_text(encoding="utf-8")


def markdown(source):
    marker, tag, first = None, "", 0
    body = []
    for no, line in enumerate(source.splitlines(), 1):
        match = FENCE.match(line)
        if marker:
            if match and match[1][0] == marker[0] and len(match[1]) >= len(marker) and not match[2].strip():
                yield first, tag, "\n".join(body) + "\n"
                marker = None
            else:
                body.append(line)
        elif match and (match[1][0] == "~" or "`" not in match[2]):
            marker, tag, first = match[1], re.split(r"[^\w+-]+", match[2].strip().lower(), maxsplit=1)[0], no
            body = []
        else:
            yield no, None, line
    if marker:
        yield first, tag, "\n".join(body) + "\n"


def heading_level(text, next_text):
    if match := HEADING.match(text):
        return len(match[1]), re.sub(r"[ \t]+#+\s*$", "", match[2] or "")
    if text.strip() and not text.lstrip().startswith(("-", ">")) and SETEXT.fullmatch(next_text):
        return (1 if "=" in next_text else 2), text.strip()
    return 0, ""


def heading_text(name):
    name = re.sub(r"!?\[([^\]]*)\]\([^)]*\)", r"\1", name)
    name = re.sub(r"<[^>]+>", "", name)
    name = CODE.sub(lambda match: match[2], name)
    name = re.sub(r"(?<!\w)(\*\*|__|\*|_|~~)(.+?)\1(?!\w)", r"\2", name)
    return html.unescape(re.sub(r"\\([^\w\s])", r"\1", name))


def slug(name):
    return "".join(
        ch for ch in heading_text(name).lower().replace(" ", "-")
        if ch in "_-" or unicodedata.category(ch)[0] in "LMN"
    )


def heading_ids(source):
    ids, counters = set(), defaultdict(int)
    lines = list(markdown(source))
    for index, (_, tag, text) in enumerate(lines):
        if tag is not None:
            continue
        following = lines[index + 1][2] if index + 1 < len(lines) and lines[index + 1][1] is None else ""
        level, name = heading_level(text, following)
        if level:
            stem = slug(name)
            candidate = stem
            while candidate in ids:
                counters[stem] += 1
                candidate = f"{stem}-{counters[stem]}"
            ids.add(candidate)
        ids.update(re.findall(r'<a\b[^>]*\b(?:id|name)=["\']([^"\']+)', text))
    return ids


def commands(source):
    source = TEMPLATE.sub(template_word, source)
    lexer = ShellLexer(source, capture=True)
    lexer.shell(capture=True)
    newlines = [m.start() for m in re.finditer("\n", source)]
    replacements = sorted(
        [(left, -right, "DOC_EXPANSION") for left, right in lexer.substitutions]
        + [(left, -right, " ") for left, right in lexer.redirections]
        + [(left, -right, "") for left, right in (*lexer.comments, *lexer.continuations)]
    )
    starts = [left for left, _, _ in replacements]
    for left, right in sorted(lexer.commands):
        pieces, start = [], left
        for i in range(bisect_left(starts, left), bisect_left(starts, right)):
            begin, neg_end, replacement = replacements[i]
            if begin >= start and -neg_end <= right:
                pieces += [source[start:begin], replacement]
                start = -neg_end
        pieces.append(source[start:right])
        text = re.sub(r"^\s*\$[ \t]+", "", "".join(pieces))
        offset = bisect_right(newlines, left - 1)
        try:
            words = shlex.split(text, comments=False)
        except ValueError as exc:
            yield offset, str(exc)
        else:
            if words:
                yield offset, words


def template_word(match):
    return "DOC_" + re.sub(r"[ -]", "_", match[1].upper())


def after_wrapper(words, index, wrapper):
    short, long = WRAPPER_OPTIONS[wrapper]
    while index < len(words):
        option = words[index]
        if option == "--":
            return index + 1
        if not option.startswith("-") or option == "-" and wrapper != "env":
            break
        index += 1
        if option.startswith("--"):
            index += option in long
        else:
            flags = option[1:]
            if wrapper == "command" and set(flags) & {"v", "V"}:
                return len(words)
            value_at = next((pos for pos, flag in enumerate(flags) if flag in short), None)
            index += value_at == len(flags) - 1
    return min(index, len(words))


def shard_error(args, packages, root):
    values = list(args)
    mode = values.pop(0) if values and values[0].startswith("-") else ""
    if mode in ("--help", "-h"):
        return "remove arguments after help" if values else None
    if mode == "--selected":
        return "pass one workspace package to --selected" if len(values) != 1 or values[0] not in packages else None
    if mode not in ("", "--check", "--list"):
        return f"unknown shard mode {mode}; use --help"
    if mode == "--check" and not values:
        return None
    if not values or values[0] not in packages:
        return "name a real workspace package"
    package = values.pop(0)
    if mode == "--check":
        index, count = "0", values.pop(0) if values else "1"
    elif len(values) >= 2:
        index, count = values[:2]
        values = values[2:]
    else:
        return "supply a shard index and count"
    for label, value in (("index", index), ("count", count)):
        if not value.startswith("DOC_") and not re.fullmatch(r"0|[1-9][0-9]*", value):
            return f"write the shard {label} as decimal without leading zeros"
    if count == "0" or (index.isdecimal() and count.isdecimal() and int(index) >= int(count)):
        return "choose a shard index from zero to count minus one"
    extras, directory = set(), None
    while values:
        value = values.pop(0)
        if value == "--with" and mode != "--check":
            if not values:
                return "name a package after --with"
            extra = values.pop(0)
            if extra not in packages or extra in extras or extra == package or index == "0":
                return "use --with on a nonzero shard with a distinct workspace package"
            extras.add(extra)
        elif value.startswith("-") or directory is not None:
            return f"unexpected shard argument {value!r}; see --help"
        else:
            directory = value
            if not value.startswith("DOC_") and not (root / value).is_dir():
                return f"point the package directory at an existing directory, not {value!r}"
    return None


def reject_json_constant(value):
    raise ValueError(f"{value} is not a JSON value")


class Oracle:
    def __init__(self, root):
        self.root = root
        listing = run(root, ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"])
        listing.check_returncode()
        self.files = set(listing.stdout.split("\0")) - {""}
        self.parsers, self.ids, self.diagnostics = {}, {}, []
        for parser in ("ruby", "bash"):
            if not shutil.which(parser):
                raise CannotRun(f"{parser}: install the required parser")
        try:
            import tomllib
        except ImportError as exc:
            raise CannotRun("tomllib: install Python 3.11 or newer") from exc
        self.toml_loads = tomllib.loads

    @cached_property
    def packages(self):
        config = self.toml_loads(read(self.root / "Cargo.toml"))["workspace"]
        excluded = {folder for pat in config.get("exclude", []) for folder in self.root.glob(pat)}
        packages = {}
        for pat in config["members"]:
            for folder in self.root.glob(pat):
                if folder in excluded:
                    continue
                manifest = self.toml_loads(read(folder / "Cargo.toml"))
                packages[manifest["package"]["name"]] = folder, manifest
        return packages

    @cached_property
    def cli(self):
        return cli_tree(self.root)

    @cached_property
    def env_vars(self):
        result = run(self.root, ["git", "grep", "-I", "-l", "-z", "-E", ENV_REGEX, "--",
                                 "*.rs", "*.py", "*.pyi", "*.sh", "*.bash", "*.toml", "*.yaml", "*.yml",
                                 "Dockerfile*", "tools/hooks/*", ":(exclude)harness/measured/**",
                                 ":(exclude)harness/provenance/**",
                                 ":(exclude)tools/scripts/check_doc_oracle.py",
                                 ":(exclude)tools/scripts/doc_cli.py"])
        if result.returncode not in (0, 1):
            raise CannotRun(result.stderr.strip())
        names = set()
        for path in filter(None, result.stdout.split("\0")):
            source = read(self.root / path)
            suffix = Path(path).suffix
            if suffix == ".rs":
                source = " ".join(raw for kind, raw, _ in rust_lex(source) if kind != "comment")
            elif suffix in (".py", ".pyi"):
                source = " ".join(token.string for token in tokenize.generate_tokens(io.StringIO(source).readline)
                                  if token.type != tokenize.COMMENT)
            else:
                lexer = {".sh": shell_comments, ".bash": shell_comments, ".toml": toml_comments,
                         ".yaml": yaml_comments, ".yml": yaml_comments}.get(suffix, shell_comments)
                parts, end = [], 0
                for left, right in lexer(source):
                    parts.append(source[end:left])
                    end = right
                source = " ".join([*parts, source[end:]])
            names.update(match[0] for match in ENV.finditer(source))
        return names

    def fail(self, doc, line, message):
        self.diagnostics.append((doc, line, message))

    def yaml(self, source, purpose):
        parsed = run(self.root, ["ruby", "-e", RUBY_YAML, purpose], source=source)
        if parsed.returncode:
            if "LoadError" in parsed.stderr:
                raise CannotRun("Ruby Psych is required; install Ruby with Psych")
            return None, parsed.stderr.splitlines()[0] if parsed.stderr else "Psych could not parse YAML"
        return json.loads(parsed.stdout) if purpose == "workflow" else None, None

    def snippet(self, doc, line, tag, content):
        try:
            if tag == "json":
                json.loads(content, parse_constant=reject_json_constant)
            elif tag in {"python", "py"}:
                ast.parse(content)
            elif tag == "toml":
                self.toml_loads(content)
            elif tag in {"yaml", "yml"}:
                _, error = self.yaml(content, "snippet")
                if error:
                    raise ValueError(error)
            elif tag in {"bash", "sh", "shell"}:
                source = TEMPLATE.sub(template_word, content)
                result = run(self.root, ["bash", "-n"], source=source)
                if result.returncode or "here-document" in result.stderr:
                    raise ValueError(result.stderr.splitlines()[0] if result.stderr else "bash -n failed")
        except (SyntaxError, ValueError) as exc:
            self.fail(doc, line, f"repair the {tag} snippet: {exc}")

    def link(self, doc, line, target):
        target = html.unescape(target.removeprefix("<").removesuffix(">"))
        target = re.sub(r"\\([^\w\s])", r"\1", target)
        try:
            url = urlsplit(target)
        except ValueError:
            self.fail(doc, line, f"repair malformed Markdown link {target!r}")
            return
        if url.scheme or url.netloc:
            return
        path, fragment = unquote(url.path), unquote(url.fragment)
        if PLACEHOLDER.search(path):
            return
        path = Path(doc).parent / path if path and not path.startswith("/") else Path(path.lstrip("/")) if path else Path(doc)
        dest = (self.root / path).resolve()
        if not dest.is_relative_to(self.root):
            self.fail(doc, line, f"point {target!r} to a path inside the repository")
            return
        relative = dest.relative_to(self.root).as_posix()
        if ignored(relative):
            return
        if not dest.exists():
            self.fail(doc, line, f"replace missing link {target!r} with its current repository path")
            return
        if fragment and dest.suffix.lower() == ".md":
            if dest not in self.ids:
                self.ids[dest] = heading_ids(read(dest))
            if fragment not in self.ids[dest]:
                self.fail(doc, line, f"replace missing anchor #{fragment} in {relative}")

    def path(self, doc, line, target):
        target = target.rstrip("/").removeprefix("./").lstrip("/")
        if ignored(target) or target in {"tools/list", "tools/call"} or PLACEHOLDER.search(target):
            return
        roots = [self.root, self.root / Path(doc).parent]
        if target.split("/", 1)[0] in {"src", "tests", "benches", "examples"}:
            roots.extend(folder for folder, _ in self.packages.values())
        if not any((root / target).exists() for root in roots):
            self.fail(doc, line, f"replace missing path {target!r} with its current repository path")

    def check_commands(self, doc, line, source, aliases, *, strict=False):
        for offset, invocation in commands(source):
            if isinstance(invocation, str):
                if strict:
                    self.fail(doc, line + offset, f"read the shell command: {invocation}")
            else:
                self.command(doc, line + offset, invocation, aliases)

    def command(self, doc, line, words, aliases):
        i, assigned = 0, {}
        while i < len(words):
            if match := ASSIGNMENT.fullmatch(words[i]):
                assigned[match[1]] = match[2]
            elif (wrapper := Path(words[i]).name) in WRAPPER_OPTIONS:
                i = after_wrapper(words, i + 1, wrapper)
                continue
            elif words[i] not in SHELL_PREFIXES:
                break
            i += 1
        if i == len(words):
            if "HV" in assigned:
                aliases["HV"] = assigned["HV"]
            return
        program, *args = words[i:]
        if program in ("$HV", "${HV}"):
            program = aliases.get("HV", program)
        if doc.startswith(".claude/skills/verify-harness/") and program == "hv.py":
            program = HV
        interpreter = Path(program).name
        if re.fullmatch(r"(python(?:\d+(?:\.\d+)?)?|bash|sh|zsh|ruby)", interpreter):
            shell = interpreter in ("bash", "sh", "zsh")
            while args and args[0].startswith(("-", "+") if shell else "-"):
                option, *args = args
                if option == "--":
                    break
                if shell:
                    if re.fullmatch(r"-[a-zA-Z]*c[a-zA-Z]*", option):
                        if args:
                            self.check_commands(doc, line, args[0], aliases.copy(), strict=True)
                        return
                    if re.fullmatch(r"[-+][a-zA-Z]*[oO]", option):
                        args = args[1:]
                elif option in ("-m", "-c", "-e"):
                    return
                elif interpreter.startswith("python") and option in ("-W", "-X"):
                    args = args[1:]
            if args:
                program, *args = args
                if program in ("$HV", "${HV}"):
                    program = aliases.get("HV", program)
        script = program.removeprefix("./")
        problem = None
        special = script in (VERDICT, VERDICT.removesuffix(".py") + ".sh", HV)
        python_script = re.fullmatch(r"tools/scripts/[^/]+\.py", script)
        if special or python_script or script == SHARD:
            if not (self.root / script).is_file():
                self.fail(doc, line, f"replace missing script {script!r} with its current repository path")
                return
        if (special and (args or script != HV)) or python_script:
            parser_path = VERDICT if script == VERDICT.removesuffix(".py") + ".sh" else script
            if parser_path not in self.parsers:
                self.parsers[parser_path] = python_parser(self.root, parser_path, required=special)
            problem = python_error(self.parsers[parser_path], args)
        elif script == SHARD:
            problem = shard_error(args, self.packages, self.root)
        elif Path(program).name == "cerulion" and not (len(args) == 1 and re.fullmatch(r"\d+\.\d+(?:\.\d+)?", args[0])):
            problem = cli_error(self.cli, args)
        elif program == "cargo":
            self.cargo(doc, line, args)
        elif not any(part.startswith("DOC_") for part in program.split("/")) and (
            PATH.fullmatch(program) or (program.startswith("./") and Path(program).suffix in (".sh", ".py", ".rb", ".bash"))
        ):
            self.path(doc, line, program)
        if problem:
            self.fail(doc, line, f"{program}: {problem}")

    def cargo(self, doc, line, args):
        args = cargo_subcommand_args(args)
        if not args or args[0] not in {"test", "build", "check", "clippy", "doc", "run"}:
            return
        verb = args[0]
        packages, tests = [], []
        for i, item in enumerate(args[1:], 1):
            if item == "--":
                break
            flag, equal, value = item.partition("=")
            if not equal:
                value = args[i + 1] if i + 1 < len(args) else ""
            if flag in ("-p", "--package"):
                packages.append(value)
            elif flag.startswith("-p") and len(flag) > 2:
                packages.append(item[2:])
            elif verb == "test" and flag == "--test":
                tests.append(value)
        for package in packages:
            if package.startswith("DOC_") or PLACEHOLDER.search(package):
                continue
            if package not in self.packages:
                self.fail(doc, line, f"cargo {verb}: replace missing workspace package {package!r}")
                continue
            base, manifest = self.packages[package]
            explicit = {t["name"]: t.get("path", f"tests/{t['name']}.rs")
                        for t in manifest.get("test", []) if "name" in t}
            for test in tests:
                if test.startswith("DOC_") or PLACEHOLDER.search(test):
                    continue
                if not ((base / explicit.get(test, f"tests/{test}.rs")).is_file()
                        or test not in explicit and (base / "tests" / test / "main.rs").is_file()):
                    self.fail(doc, line, f"cargo test: replace missing test target {package}/{test}")

    def document(self, path):
        active, lines, quarantine = [], list(markdown(read(self.root / path))), 0
        aliases = {"HV": HV} if path.startswith(".claude/skills/verify-harness/") else {}
        for i, (no, tag, text) in enumerate(lines):
            if tag is not None:
                if not quarantine:
                    self.snippet(path, no, tag, text)
                    if tag in SHELL:
                        self.check_commands(path, no + 1, text, aliases, strict=tag in {"bash", "sh", "shell", "zsh"})
                    active.append((no + 1, text))
                continue
            following = lines[i + 1][2] if i + 1 < len(lines) and lines[i + 1][1] is None else ""
            level, name = heading_level(text, following)
            if quarantine and level and level <= quarantine:
                quarantine = 0
            if level and heading_text(name).strip().casefold() == "not authority":
                if path in ROOT_GUIDES:
                    self.fail(path, no, "remove the Not authority heading from the root guide")
                elif level == 2:
                    quarantine = level
            if quarantine:
                continue
            without_code = CODE.sub(lambda match: " " * len(match[0]), text)
            for match in LINK.finditer(without_code):
                self.link(path, no, match[1] or match[2])
            for match in CODE.finditer(text):
                snippet = match[2].strip()
                if text.lstrip().startswith("|"):
                    snippet = snippet.replace(r"\|", "|")
                reference, _, fragment = snippet.partition("::")[0].partition("#")
                if PATH.fullmatch(reference):
                    if fragment:
                        self.link(path, no, f"/{reference.removeprefix('./').lstrip('/')}#{fragment}")
                    else:
                        self.path(path, no, reference)
                    continue
                self.check_commands(path, no, snippet, aliases)
            active.append((no, text))
        for no, text in active:
            for offset, line in enumerate(text.splitlines()):
                for named in {m[0] for m in ENV.finditer(line)} - self.env_vars:
                    self.fail(path, no + offset, f"replace unknown environment variable {named} with its code-defined name")

    def parity(self):
        workflow, error = self.yaml(read(self.root / WORKFLOW), "workflow")
        if error:
            self.fail(WORKFLOW, 1, f"repair the YAML workflow: {error}")
            return
        lanes = defaultdict(set)
        for job in workflow["jobs"].values():
            runner = str(job.get("runs-on", ""))
            platform = "macOS" if "macos" in runner else "Linux" if "ubuntu" in runner else ""
            for step in job.get("steps", []):
                for index, count in re.findall(r"(?m)^\s*(?:\./)?tools/scripts/ci_test_shard\.sh cerulion_core ([0-9]+) ([0-9]+)(?:\s|$)",
                                               step.get("run", "")):
                    lanes[platform].add((int(index), int(count)))
        counts = {}
        for platform in ("Linux", "macOS"):
            totals = {count for _, count in lanes[platform]}
            if len(totals) != 1 or lanes[platform] != {(i, n) for n in totals for i in range(n)}:
                self.fail(WORKFLOW, 1, f"declare a complete core shard partition for {platform}")
                continue
            counts[platform] = totals.pop()
        for path in ("AGENTS.md", CORE_DOC):
            source = read(self.root / path)
            for platform, count in counts.items():
                claims = list(re.finditer(
                    rf"(?:\b(\d+) (?:ways|(?:core |CI )?shards) on {platform}\b|"
                    rf"ci_test_shard\.sh cerulion_core (?:<shard>|[0-9]+) (\d+)\b`* on {platform}\b)",
                    source, re.IGNORECASE
                ))
                mismatch = next((m for m in claims if int(m[1] or m[2]) != count), None)
                if mismatch or (path == CORE_DOC and not claims):
                    line = source.count("\n", 0, mismatch.start()) + 1 if mismatch else 1
                    self.fail(path, line, f"document the {count} core shards on {platform} from {WORKFLOW}")
            if path in ROOT_GUIDES and len(counts) == 2:
                for match in re.finditer(r"ci_test_shard\.sh cerulion_core (?:<shard>|[0-9]+) (\d+)", source):
                    if int(match[1]) not in counts.values():
                        line = source.count("\n", 0, match.start()) + 1
                        self.fail(path, line, f"use a core shard count declared in {WORKFLOW}")
            if path == CORE_DOC and "Linux" in counts:
                for m in re.finditer(r"ci_test_shard\.sh cerulion_core 0 (\d+)", source):
                    if int(m[1]) != counts["Linux"]:
                        self.fail(path, source.count("\n", 0, m.start()) + 1, "use the Linux CI shard count in the run recipe")


def ignored(path):
    return path.rstrip("/") in {prefix.rstrip("/") for prefix in IGNORED} or path.startswith(IGNORED) or "/target/" in path


def scope(path):
    return (Path(path).name in ROOT_GUIDES or path == "README.md"
            or path.endswith(".md") and (path.startswith(SKILLS) or
                re.fullmatch(r"docs/(?:internals/)?[^/]+\.md", path)))


def check(root):
    if not root.is_dir():
        raise CannotRun(f"{root}: missing repository directory")
    oracle = Oracle(root)
    documents = {path for path in oracle.files if scope(path)} | ROOT_GUIDES | {"README.md", CORE_DOC}
    for path in sorted(documents):
        oracle.document(path)
    oracle.parity()
    for doc, line, message in sorted(set(oracle.diagnostics)):
        print(f"{doc}:{line}: {message}", file=sys.stderr)
    if oracle.diagnostics:
        return 1
    print(f"check_doc_oracle: validated {len(documents)} documents")
    return 0


def self_test():
    for parser in ("ruby", "bash"):
        if not shutil.which(parser):
            raise CannotRun(f"{parser}: install the required parser")
    try:
        import tomllib  # noqa: F401
    except ImportError as exc:
        raise CannotRun("tomllib: install Python 3.11 or newer") from exc
    guides = {
        "AGENTS.md": "# Guide\n\nSee [core CI shards](docs/internals/core-testing.md).\n",
        "CLAUDE.md": "@AGENTS.md\n",
        CORE_DOC: "# Core\n\nCI shards core 8 ways on Linux and 9 ways on macOS.\n",
        "README.md": (
            "# Root\n\n[anchor](#a-flag-1) [root](/docs/internals/core-testing.md#core)\n"
            "[paren](<docs/one (two).md>)\n\n## A `flag`!\n\n## A `flag`!\n"
            "\n```yaml\na: 1\n---\nb: 2\n```\n"
            "\n```BaSh\n./tools/scripts/verdict.sh --fast && cerulion graph run sample --single-process\n"
            "cargo test -p cerulion_core --test sample\n```\n"
            "\n```\n./tools/scripts/ci_test_shard.sh cerulion_core <shard> 8\n```\n"
            "\n`CERULION_FIXTURE`\n"
        ),
    }
    skill = ".claude/skills/verify-harness/SKILL.md"
    guides[skill] = "# Harness\n\n`$HV up --port 8000`\n"
    prefixes = (
        "env -i", "env -u FOO", "env -iuFOO", "env --unset=FOO", "sudo -E", "sudo -Eu root",
        "command -p", "time -p", "exec -a name", "nohup --",
        ">/dev/null", "2>&1", "<in", "1>>out", "> /dev/null", '> "file name" 2>&1',
        "env -i >/dev/null command -p",
    )
    shells = ("bash -e -o pipefail", "bash +o pipefail", "bash -O extglob", "bash +O extglob", "sh -e -o errexit")
    bad_command = "./tools/scripts/verdict.sh --bogus"
    probes = (
        ("AGENTS.md", "[missing](docs/not-there.md)", "missing link"),
        (skill, "[missing](missing.md)", "missing link"),
        ("README.md", "[missing](#a-flag-2)", "missing anchor"),
        ("README.md", "`tools/scripts/no_file.py`", "missing path"),
        ("README.md", "`python3 -B tools/scripts/no_file.py`", "missing script"),
        ("README.md", "`cargo test -p cerulion_core --test no_test`", "missing test target"),
        ("README.md", "`cargo test -p no_such_pkg`", "missing workspace package"),
        ("README.md", "`cargo --locked build -p no_such_pkg`", "missing workspace package"),
        ("README.md", "`cargo +stable -q --verbose -v --offline --frozen --quiet --color always "
                      "--manifest-path ./Cargo.toml check -p no_such_pkg`", "missing workspace package"),
        *(("AGENTS.md", f"`cargo {verb} {option}`", "missing workspace package")
          for verb in ("build", "check", "clippy", "doc", "run")
          for option in ("-p no_such_pkg", "-pno_such_pkg")),
        ("AGENTS.md", "`python3 -I -B tools/scripts/run_harness_tests.py --bogus`", "unrecognized arguments"),
        ("AGENTS.md", "`python3 -W ignore tools/scripts/run_harness_tests.py --bogus`", "unrecognized arguments"),
        ("AGENTS.md", "`python3 -X dev -Wignore tools/scripts/run_harness_tests.py --bogus`", "unrecognized arguments"),
        ("AGENTS.md", "`./tools/scripts/run_harness_tests.py --bogus`", "unrecognized arguments"),
        ("AGENTS.md", "`src/no_such_file.rs`", "missing path"),
        ("AGENTS.md", "`tests/no_such_file.rs`", "missing path"),
        ("AGENTS.md", "`benches/no_such_file.rs`", "missing path"),
        ("AGENTS.md", "`examples/no_such_file.rs`", "missing path"),
        ("AGENTS.md", "[source](src/no_such_file.rs)", "missing link"),
        ("AGENTS.md", fence("PyThOn", "def incomplete(: pass"), "repair the python snippet"),
        ("README.md", fence("pY", "if value:\nprint(value)"), "repair the py snippet"),
        ("README.md", "`cargo test -pcerulion_core --test no_such`", "missing test target"),
        ("README.md", fence("bash", "bash -c 'true\n./tools/scripts/verdict.sh --bogus'"), "unrecognized arguments"),
        *(("README.md", fence("bash", f"{prefix} {bad_command}"), "unrecognized arguments") for prefix in prefixes),
        *(("README.md", fence("bash", f"{shell} -c '{bad_command}'"), "unrecognized arguments") for shell in shells),
        ("README.md", fence("bash", 'cargo test -p "cerulion_core"\n'
                                     'cerulion graph run "two\nlines" --bogus'), "has no --bogus"),
        ("README.md", fence("bash", "x=$(cerulion graph run --bogus)"), "has no --bogus"),
        ("README.md", fence("bash", 'x="$(printf %s "$(cerulion graph run --bogus)")"'), "has no --bogus"),
        ("README.md", fence("bash", "if ./tools/scripts/verdict.sh --bogus; then true; fi"), "unrecognized arguments"),
        ("README.md", fence("bash", "! ./tools/scripts/verdict.sh --bogus"), "unrecognized arguments"),
        ("README.md", fence("bash", "( ./tools/scripts/verdict.sh --bogus )"), "unrecognized arguments"),
        ("README.md", fence("BaSh", "true && ./tools/scripts/verdict.sh --bogus-flag"), "unrecognized arguments"),
        ("README.md", fence("", "./tools/scripts/verdict.sh --fast --selftest"), "not allowed"),
        ("README.md", "`./tools/scripts/verdict.sh stray`", "unrecognized arguments"),
        (skill, fence("", "true && $HV up --bogus-flag"), "unrecognized arguments"),
        (skill, "`$HV bogus`", "invalid choice"),
        ("README.md", fence("bash", f"HV={HV}\n$HV up --bogus"), "unrecognized arguments"),
        ("README.md", f"`HV=./{HV}`\n\n`python3 \"${{HV}}\" up --bogus`", "unrecognized arguments"),
        ("README.md", fence("BASH", "true && cerulion graph run --bogus-flag"), "has no --bogus-flag"),
        ("README.md", fence("", "true; cerulion graph run --bogus-flag"), "has no --bogus-flag"),
        ("README.md", "`cerulion graph missing`", "no 'missing' subcommand"),
        ("README.md", "`cerulion graph run --test-only-flag`", "no --test-only-flag"),
        ("README.md", "`./tools/scripts/ci_test_shard.sh cerulion_core 08 9`", "leading zeros"),
        ("README.md", "`./tools/scripts/ci_test_shard.sh cerulion_core 8 8`", "index from zero"),
        ("README.md", "`CERULION_NO_SUCH_ENV`", "unknown environment variable"),
        ("README.md", fence("JSON", '{"missing": }'), "repair the json snippet"),
        ("README.md", fence("json,ignore", "{bad:"), "repair the json snippet"),
        ("README.md", fence("json", '{"number": NaN}'), "not a JSON value"),
        ("README.md", fence("TOML", 'missing ='), "repair the toml snippet"),
        ("README.md", fence("YAML", "key: ok\n---\nkey: ["), "repair the yaml snippet"),
        ("README.md", fence("BASH", "echo <name>\nif ( true"), "repair the bash snippet"),
        ("AGENTS.md", "## Not authority\n[hidden](no.md)", "remove the Not authority heading"),
        ("CLAUDE.md", "# NOT AUTHORITY", "remove the Not authority heading"),
    )
    with tempfile.TemporaryDirectory(prefix="doc-oracle-", dir="/tmp") as directory:
        root = Path(directory)
        subprocess.run(["git", "init", "-q", root], check=True)

        def put(path, body):
            dest = root / path
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_text(body, encoding="utf-8")

        for path, contents in guides.items():
            put(path, contents)
        put("docs/one (two).md", "# One\n")
        put("Cargo.toml", '[workspace]\nmembers = ["crates/cerulion_core"]\n')
        put("crates/cerulion_core/Cargo.toml", '[package]\nname = "cerulion_core"\n')
        put("crates/cerulion_core/tests/sample.rs", "")
        put("crates/cerulion_cli/src/cli.rs", """
#[derive(Parser)]
struct Cli {
    #[command(subcommand)]
    command: Commands,
}
#[derive(Subcommand)]
pub enum Commands {
    Graph {
        #[command(subcommand)]
        action: GraphAction,
    },
}
#[derive(Subcommand)]
pub enum GraphAction {
    Run {
        #[arg(long)]
        single_process: bool,
    },
}
const ENV: &str = "CERULION_FIXTURE";
// Obsolete: CERULION_NO_SUCH_ENV
const IGNORE: &str = r#"#[arg(long = "test-only-flag")]"#;
""")
        workflow = {"jobs": {
            platform: {"runs-on": f"{platform}-latest", "steps": [
                {"run": f"./{SHARD} cerulion_core {index} {count}"} for index in range(count)
            ]}
            for platform, count in (("ubuntu", 8), ("macos", 9))
        }}
        put(WORKFLOW, json.dumps(workflow))
        env_comment = "CERULION_SMUGGLED_IN_YAML_COMMENT"
        env_literal = "CERULION_YAML_LITERAL"
        put(".github/workflows/fake.yml", f"steps:\n  - run: |\n      echo ${env_literal}\n    # {env_comment}\n")
        put(SHARD, "#!/bin/bash\n")
        put(VERDICT.removesuffix(".py") + ".sh", "#!/bin/bash\n")
        for path in (HV, VERDICT, "tools/scripts/check_debt_ratchet.py",
                     "tools/scripts/check_public_surface.py", "tools/scripts/check_no_prose_comments.py",
                     "tools/scripts/source_lexers.py", "tools/scripts/policy_toml.py",
                     "tools/scripts/check_doc_oracle.py", "tools/scripts/doc_cli.py", "tools/scripts/run_harness_tests.py"):
            put(path, read(ROOT / path))
        subprocess.run(["git", "add", "."], cwd=root, check=True)
        command = [sys.executable, "-B", __file__, "--repo"]

        def expect(code, message=None, repo=root):
            result = subprocess.run([*command, repo], text=True, capture_output=True)
            if result.returncode != code or message and message not in result.stderr:
                raise AssertionError(f"expected exit {code} and {message!r}\n{result.stdout}{result.stderr}")

        expect(0)
        if env_comment in (env_names := Oracle(root).env_vars) or env_literal not in env_names:
            raise AssertionError("workflow environment names must come from scalar content, not comments")
        put("README.md", guides["README.md"] + f"\n`{env_comment}`\n")
        expect(1, f"unknown environment variable {env_comment}")
        put("README.md", guides["README.md"] + "\n" + fence("bash", "command -v './tools/scripts/verdict.sh' --bogus")
            + "\n" + fence("bash", "./tools/scripts/verdict.sh --fast 2>&1 >/dev/null"))
        expect(0)
        put("README.md", guides["README.md"])
        for path, addition, message in probes:
            put(path, guides[path] + "\n" + addition + "\n")
            expect(1, message)
            put(path, guides[path])
        fixture_source = root / "crates/cerulion_cli/src/cli.rs"
        fixture_source.write_text(read(fixture_source).replace('const ENV: &str = "CERULION_FIXTURE";', ""),
                                  encoding="utf-8")
        expect(1, "unknown environment variable CERULION_FIXTURE")
        put("crates/cerulion_cli/src/cli.rs", read(fixture_source) + '\nconst ENV: &str = "CERULION_FIXTURE";\n')
        for path in ("AGENTS.md", CORE_DOC):
            put(path, guides[path] + "\nCI shards core 4 ways on Linux.\n")
            expect(1, "document the 8 core shards")
            put(path, guides[path])
        put(CORE_DOC, guides[CORE_DOC] + "\nci_test_shard.sh cerulion_core <shard> 9 on Linux\n")
        expect(1, "document the 8 core shards")
        put(CORE_DOC, guides[CORE_DOC])
        put("AGENTS.md", guides["AGENTS.md"] + "\n`./tools/scripts/ci_test_shard.sh cerulion_core <shard> 4`\n")
        expect(1, "use a core shard count")
        put("AGENTS.md", guides["AGENTS.md"])
        put("README.md", guides["README.md"] + "\n## Not authority\n[archived](no.md)\n")
        expect(0)
        put("README.md", guides["README.md"] + "\n## Not authority\n[archived](no.md)\n## Active\n[bad](no.md)\n")
        expect(1, "missing link")
        expect(2, "missing repository directory", root / "absent")
    print(f"check_doc_oracle: {len(probes) + 8} refusal fixtures and clean controls passed")
    return 0


def fence(tag, contents):
    return f"```{tag}\n{contents}\n```"


def build_parser():
    parser = argparse.ArgumentParser(description="Verify repository documentation against live contracts")
    parser.add_argument("--repo", type=Path, default=ROOT)
    parser.add_argument("--self-test", action="store_true")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return self_test() if args.self_test else check(args.repo.resolve())
    except (CannotRun, OSError, ValueError, KeyError, ImportError, SyntaxError,
            tokenize.TokenError, subprocess.CalledProcessError) as exc:
        print(f"check_doc_oracle: cannot run: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
