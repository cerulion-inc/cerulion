#!/usr/bin/env python3

import os
import re
import subprocess
import unicodedata
import sys
import tempfile

DASHES = "\u2013\u2014"
DASH_RE = re.compile("[" + DASHES + "]")

TRACKER_RE = re.compile(r"\b[C]ER-[0-9]+\b")
TODO_OWNER_RE = re.compile(r"\b(TODO|FIXME)\(([A-Za-z][A-Za-z0-9_.]*)\)")
PICTOGRAPH_RE = re.compile(
    "["
    "\U0001F000-\U0001FAFF"
    "\u26a0"
    "\u2705\u2714\u274c\u2716\u2718"
    "\u2b50\u2757\u2764\u2728"
    "\ufe0f"
    "]")
ENTITY_FILE = "tools/scripts/public_surface_entity.txt"
LEGAL_SUFFIX_WORDS = (
    "Inc", "Inc.", "Incorporated", "Corp", "Corp.", "Corporation", "Co.",
    "LLC", "LLP", "Ltd", "Ltd.", "Limited", "PLC", "GmbH", "AG",
    "S.A.", "B.V.", "AB", "Oy", "A/S")
LEGAL_SUFFIX = (r"(?:" + "|".join(re.escape(w) for w in sorted(LEGAL_SUFFIX_WORDS, key=len, reverse=True))
                + r")(?!\w)")

LEGAL_NAME_CHARS = frozenset(
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789 &.,-'/()"
) | frozenset("".join(LEGAL_SUFFIX_WORDS))
LEGAL_SPACE = r"[ \t\u00a0\u202f]"
LEGAL_GAP = (r"(?:" + LEGAL_SPACE + r"+|" + LEGAL_SPACE + r"*," + LEGAL_SPACE + r"*|"
             + LEGAL_SPACE + r"*,?" + LEGAL_SPACE + r"*\r?\n" + LEGAL_SPACE + r"*(?:[>#*/!;%]+" + LEGAL_SPACE + r"*)?)")

ALLOW_FILE = "tools/scripts/public_surface_allow.txt"
PHRASES_FILE = "tools/scripts/public_surface_phrases.txt"
LEDGER_FILE = "tools/scripts/public_surface_dash_ledger.txt"
WORKSTATE_FILE = "tools/scripts/public_surface_workstate.txt"
WORKSTATE_LEDGER_FILE = "tools/scripts/public_surface_workstate_ledger.txt"
CLI_FILE = "crates/cerulion_cli/src/cli.rs"
CLI_FAMILIES_DIR = "crates/cerulion_cli/src/families/"
CLI_FAMILIES_MOD = CLI_FAMILIES_DIR + "mod.rs"
CLI_NESTED_DIR = CLI_FAMILIES_DIR + "nested/"
CLI_NESTED_MOD = CLI_NESTED_DIR + "mod.rs"
DATA_FILES = (ALLOW_FILE, PHRASES_FILE, LEDGER_FILE, WORKSTATE_FILE, WORKSTATE_LEDGER_FILE, ENTITY_FILE)

NEVER_EXCUSED = ("is written nowhere in shipped text",)

CLASSES = (
    "examples-shape",
    "docs-refs",
    "unreferenced-media",
    "bench-citation",
    "shipped-text",
    "work-state",
    "numbers-without-data",
    "agent-file-ref",
    "string-literal-rewrite",
)

REMEDIES = {
    "examples-shape": "an example is a workspace (Cargo.toml, graphs/*.yaml, one #[cerulion_node] "
    "type per nodes/<type>/ crate) run through the cerulion verbs; several node types in one "
    "file, a graph built in code and runtime-API construction belong under tests/ only "
    "(AGENTS.md: 'Shipped surface' rules)",
    "docs-refs": "docs name only verbs, flags, paths and files that exist: fix the link or "
    "path, spell the verb as the CLI defines it, and write post-move paths (crates/..., "
    "tools/scripts/..., docs/user-api.md) (AGENTS.md: 'Shipped surface' rules)",
    "unreferenced-media": "every file under docs/media/ is used by README.md or a docs page; "
    "delete an unused asset (a removal is a maintainer ruling) or reference it "
    "(AGENTS.md: 'Shipped surface' rules)",
    "bench-citation": "every results package and every bench tree is named by the pages that "
    "cite benchmarks (README.md, docs/PERFORMANCE.md, docs/benchmarks/README.md, "
    "benches/README.md); cite it or remove it by ruling (AGENTS.md: 'Shipped surface' rules)",
    "shipped-text": "shipped text carries no typographic dash, no tracker id outside "
    "CHANGELOG.md, no TODO(<owner>) and no claim the README contradicts; fix each site by hand "
    "(AGENTS.md: 'Shipped surface' rules)",
    "work-state": "shipped text describes the product to its user: what works, what is "
    "experimental, what is not supported, what to do. It never reports how the project was "
    "built: who decided, which plan step or review round a line came from, which machine a "
    "test ran on, or what is still on a to-do list. Rewrite each line by hand (the note per "
    "key says what to write instead; the patterns are " + WORKSTATE_FILE + "), then lower the "
    "file's line in " + WORKSTATE_LEDGER_FILE + "; a user-facing page reads zero "
    "(AGENTS.md: 'Shipped surface' rules)",
    "numbers-without-data": "a figure on a user-facing page must appear, spelled the same, in "
    "a shipped package under docs/benchmarks/results/ (a CSV, HEADLINE.md or the package "
    "README.md); print the package's spelling or ship the package "
    "(AGENTS.md: 'Shipped surface' rules)",
    "agent-file-ref": "a user-facing page never names an agent instruction file: drop the "
    "`AGENTS.md` or `CLAUDE.md` mention and write what the reader needs in the page's own "
    "words (AGENTS.md: 'Shipped surface' rules)",
    "string-literal-rewrite": "a bulk edit never rewrites the inside of a string literal; fix "
    "each literal by hand and run the tests that read it (AGENTS.md: 'Shipped surface' rules)",
}


class CannotRun(Exception):
    pass


class Finding:
    __slots__ = ("cls", "path", "line", "message")

    def __init__(self, cls, path, line, message):
        self.cls = cls
        self.path = path
        self.line = line
        self.message = message

    def render(self):
        return "%s:%d: %s: %s" % (self.path, self.line, self.cls, self.message)




def tracked_files(root):
    try:
        out = subprocess.run(
            ["git", "-C", root, "ls-files", "-z", "--cached"],
            capture_output=True,
            check=False,
        )
    except OSError as exc:
        raise CannotRun("git is not runnable: %s" % exc)
    if out.returncode != 0:
        raise CannotRun("git ls-files failed at %s: %s" % (root, out.stderr.decode("utf-8", "replace").strip()))
    files = [p.decode("utf-8", "surrogateescape") for p in out.stdout.split(b"\0") if p]
    return sorted(f for f in files if os.path.isfile(os.path.join(root, f)))


_text_cache = {}


def read_text(root, rel):
    key = (root, rel)
    if key in _text_cache:
        return _text_cache[key]
    full = os.path.join(root, rel)
    try:
        with open(full, "rb") as fh:
            raw = fh.read()
    except OSError as exc:
        raise CannotRun("cannot read %s: %s" % (rel, exc))
    if b"\0" in raw[:8192]:
        _text_cache[key] = None
        return None
    txt = raw.decode("utf-8", "replace")
    _text_cache[key] = txt
    return txt


def is_test_path(rel):
    return bool(re.search(r"(^|/)tests/|^crates/test_fixtures/|(^|/)tests\.rs$", rel))


def in_docs_set(rel):
    if not rel.endswith(".md"):
        return False
    base = os.path.basename(rel)
    return base in ("README.md", "AGENTS.md") or rel.startswith((
        "docs/", "examples/", ".agents/skills/verify-cerulion/",
    ))




RUST_BOUNDARY = re.compile(r"""//|/\*|["']|b(?=[r"])|r(?=[#"])""")
RUST_RAW_OPEN = re.compile(r'b?r(#*)"')
RUST_BLANK = re.compile(r"[^\n]")


def lex_rust(src, keep_strings=False):
    n = len(src)
    out = list(src)
    literals = []
    i = 0
    line = 1

    def blank(a, b):
        out[a:b] = RUST_BLANK.sub(" ", src[a:b])

    while match := RUST_BOUNDARY.search(src, i):
        start = match.start()
        line += src.count("\n", i, start)
        i = start
        c = src[i]
        if src.startswith("//", i):
            j = src.find("\n", i)
            j = n if j < 0 else j
            blank(i, j)
            i = j
            continue
        if src.startswith("/*", i):
            depth = 1
            j = i + 2
            while j < n and depth:
                if src.startswith("/*", j):
                    depth += 1
                    j += 2
                elif src.startswith("*/", j):
                    depth -= 1
                    j += 2
                else:
                    j += 1
            line += src.count("\n", i, j)
            blank(i, j)
            i = j
            continue
        m = RUST_RAW_OPEN.match(src, i, i + 8)
        if m:
            hashes = m.group(1)
            start = i + len(m.group(0))
            end = src.find('"' + hashes, start)
            end = n if end < 0 else end
            body = src[start:end]
            literals.append((line, body))
            line += body.count("\n")
            if not keep_strings:
                blank(start, end)
            i = end + 1 + len(hashes)
            continue
        if c == '"' or (c == "b" and i + 1 < n and src[i + 1] == '"'):
            i += 2 if c == "b" else 1
            start = i
            while i < n and src[i] != '"':
                if src[i] == "\\":
                    i += 1
                if i < n and src[i] == "\n":
                    line += 1
                i += 1
            literals.append((line - src.count("\n", start, i), src[start:i]))
            if not keep_strings:
                blank(start, i)
            i += 1
            continue
        if c == "'":
            if i + 2 < n and (src[i + 2] == "'" or src[i + 1] == "\\"):
                j = src.find("'", i + 2 if src[i + 1] != "\\" else i + 3)
                if j > 0:
                    if not keep_strings:
                        blank(i + 1, j)
                    i = j + 1
                    continue
            i += 1
            continue
        i += 1
    return "".join(out), literals


def cfg_test_regions(code_view):
    lines = code_view.split("\n")
    regions = []
    i = 0
    while i < len(lines):
        attribute = re.match(r"\s*#\[cfg\(test\)\]", lines[i])
        if attribute:
            j, item = i, lines[i][attribute.end():]
            if not item.strip():
                j += 1
                while j < len(lines) and re.match(r"\s*#\[", lines[j]):
                    j += 1
                item = lines[j] if j < len(lines) else ""
            if re.match(r"\s*(pub(\([^)]*\))?\s+)?mod\s+\w+", item):
                depth = 0
                opened = False
                k = j
                while k < len(lines):
                    line = item if k == j else lines[k]
                    if not opened:
                        delimiter = re.search(r"[{;]", line)
                        if not delimiter:
                            k += 1
                            continue
                        if delimiter[0] == ";":
                            break
                        opened = True
                    depth += line.count("{") - line.count("}")
                    if depth <= 0:
                        break
                    k += 1
                if opened:
                    regions.append((i + 1, k + 1))
                i = k + 1
                continue
        i += 1
    return regions


def in_regions(line, regions):
    return any(a <= line <= b for a, b in regions)



FENCE_RE = re.compile(r"^(```|~~~).*?^\1[ \t]*$", re.M | re.S)
SPAN_RE = re.compile(r"`[^`\n]+`")


def md_code_regions(txt):
    out = []
    for m in FENCE_RE.finditer(txt):
        out.append((m.start(), m.end(), m.group(0)))
    covered = [(a, b) for a, b, _ in out]
    for m in SPAN_RE.finditer(txt):
        if not any(a <= m.start() < b for a, b in covered):
            out.append((m.start(), m.end(), m.group(0)))
    return out


def md_prose(txt):
    chars = list(txt)
    for a, b, _ in md_code_regions(txt):
        for k in range(a, b):
            if chars[k] != "\n":
                chars[k] = " "
    return "".join(chars)


def line_of(txt, offset):
    return txt.count("\n", 0, offset) + 1




def load_allow(root):
    rel = ALLOW_FILE
    full = os.path.join(root, rel)
    if not os.path.isfile(full):
        return []
    entries = []
    with open(full, encoding="utf-8") as fh:
        for no, raw in enumerate(fh, 1):
            s = raw.strip()
            if not s or s.startswith("#"):
                continue
            parts = [p.strip() for p in s.split("|")]
            if len(parts) != 4 or not all(parts):
                raise CannotRun("%s:%d: an allow entry is `<path> | <class> | <match> | <reason>`" % (rel, no))
            path, cls, match, reason = parts
            if cls not in CLASSES:
                raise CannotRun("%s:%d: unknown class %r" % (rel, no, cls))
            if len(reason) < 12:
                raise CannotRun("%s:%d: the reason must say why (at least 12 characters)" % (rel, no))
            if cls == "work-state" and match == "*":
                raise CannotRun("%s:%d: a work-state entry names the one finding it excuses; `*` would waive the whole file" % (rel, no))
            entries.append({"path": path, "cls": cls, "match": match, "reason": reason, "line": no, "used": 0})
    return entries


def load_phrases(root):
    candidates = [os.path.join(root, PHRASES_FILE), os.path.join(os.path.dirname(os.path.abspath(__file__)), "public_surface_phrases.txt")]
    for full in candidates:
        if os.path.isfile(full):
            phrases = []
            with open(full, encoding="utf-8") as fh:
                for raw in fh:
                    s = raw.strip()
                    if s and not s.startswith("#"):
                        phrases.append(s)
            if not phrases:
                raise CannotRun("%s holds no phrase: an empty list would pass every claim" % full)
            return phrases
    raise CannotRun("no phrase list found (%s)" % PHRASES_FILE)


def load_ledger(root):
    full = os.path.join(root, LEDGER_FILE)
    if not os.path.isfile(full):
        return {}
    ledger = {}
    with open(full, encoding="utf-8") as fh:
        for no, raw in enumerate(fh, 1):
            s = raw.strip()
            if not s or s.startswith("#"):
                continue
            m = re.match(r"(\d+)\s+(\S.*)$", s)
            if not m:
                raise CannotRun("%s:%d: a ledger line is `<count> <path>`" % (LEDGER_FILE, no))
            ledger[m.group(2)] = int(m.group(1))
    return ledger


LEDGER_HEADER = """# Dash ledger for tools/scripts/check_public_surface.sh (class shipped-text).
# `<count> <path>`: the count of typographic dashes (U+2013, U+2014)
# in each shipped file. Missing rows allow none. Lower or remove a row when
# its count drops. Never raise a ceiling.
# `check_public_surface.sh --regenerate-dash-ledger` rewrites the ceilings
# from the tree for a dedicated cleanup.
"""



GRAPH_IN_CODE_RE = re.compile(
    r"GraphRuntime::build|TransportManager::(?:init|get_or_init)|Box<dyn NodeEntry>|\bparse_graph\("
)
CARGO_EXAMPLE_RE = re.compile(r"cargo\s+(?:run|test)\b[^\n`]*--example\b")
NODE_DECL_RE = re.compile(r"^[ \t]*#\[cerulion_node(?:\(|\])", re.M)


def check_examples_shape(root, files):
    findings = []
    ex_dirs = sorted({f.split("/")[1] for f in files if f.startswith("examples/") and f.count("/") >= 2})
    for name in ex_dirs:
        base = "examples/%s/" % name
        members = [f for f in files if f.startswith(base)]
        anchor = base + "Cargo.toml"
        if anchor not in members:
            findings.append(Finding("examples-shape", base.rstrip("/"), 1, "no Cargo.toml: an example is a workspace"))
        if not any(re.match(re.escape(base) + r"graphs/[^/]+\.yaml$", f) for f in members):
            findings.append(Finding("examples-shape", base.rstrip("/"), 1, "no graphs/*.yaml: wiring lives in graph YAML"))
        libs = [f for f in members if re.match(re.escape(base) + r"nodes/[^/]+/src/lib\.rs$", f)]
        if not libs:
            findings.append(Finding("examples-shape", base.rstrip("/"), 1, "no nodes/<type>/src/lib.rs: one node type per crate"))
        for lib in libs:
            src = lib.rsplit("/", 1)[0] + "/"
            count = 0
            for f in members:
                if f.startswith(src) and f.endswith(".rs") and not is_test_path(f):
                    txt = read_text(root, f)
                    if txt is not None:
                        code, _ = lex_rust(txt)
                        regions = cfg_test_regions(code)
                        count += sum(not in_regions(line_of(code, m.start()), regions)
                                     for m in NODE_DECL_RE.finditer(code))
            if count != 1:
                findings.append(Finding("examples-shape", lib, 1, "declares %d #[cerulion_node] types; exactly one per nodes/<type>/ crate" % count))
    for f in files:
        if not f.endswith(".rs") or is_test_path(f):
            continue
        if not (f.startswith("examples/") or re.match(r"crates/[^/]+/examples/", f)):
            continue
        txt = read_text(root, f)
        if txt is None:
            continue
        code, _ = lex_rust(txt)
        regions = cfg_test_regions(code)
        for m in GRAPH_IN_CODE_RE.finditer(code):
            ln = line_of(code, m.start())
            if in_regions(ln, regions):
                continue
            findings.append(Finding("examples-shape", f, ln, "graph built in code (%s); a user never drives the runtime, only tests do" % m.group(0)))
    for f in files:
        if not in_docs_set(f):
            continue
        txt = read_text(root, f)
        if txt is None:
            continue
        for m in CARGO_EXAMPLE_RE.finditer(txt):
            findings.append(Finding("examples-shape", f, line_of(txt, m.start()), "`cargo ... --example` is not how a user runs an example; examples run through the cerulion verbs"))
    return findings



LINK_RE = re.compile(r"!?\[[^\]]*\]\(\s*(<[^>]*>|[^)\s]+)(?:\s+\"[^\"]*\")?\s*\)|^[ \t]*\[[^\]]+\]:[ \t]+(\S+)", re.M)
HTML_ATTR_RE = re.compile(r"\b(src|srcset|href)\s*=\s*\"([^\"]*)\"", re.I)
PLACEHOLDER_RE = re.compile(r"^[A-Z][A-Z0-9]*(?:_[A-Z0-9]+)+$")


def kebab(name):
    return re.sub(r"(?<=[a-z0-9])(?=[A-Z])", "-", name).lower()


FAMILY_ENUM_RE = re.compile(r"^#\[derive\([^)\n]*\bSubcommand\b[^)\n]*\)\]\n(?:#\[[^\n]*\n)*(?:pub(?:\([a-z]+\))? )?enum (\w+) \{\n(.*?)\n\}\n", re.S | re.M)


NESTED_PARENT_RE = re.compile(r'^const PARENT: &str = "([a-z][a-z0-9-]*)";$', re.M)


def code_matches(pattern, src):
    kept, blanked = [], []
    for k, b in zip(lex_rust(src, keep_strings=True)[0].split("\n"), lex_rust(src)[0].split("\n")):
        n = len(k.rstrip())
        kept.append(k[:n])
        blanked.append(b[:n])
    view, code = "\n".join(kept), "\n".join(blanked)
    return [m for m in pattern.finditer(view) if code[m.start()] == view[m.start()]]


def module_verbs(path, fsrc):
    fam = parse_enums(code_matches(FAMILY_ENUM_RE, fsrc))
    nested = {d["sub"] for variants in fam.values() for d in variants.values()}
    roots = [e for e in fam if e not in nested]
    if not roots:
        raise CannotRun("%s: no `#[derive(Subcommand)]` enum found; the verb parser no longer understands this verb family" % path)
    if len(roots) > 1:
        raise CannotRun("%s: %d `Subcommand` enums nest in no other (%s); a verb family has exactly one top-level verb enum" % (path, len(roots), ", ".join(sorted(roots))))
    return build_tree(fam, roots[0])


def parse_cli_tree(src, family_srcs=(), nested_srcs=()):
    enums = parse_enums(re.finditer(r"#\[derive\(Subcommand\)\]\s*\n(?:[^\n]*\n)*?pub enum (\w+) \{\n(.*?)\n\}\n", src, re.S))
    if "Commands" not in enums:
        raise CannotRun("%s: no `#[derive(Subcommand)] pub enum Commands` found; the verb parser no longer understands the CLI" % CLI_FILE)
    tree = build_tree(enums, "Commands")
    for path, fsrc in family_srcs:
        for verb, node in module_verbs(path, fsrc).items():
            if verb in tree:
                raise CannotRun("%s: the verb `%s` is defined twice" % (path, verb))
            tree[verb] = node
    for path, fsrc in nested_srcs:
        parents = code_matches(NESTED_PARENT_RE, fsrc)
        if len(parents) != 1:
            raise CannotRun("%s: a nested verb set declares %d `const PARENT: &str = \"<verb>\";` lines, expected exactly one, so its parent verb cannot be established" % (path, len(parents)))
        parent = parents[0]
        if parent.group(1) not in tree:
            raise CannotRun("%s: nested verbs are added under `%s`, which is not a verb" % (path, parent.group(1)))
        target = tree[parent.group(1)]
        for verb, node in module_verbs(path, fsrc).items():
            if verb in target:
                raise CannotRun("%s: the verb `%s %s` is defined twice" % (path, parent.group(1), verb))
            target[verb] = node
    return tree


FAMILIES_LIST_RE = re.compile(r"^pub(?:\([a-z]+\))? static FAMILIES: &\[&dyn VerbFamily\] =\s*&\[(.*?)\];", re.S | re.M)
FAMILY_ENTRY_RE = re.compile(r"&\s*(\w+)::\w+")
FAMILY_MOD_RE = re.compile(r"^(?:pub(?:\([a-z]+\))? )?mod (\w+);", re.M)


NESTED_LIST_RE = re.compile(r"^pub(?:\([a-z]+\))? static NESTED: &\[&dyn NestedVerbs\] =\s*&\[(.*?)\];", re.S | re.M)


def registered_family_paths(mod_src, files):
    return registered_module_paths(mod_src, files, CLI_FAMILIES_MOD, FAMILIES_LIST_RE,
                                   "static FAMILIES: &[&dyn VerbFamily]", "FAMILIES",
                                   exclude=(CLI_NESTED_DIR,))


def registered_nested_paths(mod_src, files):
    return registered_module_paths(mod_src, files, CLI_NESTED_MOD, NESTED_LIST_RE,
                                   "static NESTED: &[&dyn NestedVerbs]", "NESTED")


CLI_FACTORY_FN = "cli_command"
CLI_FACTORY_RE = re.compile(r"^(?:pub(?:\([a-z]+\))? )?fn " + CLI_FACTORY_FN + r"\(\) -> Command \{", re.M)
NESTED_ATTACH_RE = re.compile(r"\bnested::attach\([^;]*\bnested::NESTED\b")
NESTED_TAIL_RE = re.compile(r"(match\s+)?nested::attach\([^;{}]*\bnested::NESTED\s*\)(.*)", re.S)
NESTED_UNWRAP_RE = re.compile(r"\s*(?:\.unwrap\(\)|\.expect\([^()]*\))?\s*")
NESTED_OK_ARM_RE = re.compile(r"\{\s*Ok\((\w+)\)\s*=>\s*(\w+)\s*,")


def fn_body(code, start):
    depth, i = 1, start
    while i < len(code) and depth:
        depth += {"{": 1, "}": -1}.get(code[i], 0)
        i += 1
    return code[start:i]


def tail_expr(body):
    depth, last = 0, -1
    inner = body[:-1] if body.endswith("}") else body
    for i, c in enumerate(inner):
        if c in "([{":
            depth += 1
        elif c in ")]}":
            depth -= 1
        elif c == ";" and depth == 0:
            last = i
    return inner[last + 1:].strip()


def returns_attached(tail):
    m = NESTED_TAIL_RE.fullmatch(tail)
    if not m:
        return False
    rest = m.group(2)
    if not m.group(1):
        return NESTED_UNWRAP_RE.fullmatch(rest) is not None
    arm = NESTED_OK_ARM_RE.match(rest.lstrip())
    return arm is not None and arm.group(1) == arm.group(2)


def check_nested_wiring(families_mod_src):
    code = lex_rust(families_mod_src or "")[0]
    if "nested" not in FAMILY_MOD_RE.findall(code):
        raise CannotRun("%s: no `mod nested;` line, but %s registers nested verbs: they cannot be in the binary" % (CLI_FAMILIES_MOD, CLI_NESTED_MOD))
    factories = list(CLI_FACTORY_RE.finditer(code))
    if len(factories) != 1:
        raise CannotRun("%s: %d top-level `fn %s() -> Command` found, expected exactly one; whether the nested verbs are attached cannot be established" % (CLI_FAMILIES_MOD, len(factories), CLI_FACTORY_FN))
    body = fn_body(code, factories[0].end())
    if not NESTED_ATTACH_RE.search(body):
        raise CannotRun("%s: `%s` makes no `nested::attach(..., nested::NESTED)` call, but %s registers nested verbs: they are not attached to the command" % (CLI_FAMILIES_MOD, CLI_FACTORY_FN, CLI_NESTED_MOD))
    if not returns_attached(tail_expr(body)):
        raise CannotRun("%s: `%s` does not return the command `nested::attach(..., nested::NESTED)` builds, but %s registers nested verbs: they are not attached to the command it returns" % (CLI_FAMILIES_MOD, CLI_FACTORY_FN, CLI_NESTED_MOD))


def registered_module_paths(mod_src, files, mod_path, list_re, list_decl, list_name, exclude=()):
    mod_dir = mod_path[: -len("mod.rs")]
    family_files = [f for f in files if f.startswith(mod_dir) and f.endswith(".rs") and f != mod_path
                    and not any(f.startswith(e) for e in exclude)]
    if mod_src is None:
        if family_files:
            raise CannotRun("%s is not in the tree, but %s holds %s: which verb families are registered cannot be established" % (mod_path, mod_dir, ", ".join(sorted(family_files))))
        return []
    code = lex_rust(mod_src)[0]
    lists = list_re.findall(code)
    if len(lists) != 1:
        raise CannotRun("%s: %d `%s` lists found, expected exactly one; which modules are registered cannot be established" % (mod_path, len(lists), list_decl))
    entries = [e.strip() for e in lists[0].split(",") if e.strip()]
    declared = set(FAMILY_MOD_RE.findall(code))
    paths = []
    for entry in entries:
        m = FAMILY_ENTRY_RE.fullmatch(entry)
        if not m:
            raise CannotRun("%s: the `%s` entry `%s` is not `&<module>::<Type>`; its module cannot be established" % (mod_path, list_name, entry))
        module = m.group(1)
        if module not in declared:
            raise CannotRun("%s: the `%s` entry `%s` names the module `%s`, which no `mod %s;` line declares" % (mod_path, list_name, entry, module, module))
        found = [f for f in (mod_dir + module + ".rs", mod_dir + module + "/mod.rs") if f in files]
        if len(found) != 1:
            raise CannotRun("%s: the registered family module `%s` has %d source files (%s.rs or %s/mod.rs), expected exactly one" % (mod_path, module, len(found), module, module))
        paths.append(found[0])
    return paths


def build_tree(enums, enum):
    node = {}
    for verb, d in enums[enum].items():
        node[verb] = build_tree(enums, d["sub"]) if d["sub"] and d["sub"] in enums else {}
    return node


def parse_enums(matches):
    enums = {}
    for m in matches:
        name, body = m.group(1), m.group(2)
        variants = {}
        pending_name = None
        pending_hidden = False
        depth = 0
        cur = None
        prev = ""
        for line in body.split("\n"):
            s = line.strip()
            if depth == 0:
                mc = re.match(r"#\[command\((.*)\)\]", s)
                if mc:
                    attrs = mc.group(1)
                    mn = re.search(r"\bname\s*=\s*\"([^\"]+)\"", attrs)
                    if mn:
                        pending_name = mn.group(1)
                    if re.search(r"\bhide\b", attrs):
                        pending_hidden = True
                mv = re.match(r"([A-Z][A-Za-z0-9]*)\s*(\{|,|\(|$)", s)
                if mv and not s.startswith("#"):
                    cur = pending_name or kebab(mv.group(1))
                    variants[cur] = {"hidden": pending_hidden, "sub": None}
                    pending_name = None
                    pending_hidden = False
            if cur and depth >= 1:
                ms = re.match(r"\w+\s*:\s*(\w+),", s)
                if ms and "subcommand" in prev:
                    variants[cur]["sub"] = ms.group(1)
            prev = s
            depth += s.count("{") - s.count("}")
        enums[name] = variants
    return enums


VERB_RE = re.compile(r"(?<![\w/.:$-])cerulion((?:[ \t]+[a-z][a-z0-9-]*(?=[\s`|)\]]|$))+)")


def verb_findings(path, txt, tree):
    out = []
    for a, _b, region in md_code_regions(txt):
        for m in VERB_RE.finditer(region):
            tokens = m.group(1).split()
            node = tree
            walked = ["cerulion"]
            for tok in tokens:
                if tok == "help":
                    break
                if tok not in node:
                    out.append(Finding("docs-refs", path, line_of(txt, a + m.start()), "`%s %s` is not a cerulion verb (the CLI defines: %s)" % (" ".join(walked), tok, ", ".join(sorted(node)) or "no subcommand here")))
                    break
                walked.append(tok)
                node = node[tok]
                if not node:
                    break
    return out


def check_docs_refs(root, files):
    findings = []
    cli_src = read_text(root, CLI_FILE) if CLI_FILE in files else None
    if cli_src is None:
        raise CannotRun("%s is not in the tree: the verb check cannot run" % CLI_FILE)
    family_srcs = [(f, read_text(root, f) or "") for f in registered_family_paths(read_text(root, CLI_FAMILIES_MOD) if CLI_FAMILIES_MOD in files else None, files)]
    nested_srcs = [(f, read_text(root, f) or "") for f in registered_nested_paths(read_text(root, CLI_NESTED_MOD) if CLI_NESTED_MOD in files else None, files)]
    if nested_srcs:
        check_nested_wiring(read_text(root, CLI_FAMILIES_MOD) if CLI_FAMILIES_MOD in files else None)
    tree = parse_cli_tree(cli_src, family_srcs, nested_srcs)
    crate_names = sorted({f.split("/")[1] for f in files if f.startswith("crates/") and f.count("/") >= 2})
    stale_names = [n for n in crate_names if n != "cerulion"] + ["test_fixtures", "scripts"]
    stale_re = re.compile(r"(?<![\w/.-])(" + "|".join(re.escape(n) for n in stale_names) + r")/(?=[\w.])")
    user_api_re = re.compile(r"\bUSER_API\.md\b")
    for f in files:
        if not in_docs_set(f):
            continue
        txt = read_text(root, f)
        if txt is None:
            continue
        prose = md_prose(txt)
        targets = [((m.group(1) or m.group(2) or "").strip("<>"), m.start()) for m in LINK_RE.finditer(prose)]
        for m in HTML_ATTR_RE.finditer(prose):
            values = [c.strip().split()[0] for c in m.group(2).split(",") if c.strip()] if m.group(1).lower() == "srcset" else [m.group(2).strip()]
            targets.extend((v, m.start()) for v in values)
        for target, at in targets:
            if not target or re.match(r"^(#|https?:|mailto:|tel:|data:|//)", target):
                continue
            target = target.split("#", 1)[0].split("?", 1)[0]
            if not target:
                continue
            resolved = os.path.normpath(os.path.join(os.path.dirname(f), target)) if not target.startswith("/") else target.lstrip("/")
            if os.path.exists(os.path.join(root, resolved)):
                continue
            if PLACEHOLDER_RE.match(target):
                findings.append(Finding("docs-refs", f, line_of(prose, at), "link target %s is an unreplaced placeholder token; no file in the tree resolves it" % target))
                continue
            findings.append(Finding("docs-refs", f, line_of(prose, at), "link target %s resolves to %s, which does not exist" % (target, resolved)))
        findings.extend(verb_findings(f, txt, tree))
        for m in stale_re.finditer(txt):
            findings.append(Finding("docs-refs", f, line_of(txt, m.start()), "pre-move path spelling `%s/`; the tree keeps crates under crates/ and scripts under tools/scripts/" % m.group(1)))
        for m in user_api_re.finditer(txt):
            findings.append(Finding("docs-refs", f, line_of(txt, m.start()), "`USER_API.md` no longer exists; the user API reference is docs/user-api.md"))
    return findings, tree




def check_unreferenced_media(root, files):
    findings = []
    media = [f for f in files if f.startswith("docs/media/") and f != "docs/media/README.md" and not f.startswith("docs/media/charts/")]
    if not media:
        return findings
    referrers = [f for f in files if f == "README.md" or (f.startswith("docs/") and f.endswith(".md") and f != "docs/media/README.md")]
    corpus = "\n".join(t for t in (read_text(root, f) for f in referrers) if t)
    for m in media:
        if os.path.basename(m) not in corpus:
            findings.append(Finding("unreferenced-media", m, 1, "not referenced by README.md or any docs page (the media index does not count as a use)"))
    return findings




def check_bench_citation(root, files):
    findings = []
    pkgs = sorted({f.split("/")[3] for f in files if f.startswith("docs/benchmarks/results/") and f.count("/") >= 4})
    citers = "\n".join(t for t in (read_text(root, f) for f in ("README.md", "docs/PERFORMANCE.md", "docs/benchmarks/README.md") if f in files) if t)
    for p in pkgs:
        if p not in citers:
            findings.append(Finding("bench-citation", "docs/benchmarks/results/" + p, 1, "results package not linked from README.md, docs/PERFORMANCE.md or docs/benchmarks/README.md"))
    benches = sorted({f.split("/")[1] for f in files if f.startswith("benches/") and f.count("/") >= 2})
    named = "\n".join(t for t in (read_text(root, f) for f in ("README.md", "benches/README.md") if f in files) if t)
    for b in benches:
        if b not in named:
            findings.append(Finding("bench-citation", "benches/" + b, 1, "bench tree not named in README.md or benches/README.md"))
    return findings




def snippet(text):
    return re.sub(r"\s+", " ", text.strip())[:60]


def dash_surface(rel, txt):
    if not DASH_RE.search(txt):
        return 0, []
    hits = []
    if rel.endswith(".rs"):
        _code, literals = lex_rust(txt)
        for ln, body in literals:
            for _ in DASH_RE.finditer(body):
                hits.append((ln, snippet(body)))
    elif rel.endswith(".md"):
        for no, line in enumerate(txt.split("\n"), 1):
            for _ in DASH_RE.finditer(line):
                hits.append((no, snippet(line)))
    elif os.path.basename(rel) == "Cargo.toml":
        for no, line in enumerate(txt.split("\n"), 1):
            if re.match(r"\s*description\s*=", line):
                for _ in DASH_RE.finditer(line):
                    hits.append((no, snippet(line)))
    elif rel.startswith(".github/workflows/") and rel.endswith((".yml", ".yaml")):
        for no, line in enumerate(txt.split("\n"), 1):
            if re.match(r"\s*(?:-\s+)?name:", line):
                for _ in DASH_RE.finditer(line):
                    hits.append((no, snippet(line)))
    return len(hits), hits


def shipped_files(files):
    return [f for f in files if not is_test_path(f) and f not in DATA_FILES]


def compute_dash_counts(root, files):
    counts = {}
    for f in shipped_files(files):
        txt = read_text(root, f)
        if txt is None:
            continue
        n, _ = dash_surface(f, txt)
        if n:
            counts[f] = n
    return counts


TRAILING_SUFFIX_RE = re.compile(LEGAL_SPACE + r"+" + LEGAL_SUFFIX)


def mention_is_the_declared_spelling(text, canonical):
    if text == canonical:
        return True
    return not canonical.endswith(".") and text.endswith(".") and text[:-1] == canonical


def legal_name(root):
    full = os.path.join(root, ENTITY_FILE)
    if not os.path.isfile(full):
        raise CannotRun("%s is missing: it declares the legal name every mention is compared against" % ENTITY_FILE)
    try:
        with open(full, encoding="utf-8-sig") as fh:
            raw = fh.read().split("\n")
    except (OSError, UnicodeDecodeError) as exc:
        raise CannotRun("cannot read %s: %s" % (ENTITY_FILE, exc))
    lines = [l for l in raw if l.strip() and not l.lstrip().startswith("#")]
    if not lines:
        raise CannotRun("%s declares no name: one line holding the legal name, and comments" % ENTITY_FILE)
    if len(lines) > 1:
        raise CannotRun("%s declares %d names: the legal name is ONE line, so a second is a name nobody chose between" % (ENTITY_FILE, len(lines)))
    if lines[0] != lines[0].strip():
        raise CannotRun("%s declares a name with leading or trailing whitespace: the comparison is byte for byte, so the spelling must be exact" % ENTITY_FILE)
    for c in lines[0]:
        if c not in LEGAL_NAME_CHARS:
            raise CannotRun("%s declares a name holding %s, which is outside the characters a declared name may "
                            "hold (letters, digits, space, and %s): a character a reader cannot see, or cannot "
                            "tell from another, would leave every mention unmatched and the class green over an "
                            "unchecked tree"
                            % (ENTITY_FILE, "U+%04X" % ord(c),
                               " ".join(sorted(x for x in LEGAL_NAME_CHARS if not x.isalnum() and x != " "))))
    return lines[0]


def legal_name_mentions(canonical):
    name_part = re.sub(LEGAL_SPACE + r"*,?" + LEGAL_SPACE + r"*" + LEGAL_SUFFIX + r"\s*$", "", canonical).strip()
    words = [w for w in re.split(r"[\s,]+", name_part) if w]
    if not words:
        raise CannotRun("%s declares `%s`, which is a suffix and no name: the rule would have nothing to look for"
                        % (ENTITY_FILE, canonical))
    head = re.escape(words[0])
    interior = ""
    if len(words) > 1:
        interior = (r"(?:" + LEGAL_GAP + r"(?:" + "|".join(re.escape(w) for w in words[1:]) + r")){0,%d}" % len(words[1:]))
    return re.compile(r"(?i)\b" + head + interior + LEGAL_GAP + LEGAL_SUFFIX)


def visible(text):
    out = []
    for c in text:
        if c == "\\":
            out.append("\\\\")
        elif " " <= c <= "~":
            out.append(c)
        elif c == "\n":
            out.append("\\n")
        elif c == "\t":
            out.append("\\t")
        elif c == "\r":
            out.append("\\r")
        elif ord(c) > 0xFFFF:
            out.append("\\U%08x" % ord(c))
        else:
            out.append("\\u%04x" % ord(c))
    return "".join(out)


def legal_name_mentions_checked(canonical):
    rx = legal_name_mentions(canonical)
    for before, after in (("", ""), ("", "."), ("", ","), ("", "\n"), ("shipped by ", " today"), ("* ", "\n")):
        probe = before + canonical + after
        found = [m.group(0) for m in rx.finditer(probe)]
        if len(found) == 1 and mention_is_the_declared_spelling(found[0], canonical):
            continue
        raise CannotRun("%s declares `%s`, which the rule that looks for it reads as %s when it is written as `%s`: "
                        "a name the rule cannot find whole would make the class refuse its own spelling. Check it "
                        "for a suffix inside the name and for a suffix the rule knows (%s)"
                        % (ENTITY_FILE, visible(canonical),
                           ("nothing" if not found else ", ".join("`%s`" % visible(f) for f in found)),
                           visible(probe), ", ".join(LEGAL_SUFFIX_WORDS)))
    return rx


def legal_name_findings(root, files, canonical):
    rx = legal_name_mentions_checked(canonical)
    findings, mentions = [], 0
    for f in sorted(files):
        txt = read_text(root, f)
        if txt is None:
            continue
        for m in rx.finditer(txt):
            mentions += 1
            if mention_is_the_declared_spelling(m.group(0), canonical):
                after = TRAILING_SUFFIX_RE.match(txt, m.end())
                if after is None:
                    continue
                findings.append(Finding("shipped-text", f, line_of(txt, after.start()),
                                        "the legal name reads `%s` here, and `%s` follows it: one form of the name, "
                                        "not two" % (visible(m.group(0)), visible(after.group(0)))))
                continue
            findings.append(Finding("shipped-text", f, line_of(txt, m.start()),
                                    "the legal name reads `%s` here and `%s` in %s: one spelling everywhere"
                                    % (visible(m.group(0)), visible(canonical), ENTITY_FILE)))
    if mentions == 0 and files:
        findings.append(Finding("shipped-text", ENTITY_FILE, 1,
                                "the declared legal name `%s` is written nowhere in shipped text: a name the scan "
                                "never finds makes this class read the same green as a tree where every mention is "
                                "right. Either the declaration is wrong, or the project never states its own name, "
                                "or every page states it in a form this rule cannot see (a bare `Co`, or the name "
                                "with a word added to it)" % visible(canonical)))
    return findings, mentions


def check_shipped_text(root, files, phrases, ledger, dash_counts=None):
    findings = []
    phrase_res = [(p, re.compile(re.escape(p), re.I), p.lower() if p.isascii() else None) for p in phrases]
    for f in shipped_files(files):
        txt = read_text(root, f)
        if txt is None:
            continue
        n, hits = dash_surface(f, txt)
        if n and dash_counts is not None:
            dash_counts[f] = n
        known = ledger.get(f, 0)
        if n > known:
            first = hits[known] if known < len(hits) else hits[-1]
            findings.append(Finding("shipped-text", f, first[0], "typographic dash in shipped text (%d in the file, ledger allows %d): `%s`" % (n, known, first[1])))
        if f != "CHANGELOG.md" and "CER-" in txt:
            for m in TRACKER_RE.finditer(txt):
                findings.append(Finding("shipped-text", f, line_of(txt, m.start()), "tracker id `%s` in shipped text (only CHANGELOG.md may carry one)" % m.group(0)))
        for m in TODO_OWNER_RE.finditer(txt):
            findings.append(Finding("shipped-text", f, line_of(txt, m.start()), "`%s(%s)` names an owner; a shipped TODO carries a reason, not a person" % (m.group(1), m.group(2))))
        folded = txt.casefold().replace("\u0131", "i").replace("i\u0307", "i")
        for phrase, rx, ascii_key in phrase_res:
            if ascii_key is not None and ascii_key not in folded:
                continue
            for m in rx.finditer(txt):
                findings.append(Finding("shipped-text", f, line_of(txt, m.start()), "`%s` is a claim the README contradicts (listed in %s)" % (phrase, PHRASES_FILE)))
        if f.endswith(".md"):
            for m in PICTOGRAPH_RE.finditer(txt):
                findings.append(Finding("shipped-text", f, line_of(txt, m.start()),
                                        "a pictograph on a shipped page (U+%04X): prose says what the product does in words"
                                        % ord(m.group(0))))
    canonical = legal_name(root)
    legal, mentions = legal_name_findings(root, shipped_files(files), canonical)
    findings.extend(legal)
    legal_tail = "legal-name=`%s` in %d mention(s)" % (visible(canonical), mentions)
    return findings, legal_tail



WORKSTATE_EXCLUDE_RE = re.compile(
    r"^(?:docs/benchmarks/results/"
    r"|docs/legal/"
    r"|lint/baselines/.*\.json$"
    r"|\.github/CLA/"
    r"|crates/native_ros2_messages/(?:msg/|upstream_msg_manifest\.txt$)"
    r"|crates/rmw_cerulion/src/ffi/vendored_bindings\.rs$"
    r"|tools/scripts/(?:check_public_surface\.(?:py|sh)|leak_scan\.py|leak_scan_allow\.txt|public_surface_[a-z_]+\.txt|publish_preflight\.sh)$"
    r")|(?:^|/)(?:Cargo\.lock|LICENSE(?:-[A-Z0-9]+)?)$"
)
WORKSTATE_KEY_RE = re.compile(r"^[a-z][a-z0-9]*(?:-[a-z0-9]+)*$")
WORKSTATE_NEVER_LEDGERED = ("approval-voice",)
WORKSTATE_POOL_MIN_FILES = 400
JOBS_ENV = "CHECK_PUBLIC_SURFACE_JOBS"

WORKSTATE_LEDGER_HEADER = """# Work-state ledger for tools/scripts/check_public_surface.sh (class work-state).
# `<count> <key> <path>`: the lines of a file that match one pattern key of
# tools/scripts/public_surface_workstate.txt today, after the allow list. The
# gate fails a file whose count is ABOVE its line (new wording: every matching
# line is printed) or BELOW it (a stale line pre-authorises the next one): after
# rewriting lines in a file, lower its line or delete it. Lines only ever go
# down, and a file that is not listed allows none. A USER-FACING page
# (README.md, CHANGELOG.md, docs/ outside docs/internals/, examples/**/*.md,
# crates/**/README.md, .github/**/*.md) is never listed here: it reads zero, or
# tools/scripts/public_surface_allow.txt names its one legitimate line.
# `check_public_surface.sh --regenerate-workstate-ledger` rewrites this file
# from the tree.
"""


def is_user_facing(rel):
    if rel in ("README.md", "CHANGELOG.md"):
        return True
    if rel.startswith("docs/"):
        return not rel.startswith("docs/internals/")
    if not rel.endswith(".md"):
        return False
    if rel.startswith("examples/") or rel.startswith(".github/"):
        return True
    return rel.startswith("crates/") and os.path.basename(rel) == "README.md"


def load_workstate_patterns(root):
    full = os.path.join(root, WORKSTATE_FILE)
    if not os.path.isfile(full):
        raise CannotRun("%s is missing: the work-state class cannot run without its patterns" % WORKSTATE_FILE)
    patterns = []
    seen = set()
    try:
        with open(full, encoding="utf-8") as fh:
            raw_lines = fh.read().split("\n")
    except (OSError, UnicodeDecodeError) as exc:
        raise CannotRun("cannot read %s: %s" % (WORKSTATE_FILE, exc))
    for no, raw in enumerate(raw_lines, 1):
        s = raw.strip()
        if not s or s.startswith("#"):
            continue
        parts = [p.strip() for p in s.split(" | ")]
        if len(parts) != 3 or not all(parts):
            raise CannotRun("%s:%d: a pattern line is `<key> | <python regex> | <what to write instead>` (exactly two ` | ` separators)" % (WORKSTATE_FILE, no))
        key, source, instead = parts
        if not WORKSTATE_KEY_RE.match(key):
            raise CannotRun("%s:%d: the key %r is not lower-case words joined by hyphens" % (WORKSTATE_FILE, no, key))
        if key in seen:
            raise CannotRun("%s:%d: the key %r appears twice" % (WORKSTATE_FILE, no, key))
        try:
            rx = re.compile(source)
        except re.error as exc:
            raise CannotRun("%s:%d: the regex for %r does not compile: %s" % (WORKSTATE_FILE, no, key, exc))
        if rx.search(""):
            raise CannotRun("%s:%d: the regex for %r matches the empty string, so it would match every line" % (WORKSTATE_FILE, no, key))
        seen.add(key)
        patterns.append((key, source, instead))
    if not patterns:
        raise CannotRun("%s holds no pattern: an empty list would pass every line" % WORKSTATE_FILE)
    return patterns


def load_workstate_ledger(root, keys):
    full = os.path.join(root, WORKSTATE_LEDGER_FILE)
    if not os.path.isfile(full):
        return {}
    ledger = {}
    with open(full, encoding="utf-8") as fh:
        for no, raw in enumerate(fh, 1):
            s = raw.strip()
            if not s or s.startswith("#"):
                continue
            m = re.match(r"([1-9]\d*)\s+(\S+)\s+(\S.*)$", s)
            if not m:
                raise CannotRun("%s:%d: a ledger line is `<count> <key> <path>` with a count of at least 1" % (WORKSTATE_LEDGER_FILE, no))
            count, key, path = int(m.group(1)), m.group(2), m.group(3)
            if key not in keys:
                raise CannotRun("%s:%d: %r is not a key of %s" % (WORKSTATE_LEDGER_FILE, no, key, WORKSTATE_FILE))
            if (path, key) in ledger:
                raise CannotRun("%s:%d: %s is listed twice for %r" % (WORKSTATE_LEDGER_FILE, no, path, key))
            ledger[(path, key)] = (count, no)
    return ledger


def around(line, m, width=96):
    flat = re.sub(r"\s+", " ", line.strip())
    if len(flat) <= width:
        return flat
    at = flat.find(re.sub(r"\s+", " ", m.group(0)))
    at = 0 if at < 0 else at
    start = max(0, min(at - width // 3, len(flat) - width))
    return flat[start:start + width]


def workstate_scan_text(txt, compiled):
    hits = []
    for no, line in enumerate(txt.split("\n"), 1):
        for key, rx in compiled:
            m = rx.search(line)
            if m:
                hits.append((no, key, m.group(0), around(line, m)))
    return hits


def _workstate_scan_chunk(job):
    root, rels, specs = job
    compiled = [(key, re.compile(source)) for key, source in specs]
    out = []
    for rel in rels:
        txt = read_text(root, rel)
        if txt is not None:
            out.append((rel, workstate_scan_text(txt, compiled)))
    return out


def workstate_jobs():
    raw = os.environ.get(JOBS_ENV, "").strip()
    if raw:
        if not re.match(r"^[1-9]\d?$", raw):
            raise CannotRun("%s=%r is not a job count between 1 and 99" % (JOBS_ENV, raw))
        return int(raw), True
    return max(1, min(os.cpu_count() or 1, 8)), False


def workstate_scan(root, scanned, patterns):
    specs = [(key, source) for key, source, _ in patterns]
    jobs, forced = workstate_jobs()
    if jobs > 1 and (forced or len(scanned) >= WORKSTATE_POOL_MIN_FILES):
        def size(rel):
            try:
                return os.path.getsize(os.path.join(root, rel))
            except OSError:
                return 0
        chunks = [[] for _ in range(min(len(scanned), jobs * 8) or 1)]
        for i, rel in enumerate(sorted(scanned, key=size, reverse=True)):
            chunks[i % len(chunks)].append(rel)
        try:
            from concurrent.futures import ProcessPoolExecutor
            from concurrent.futures.process import BrokenProcessPool
            pool_errors = (OSError, ImportError, NotImplementedError, BrokenProcessPool)
        except ImportError:
            ProcessPoolExecutor = None
            pool_errors = ()
        if ProcessPoolExecutor is not None:
            try:
                result = {}
                with ProcessPoolExecutor(max_workers=jobs) as pool:
                    for part in pool.map(_workstate_scan_chunk, [(root, c, specs) for c in chunks if c]):
                        result.update(part)
                return result, "pool of %d" % jobs
            except pool_errors:
                pass
    return dict(_workstate_scan_chunk((root, list(scanned), specs))), "one process"


def workstate_message(key, matched, shown):
    return "`%s` wording `%s`: `%s`" % (key, matched, shown)


def workstate_live_hits(root, files, patterns, allow):
    scanned = [f for f in files if not WORKSTATE_EXCLUDE_RE.search(f)]
    raw, mode = workstate_scan(root, scanned, patterns)
    entries = [e for e in allow if e["cls"] == "work-state"]
    live = {}
    for path in sorted(raw):
        for line, key, matched, shown in raw[path]:
            message = workstate_message(key, matched, shown)
            excused = False
            for e in entries:
                if e["path"] == path and e["match"] in message:
                    e["used"] += 1
                    excused = True
                    break
            if not excused:
                live.setdefault(path, {}).setdefault(key, []).append((line, message))
    return scanned, live, mode


def check_workstate(root, files, patterns, ledger, allow, word_counts=None):
    findings, notes = [], []
    scanned, live, _mode = workstate_live_hits(root, files, patterns, allow)
    if word_counts is not None:
        word_counts.update({(path, key): len(lines) for path, keys in live.items() for key, lines in keys.items()})
    fired = set()
    scanned_set = set(scanned)
    for path in sorted(set(live) | {p for p, _ in ledger}):
        if path not in scanned_set:
            continue
        user_facing = is_user_facing(path)
        for key, _source, _instead in patterns:
            hits = live.get(path, {}).get(key, [])
            known = 0 if (user_facing or key in WORKSTATE_NEVER_LEDGERED) else ledger.get((path, key), (0, 0))[0]
            if len(hits) > known:
                fired.add(key)
                tail = "" if not known else " (%d such lines in the file, the ledger allows %d)" % (len(hits), known)
                for line, message in hits:
                    findings.append(Finding("work-state", path, line, message + tail))
            elif len(hits) < known:
                findings.append(Finding("work-state", path, 1, "the work-state ledger says %d `%s` line(s) but the file carries %d: lower its line in %s (ledgers burn down)" % (known, key, len(hits), WORKSTATE_LEDGER_FILE)))
    for (path, key), (_count, no) in sorted(ledger.items(), key=lambda kv: kv[1][1]):
        if path not in scanned_set:
            findings.append(Finding("work-state", WORKSTATE_LEDGER_FILE, no, "the work-state ledger names %s, which is not a scanned shipped file: delete its line" % path))
        elif is_user_facing(path):
            findings.append(Finding("work-state", WORKSTATE_LEDGER_FILE, no, "%s is a user-facing page and may never be ledgered: delete its line, then rewrite the page to read zero or name its one legitimate line in %s" % (path, ALLOW_FILE)))
        elif key in WORKSTATE_NEVER_LEDGERED:
            findings.append(Finding("work-state", WORKSTATE_LEDGER_FILE, no, "`%s` may never be ledgered: delete its line, then rewrite the line in %s or name it in %s" % (key, path, ALLOW_FILE)))
    for key, _source, instead in patterns:
        if key in fired:
            notes.append("work-state: %s: write instead: %s" % (key, instead))
    return findings, notes



NUM = r"\d{1,3}(?:,\d{3})+(?:\.\d+)?|\d+(?:\.\d+)?"
UNITS = r"(?:µs|μs|us|ns|ms|Hz|kHz|MiB/s|replies/s)"
NUM_UNIT_RE = re.compile(r"(" + NUM + r")\s*" + UNITS + r"(?![A-Za-z])")
NUM_RANGE_RE = re.compile(r"(" + NUM + r")\s+(?:to|and|or)\s+(?:" + NUM + r")\s*" + UNITS + r"(?![A-Za-z])")
NUM_P_RE = re.compile(r"(" + NUM + r")\s*(?:" + UNITS + r"\s*)?(?:p50|p99)\b|\bp(?:50|99)s?\s*(?:of|is|at|=|:)?\s*(" + NUM + r")")
NUM_ANY_RE = re.compile(NUM)
TABLE_HEADER_RE = re.compile(r"p50|p99|µs|μs|\bms\b|\bns\b|\bHz\b", re.I)
ONE_SIG_FIG_RE = re.compile(r"^[1-9]0*$")


def doc_figures(txt):
    out = []
    lines = txt.split("\n")
    in_table = False
    for no, line in enumerate(lines, 1):
        nums = set()
        for rx in (NUM_UNIT_RE, NUM_RANGE_RE):
            nums.update(m.group(1) for m in rx.finditer(line))
        nums.update((m.group(1) or m.group(2)) for m in NUM_P_RE.finditer(line))
        stripped = line.strip()
        if stripped.startswith("|"):
            cells = [c.strip() for c in stripped.strip("|").split("|")]
            if no < len(lines) and re.match(r"^\|?\s*:?-{3,}", lines[no].strip()):
                in_table = bool(TABLE_HEADER_RE.search(line))
            elif in_table and not re.match(r"^\|?\s*:?-{3,}", stripped):
                for cell in cells[1:]:
                    nums.update(NUM_ANY_RE.findall(cell))
        else:
            in_table = False
        for n in nums:
            plain = n.replace(",", "")
            if ONE_SIG_FIG_RE.match(plain):
                continue
            out.append((no, n))
    return out


def package_numbers(root, files):
    nums = set()
    for f in files:
        if not f.startswith("docs/benchmarks/results/"):
            continue
        base = os.path.basename(f)
        is_pkg_readme = base == "README.md" and f.count("/") == 4
        if not (f.endswith(".csv") or base == "HEADLINE.md" or is_pkg_readme):
            continue
        txt = read_text(root, f)
        if txt is None:
            continue
        nums.update(n.replace(",", "") for n in NUM_ANY_RE.findall(txt))
        if f.endswith(".csv"):
            rows = [l for l in txt.split("\n") if l.strip() and not l.startswith("#")]
            if not rows:
                continue
            header = [h.strip() for h in rows[0].split(",")]
            ns_cols = [i for i, h in enumerate(header) if h.endswith("_ns")]
            for row in rows[1:]:
                cells = row.split(",")
                for i in ns_cols:
                    if i < len(cells) and re.match(r"^\d+$", cells[i].strip()):
                        v = int(cells[i])
                        nums.add("%.2f" % (v / 1000.0))
                        nums.add("%d" % round(v / 1000.0))
                        nums.add("%.1f" % (v / 1e6))
    return nums


def check_numbers(root, files):
    findings = []
    docs = [f for f in ("README.md", "docs/PERFORMANCE.md") if f in files]
    if not docs:
        return findings
    pkg = package_numbers(root, files)
    for f in docs:
        txt = read_text(root, f)
        if txt is None:
            continue
        seen = set()
        for ln, n in doc_figures(txt):
            if (ln, n) in seen:
                continue
            seen.add((ln, n))
            if n.replace(",", "") not in pkg:
                findings.append(Finding("numbers-without-data", f, ln, "figure %s is in no shipped package (CSV, HEADLINE.md or package README under docs/benchmarks/results/); spell it as the package does or ship the package" % n))
    return findings



AGENT_FILE_NAMES = ("AGENTS.md", "CLAUDE.md")
AGENT_FILE_RE = re.compile(r"(?<![A-Za-z0-9_.-])(" + "|".join(re.escape(n) for n in AGENT_FILE_NAMES)
                           + r")(?![A-Za-z0-9_-])")


def check_agent_file_ref(root, files):
    findings = []
    judged = 0
    for f in files:
        if not is_user_facing(f) or os.path.basename(f) in AGENT_FILE_NAMES:
            continue
        txt = read_text(root, f)
        if txt is None:
            continue
        judged += 1
        seen = set()
        for m in AGENT_FILE_RE.finditer(txt):
            ln = line_of(txt, m.start())
            if ln in seen:
                continue
            seen.add(ln)
            findings.append(Finding("agent-file-ref", f, ln, "`%s` is an agent instruction file, which a user-facing page never names" % m.group(1)))
    return findings, "agent-file-ref over %d user-facing file(s)" % judged



PREFIX_RE = re.compile(r'prefix\s*[:=]\s*"([^"]+)"')


def literal_rewrite_shape(src):
    code, literals = lex_rust(src)
    prefixes = PREFIX_RE.findall(src)
    if not prefixes:
        return []
    bad = []
    for _ln, body in literals:
        if body.startswith("/") and body.count("/") >= 2 and not any(body.startswith("/" + p + "/") for p in prefixes):
            bad.append(body)
    return bad




def run_tree(root, out=sys.stdout, *, dash_counts=None, word_counts=None):
    _text_cache.clear()
    root = os.path.abspath(root)
    files = tracked_files(root)
    if not files:
        raise CannotRun("%s tracks no files" % root)
    allow = load_allow(root)
    phrases = load_phrases(root)
    ledger = load_ledger(root)
    patterns = load_workstate_patterns(root)
    ws_ledger = load_workstate_ledger(root, {key for key, _source, _instead in patterns})
    findings = []
    notes = []
    findings.extend(check_examples_shape(root, files))
    f2, _tree = check_docs_refs(root, files)
    findings.extend(f2)
    findings.extend(check_unreferenced_media(root, files))
    findings.extend(check_bench_citation(root, files))
    f5, legal_tail = check_shipped_text(root, files, phrases, ledger, dash_counts)
    findings.extend(f5)
    f6, n6 = check_workstate(root, files, patterns, ws_ledger, allow, word_counts)
    findings.extend(f6)
    notes.extend(n6)
    findings.extend(check_numbers(root, files))
    f8, agent_tail = check_agent_file_ref(root, files)
    findings.extend(f8)
    kept = []
    for fd in findings:
        excused = False
        if any(n in fd.message for n in NEVER_EXCUSED):
            kept.append(fd)
            continue
        for e in allow:
            if e["cls"] == fd.cls and e["path"] == fd.path and (e["match"] == "*" or e["match"] in fd.message):
                e["used"] += 1
                excused = True
                break
        if not excused:
            kept.append(fd)
    for e in allow:
        if not e["used"]:
            kept.append(Finding(e["cls"], ALLOW_FILE, e["line"], "stale allow entry for %s (%s): it excused nothing, delete it (a stale waiver pre-authorises the next finding)" % (e["path"], e["cls"])))
    kept.sort(key=lambda x: (CLASSES.index(x.cls), x.path, x.line, x.message))
    for fd in kept:
        out.write(fd.render() + "\n")
    for n in notes:
        out.write("note: " + n + "\n")
    failing = []
    for c in CLASSES:
        if any(fd.cls == c for fd in kept):
            failing.append(c)
            out.write("remedy: %s: %s\n" % (c, REMEDIES[c]))
    per_class = ", ".join("%s=%d" % (c, sum(1 for fd in kept if fd.cls == c)) for c in failing)
    tail = "files=%d, allowlist=%d, ledger=%d file(s), workstate-ledger=%d line(s), %s, %s" % (
        len(files), len(allow), len(ledger), len(ws_ledger), legal_tail, agent_tail)
    if kept:
        out.write("check_public_surface: FAIL (%d finding(s) in %d class(es): %s; %s)\n" % (len(kept), len(failing), per_class, tail))
        return 1
    out.write("check_public_surface: OK (%d classes over %s)\n" % (len(CLASSES), tail))
    return 0


def regenerate_ledger(root, out=sys.stdout):
    _text_cache.clear()
    root = os.path.abspath(root)
    files = tracked_files(root)
    counts = compute_dash_counts(root, files)
    full = os.path.join(root, LEDGER_FILE)
    with open(full, "w", encoding="utf-8") as fh:
        fh.write(LEDGER_HEADER)
        for path in sorted(counts):
            fh.write("%d %s\n" % (counts[path], path))
    out.write("check_public_surface: wrote %s (%d file(s), %d dash(es))\n" % (LEDGER_FILE, len(counts), sum(counts.values())))
    return 0


def regenerate_workstate_ledger(root, out=sys.stdout):
    _text_cache.clear()
    root = os.path.abspath(root)
    files = tracked_files(root)
    patterns = load_workstate_patterns(root)
    allow = load_allow(root)
    _scanned, live, mode = workstate_live_hits(root, files, patterns, allow)
    rows = []
    refused = 0
    for path in sorted(live):
        for key, _source, _instead in patterns:
            n = len(live[path].get(key, []))
            if not n:
                continue
            if is_user_facing(path) or key in WORKSTATE_NEVER_LEDGERED:
                refused += n
            else:
                rows.append((n, key, path))
    with open(os.path.join(root, WORKSTATE_LEDGER_FILE), "w", encoding="utf-8") as fh:
        fh.write(WORKSTATE_LEDGER_HEADER)
        for n, key, path in rows:
            fh.write("%d %s %s\n" % (n, key, path))
    out.write("check_public_surface: wrote %s (%d line(s) over %d file(s), %d matching line(s) in the tree; %d more on user-facing pages and never-ledgered keys stay unlisted and keep failing; scanned in %s)\n"
              % (WORKSTATE_LEDGER_FILE, len(rows), len({r[2] for r in rows}), sum(r[0] for r in rows), refused, mode))
    return 0



FIXTURE_CLI = '''use clap::{Parser, Subcommand};

#[derive(Parser)]
pub struct Cli {
    #[command(subcommand)]
    pub command: Commands,
}

#[derive(Subcommand)]
pub enum Commands {
    /// Graph management
    Graph {
        #[command(subcommand)]
        action: GraphAction,
    },
    /// Visualize
    Viz {
        topic: String,
    },
    /// Removed spelling, kept so the old form fails loudly.
    #[command(hide = true, disable_help_flag = true)]
    Ros {
        args: Vec<String>,
    },
    #[command(name = "make-it-so")]
    MakeItSo,
    Account {
        #[command(subcommand)]
        action: AccountAction,
    },
}

#[derive(Subcommand)]
pub enum GraphAction {
    /// Run a graph
    Run {
        name: String,
    },
    Validate,
    #[command(hide = true)]
    RunWorker,
}

#[derive(Subcommand)]
pub enum AccountAction {
    Devices {
        #[command(subcommand)]
        action: DevicesAction,
    },
}

#[derive(Subcommand)]
pub enum DevicesAction {
    List,
    Revoke {
        device_id: String,
    },
}
'''

FIXTURE_FAMILY = '''use clap::Subcommand;

// The family's top-level verb.
#[derive(Subcommand)]
enum SchemaCmd {
    /// Schema management
    Schema {
        #[command(subcommand)]
        action: SchemaAction,
    },
}

#[derive(Subcommand)]
enum SchemaAction {
    Create {
        name: String,
    },
    List,
}

#[cfg(test)]
mod tests {
    #[derive(Subcommand)]
    enum NotAVerb {
        Hidden,
    }
}
'''

FIXTURE_FAMILIES_MOD = '''mod schema;

// mod orphan; and &orphan::Orphan below are comments, never registrations.
pub(crate) static FAMILIES: &[&dyn VerbFamily] = &[&schema::Schema /* , &orphan::Orphan */];

#[cfg(test)]
mod tests {}
'''

FIXTURE_FAMILIES_MOD_WRAPPED = '''mod doctor;
mod schema;
mod service;

pub(crate) static FAMILIES: &[&dyn VerbFamily] =
    &[&schema::Schema, &service::Service, &doctor::Doctor];

#[cfg(test)]
mod tests {}
'''

EXPECTED_TREE = {
    "graph": {"run": {}, "validate": {}, "run-worker": {}},
    "viz": {},
    "ros": {},
    "make-it-so": {},
    "account": {"devices": {"list": {}, "revoke": {}}},
}

FIXTURE_NODE_OK = '''use cerulion_core::prelude::*;

#[cerulion_node(period_ms = 100)]
#[derive(Default)]
struct TimerNode {
    #[output]
    tick: Vector3,
}

#[cerulion_node_impl]
impl TimerNode {
    fn tick(&mut self) -> Result<(), NodeError> {
        // GraphRuntime::build in a comment is not a graph built in code
        tracing::info!("no dash here");
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn harness() {
        let _r = GraphRuntime::build(cfg, nodes, &t, clock);
    }
}
'''

FIXTURE_NODE_BAD = '''use cerulion_core::prelude::*;

#[cerulion_node(period_ms = 10)]
#[derive(Default)]
struct OneNode {
    #[output]
    a: Vector3,
}

#[cerulion_node]
#[derive(Default)]
struct TwoNode {
    #[input(trigger)]
    a: Vector3,
}

fn main() {
    let cfg = parse_graph(r#"prefix: x"#).unwrap();
    let mut factories: IndexMap<String, Box<dyn NodeEntry>> = IndexMap::new();
    let rt = GraphRuntime::build(cfg, factories, &mgr, clock).unwrap();
}
'''

FIXTURE_HEADLINE = """# fixture package

| cell | size | p50 | p99 (pooled) |
|---|---|---|---|
| split | 64 B | 4.08 µs | 7.38 µs |
| stock | 1 MiB | 11.0 ms | 43.4 ms |
"""

FIXTURE_CSV = """# schema note
payload_bytes,iterations,round_trip_p50_ns,round_trip_p99_ns,rep_count
64,10000,5537,15894,5
16777216,10000,14361,45781,5
"""

FIXTURE_README = """# Fixture

![logo](docs/media/used.svg)

A 1 MiB round trip measures 4.08 µs median and 7.38 µs p99; the stock line reads 11.0 ms / 43.4 ms.
Lockstep p50 is 5.54 µs at 64 B with a p99 of 15.89 µs; at 16 MiB the p99 is 45.78 µs.
A rounded 15.9 µs is a miss, and so is an invented 9.99 µs. A nominal 100 Hz load and a 10 ms interval are configuration.

| Payload | p50 / p99 in µs |
|---|---:|
| 64 B | 4.08 / 7.77 |

Benchmarks: [latency](benches/latency/README.md), results in [cited](docs/benchmarks/results/pkg-cited/HEADLINE.md).
"""

FIXTURE_PAGE = """# Page

See [the README](../README.md), [a missing page](missing.md), [external](https://example.invalid/x), [an anchor](#top),
and [a placeholder](STUDIO_MACOS_DOWNLOAD_URL), while [an all-caps file](../NOTICE) is a link like any other,
and [an all-caps name with an underscore](RELEASE_NOTES) resolves, so the shape alone never fires.

Run `cerulion graph run demo`, then `cerulion graph validate demo`; never `cerulion graph frobnicate demo`,
`cerulion replay bag.mcap` or `cerulion account devices purge`. The old `cerulion ros attach` spelling still exists as a stub,
`cerulion viz /topic` takes a positional, `cerulion make-it-so` is a renamed verb, and `cerulion account devices list` is three deep.
`cerulion schema list` is a registered verb family, while `cerulion orphan list` is a family file no `FAMILIES` entry names.
Prose that says cerulion graph bogus outside a code span is not a command.

```bash
cerulion graph run-worker --rank 0
cerulion bogus
cargo run -p cerulion_core --example basic_timer
cargo build -p cerulion_cli
```

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="media/used.svg, media/missing-dark.svg 2x">
  <img src="media/missing-fallback.svg" alt="a themed image">
</picture>

A markdown TABLE cell is where README.md and docs/user-api.md spell their verbs, so the verb walk reaches one:

| Verb | What it does |
|---|---|
| `cerulion graph run demo` | a table cell that names a real verb |
| `cerulion graph liftoff demo` | a table cell that names one the CLI does not define |

Paths: `crates/cerulion_core/src/wire.rs` is fine, `cerulion_core/src/wire.rs` is stale, `tools/scripts/x.sh` is fine,
`scripts/x.sh` is stale, and USER_API.md moved to docs/user-api.md.

RUSTFLOOR is a claim the README contradicts; this page is still UNPUBLISHED. A dash here: a \u2014 b.

Support: yes \u2713 and no \u2717 are typography and stay; a rocket \U0001F680 is not. Join the WAITWORD today.

\u26a0\ufe0f A sign with a variation selector on a heading is decoration, not a warning.

A page that names `crates/cerulion_core/AGENTS.md` names an agent instruction file, and naming
`crates/cerulion_core/CLAUDE.md` beside `AGENTS.md` on one line is one finding for that line.
""".replace("WAITWORD", "wait" + "list").replace("RUSTFLOOR", "Rust 1." + "88").replace("UNPUBLISHED", "not yet published" + " to crates.io")

FIXTURE_DAMAGED = '''fn topics() {
    let prefix = "pos";
    let _out = "/producer/out";
}
'''

FIXTURE_CAREFUL = '''fn topics() {
    let prefix = "pos";
    let _out = "/pos/producer/out";
}
'''


WORKSTATE_CAUGHT = [
    ("hardware-status", "[ROBOT-GATED] the pair has never run over a real link", "ROBOT-GATED"),
    ("who-decided", "the default changed by founder ruling", "founder"),
    ("plan-step", "the SUPERVISOR (chunk 3) plans the split", "chunk 3"),
    ("review-round", "review-train round 4 moved this check", "review-train"),
    ("session-id", "measured in pt42 on a quiet machine", "pt42"),
    ("deferred-work", "graceful forward there is a follow-up", "follow-up"),
    ("proof-tag", "MUTATION-VERIFIED: deleting the drain fails it", "MUTATION-VERIFIED"),
    ("our-machines", "structurally immune to the box's load", "the box"),
    ("candour-voice", "an honest FLOOR while the AGE stays exact", "honest"),
    ("change-ref", "the root cause named in PR #219 is a futile wake", "PR #219"),
    ("history-voice", "Pre-fix the wrapper only dropped the runtime", "Pre-fix"),
    ("design-ref", "the fence from design §3 stays closed", "design §3"),
    ("our-machines", "MEASURED on the authoring desk in August", "authoring desk"),
    ("plan-label", "an expired session is refused server-side (I4)", "(I4)"),
    ("promise-voice", "the Windows port is coming soon", "coming soon"),
    ("approval-voice", "the verb is one-shot by decision", "by decision"),
    ("review-actor", "REVIEW ITEM 7: a corrupt value must not be adopted", "REVIEW ITEM"),
    ("plan-step", "the sprint after this one widens the window", "sprint"),
    ("plan-label", "milestone M2 closes the encoder", "milestone M2"),
    ("plan-label", "the A0 era shipped without the guard", "A0 era"),
    ("change-ref", "the encoder change closes #482", "closes #482"),
    ("review-actor", "a subagent reads the page before an edit", "subagent"),
    ("review-actor", "As an AI a model cannot open the file", "As an AI"),
    ("review-actor", "Let me walk through the frame layout", "Let me"),
    ("approval-voice", "we agreed to keep the flag", "we agreed"),
    ("deferred-work", "XXX: the parser drops a byte", "XXX:"),
    ("deferred-work", "HACK: reach through the mutex", "HACK:"),
    ("deferred-work", "the launch branch carries the encoder", "launch branch"),
    ("deferred-work", "WIP: the encoder", "WIP"),
    ("deferred-work", "the wire size is to be confirmed", "to be confirmed"),
    ("our-machines", "our robot carries the driver", "our robot"),
    ("our-machines", "the publisher role is arn:aws:iam", "arn:aws:"),
    ("our-machines", "account 123456789012 owns the archive", "account 123456789012"),
    ("our-machines", "the bucket id is in the deploy notes", "bucket id"),
    ("proof-tag", "every mutant RUN under the cap", "mutant RUN"),
    ("history-voice", "it bit us twice before the guard landed", "bit us"),
    ("history-voice", "the flag was renamed from an older spelling", "was renamed from"),
    ("history-voice", "the old version dropped a byte", "the old version"),
    ("history-voice", "this commit renames the flag", "this commit"),
    ("history-voice", "in this change the flag is renamed", "in this change"),
    ("candour-voice", "we found the parser dropped a byte", "we found"),
    ("candour-voice", "I measured the round trip", "I measured"),
]
WORKSTATE_NEIGHBOURS = [
    ("hardware-status", "gated on a feature flag, and the hardware gate stays shut"),
    ("who-decided", "ruled out by the type system; a removal is a maintainer ruling"),
    ("plan-step", "two chunks of 4 MiB each, then stage 2 of the pipeline, and a sprinting counter"),
    ("review-round", "ground 3 of the pin header, the bypass-2 valve, a wave-shaped plot"),
    ("session-id", "the opt3 preset and a 12 pt font"),
    ("deferred-work", "follow the link, look up the value, keep a TODO list, WIPE the ring, an XXX redaction"),
    ("proof-tag", "UNVERIFIED coverage is reported as such, and every mutant runs under the cap"),
    ("our-machines", "the desk, a bounding box, a Box<dyn Trait> value, our own account 12345 and a bucket of tokens"),
    ("candour-voice", "a dishonest peer is refused; we find the parser sound and I run the suite"),
    ("change-ref", "colour #2196f3, issue number 12 upstream, a PRNG seed, and the writer closes 482 handles"),
    ("history-voice", "a prefix match, a fixed point, postfix notation, this committed value, the oldest version"),
    ("design-ref", "the designated section 3 of this page"),
    ("plan-label", "a C1 processor state, a NEL (C1) control character, WS1 as a shell variable, the A0 error code and milestone tracking"),
    ("promise-voice", "the soonest deadline wins, and the gap is acknowledged in the limits table"),
    ("approval-voice", "the merge re-sorts by decision position before publishing, and we agree on the wire format"),
    ("review-actor", "each Kahn peel wave is one level, a tolerant compare waves it through, and a \
false alarm would train an operator to skim the line"),
]
FIXTURE_WS_LEDGER = (
    "3 deferred-work crates/lib_clean/src/todo.rs\n"
    "2 plan-step crates/ws_ledger/src/at.rs\n"
    "1 plan-step crates/ws_ledger/src/above.rs\n"
    "3 plan-step crates/ws_ledger/src/below.rs\n"
    "1 plan-step crates/ws_gone/src/lib.rs\n"
    "1 candour-voice docs/ws_page.md\n"
    "1 approval-voice crates/ws/src/caught.rs\n"
)


def _put(root, rel, content):
    full = os.path.join(root, rel)
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, "w", encoding="utf-8") as fh:
        fh.write(content)


def build_fixture(root):
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "public_surface_phrases.txt"), encoding="utf-8") as fh:
        phrases = fh.read()
    _put(root, PHRASES_FILE, phrases)
    with open(os.path.join(here, os.path.basename(WORKSTATE_FILE)), encoding="utf-8") as fh:
        _put(root, WORKSTATE_FILE, fh.read())
    _put(root, ENTITY_FILE, "# the declared legal name\nAcme Systems Inc.\n")
    _put(root, WORKSTATE_LEDGER_FILE, WORKSTATE_LEDGER_HEADER + FIXTURE_WS_LEDGER)
    _put(root, "crates/ws/src/caught.rs", "".join("// %s\n" % line for _key, line, _m in WORKSTATE_CAUGHT) + "pub fn f() {}\n")
    _put(root, "crates/ws/src/controls.rs", "".join("// %s\n" % line for _key, line in WORKSTATE_NEIGHBOURS) + "pub fn g() {}\n")
    _put(root, "crates/ws/tests/it.rs", "// a test comment ships too: see Phase 4 of the plan\n#[test] fn t() {}\n")
    _put(root, "crates/ws_ledger/src/at.rs", "// chunk 1 wired the seam\n// chunk 2 wired the drain\n// the reader finds seq 0 in chunk 7 of the recording\npub fn f() {}\n")
    _put(root, "crates/ws_ledger/src/above.rs", "// chunk 1 wired the seam\n// chunk 2 wired the drain\npub fn f() {}\n")
    _put(root, "crates/ws_ledger/src/below.rs", "// chunk 1 wired the seam\npub fn f() {}\n")
    _put(root, "docs/ws_page.md", "# Limits\n\nThe honest wall is client isolation.\n")
    _put(root, "docs/ws_allowed.md", "# Recording\n\nA reader seeks to seq 0 in chunk 2 of the file.\n")
    _put(root, "crates/ws_allowed/src/lib.rs",
         "// Undo: git revert <this commit> to put the file back\n"
         "// the tool does not reverse this commit either\n"
         "// this commit renames the flag with nothing excusing it\n"
         "pub fn k() {}\n")
    _put(root, "docs/benchmarks/results/pkg-cited/run.log", "pass-5 on the box: raw evidence is never rewritten\n")
    _put(root, "docs/legal/HISTORY.md", "# History\n\nThe founders relicensed the tree.\n")
    _put(root, ALLOW_FILE, "# fixture allow list\n"
         "crates/ws_ledger/src/at.rs | work-state | seq 0 in chunk 7 | an MCAP chunk index is the recording format's own number\n"
         "docs/ws_allowed.md | work-state | seq 0 in chunk 2 | an MCAP chunk index is the recording format's own number\n"
         "examples/gate_only | examples-shape | no Cargo.toml | a container gate, not a workspace: the maintainer ruling is pending\n"
         "crates/ws_allowed/src/lib.rs | work-state | git revert <this commit> | the undo instruction names the reader's own commit\n"
         "crates/ws_allowed/src/lib.rs | work-state | does not reverse this commit | the refusal names the reader's own commit\n"
         "docs/never.md | docs-refs | * | a stale entry that excuses nothing and must be reported\n")
    _put(root, LEDGER_FILE, LEDGER_HEADER + "1 crates/lib_ledgered/src/lib.rs\n3 crates/lib_stale/src/lib.rs\n2 crates/gone/src/lib.rs\n")
    _put(root, CLI_FILE, FIXTURE_CLI)
    _put(root, CLI_FAMILIES_MOD, FIXTURE_FAMILIES_MOD)
    _put(root, CLI_FAMILIES_DIR + "schema.rs", FIXTURE_FAMILY)
    _put(root, CLI_FAMILIES_DIR + "orphan.rs", FIXTURE_FAMILY.replace("Schema", "Orphan"))
    _put(root, "crates/cerulion_core/src/lib.rs", "pub fn core() {}\n")
    _put(root, "crates/lib_ledgered/src/lib.rs", 'pub fn f() -> &\'static str { "one \u2014 dash" }\n')
    _put(root, "crates/lib_stale/src/lib.rs", 'pub fn f() -> &\'static str { "one \u2013 dash" }\n')
    _put(root, "crates/lib_new/src/lib.rs", 'pub fn f() -> &\'static str { "a \u2014 b" } // a \u2014 comment dash is exempt\n')
    _put(root, "crates/lib_clean/src/lib.rs", "// a comment \u2014 with a dash is exempt\npub fn f() {}\n")
    _put(root, "crates/lib_clean/src/todo.rs", "// TODO(needs-calibration): a reason, not a person\n// TODO(" + "someone): an owner\n// FIXME(" + "x): an owner\npub fn g() {}\n")
    _put(root, "crates/lib_clean/src/id.rs", "// see " + "C" + "ER" + "-" + "123" + " for history\npub fn h() {}\n")
    _put(root, "crates/lib_clean/Cargo.toml", '[package]\nname = "lib_clean"\ndescription = "clean \u2014 description"\n')
    _put(root, "crates/lib_new/Cargo.toml", '[package]\nname = "lib_new"\ndescription = "plain description"\n')
    _put(root, "crates/lib_clean/tests/it.rs",
         '#[test] fn t() { let _ = "a \u2014 dash in a test is exempt"; }\n'
         '// Acme Systems Corp. in a test path is outside the shipped set.\n')
    _put(root, "crates/test_fixtures/fx/src/lib.rs", 'pub const S: &str = "fixture \u2014 exempt";\n')
    _put(root, ".github/workflows/ci.yml", "name: CI \u2014 dashed\non: push\njobs:\n  a:\n    steps:\n      - name: plain step\n        run: echo hi # a \u2014 comment\n")
    _put(root, "CHANGELOG.md", "## 0.2.0\n- C" + "ER-999 may be cited here\n")
    _put(root, "README.md", FIXTURE_README
         + "\nPublished by Acme Systems Inc., and by The Acme Systems Inc., the same name with a word in front.\n"
         + "ACME SYSTEMS INC. shouts it, while MyAcme Systems, Inc. and Acme Systems Incidentally are other words.\n"
         + "\nAcme Systems\n\nIncorporated feedback shaped the API: a blank line ends the sentence.\n"
         + "Acme Systems Co-operative is another word, Acme works with Foo Inc. is two companies,\n"
         + "and Acme Robotics Systems Inc. adds a word the name does not have.\n"
         + "Acme Robotics Inc. is a different company that shares one word.\n")
    _put(root, "CITATION.cff",
         'cff-version: 1.2.0\nauthors:\n  - name: "Acme Systems, Inc. and contributors"\n')
    _put(root, "crates/lib_clean/src/legal.rs",
         "//! Shipped by Acme Systems Ltd.\n"
         "//! Earlier releases said Acme Inc., which DROPS a word of the name.\n"
         "//! The notes wrap it as Acme\n//! Systems Corp. behind a comment prefix.\n"
         "//! A narrow column wraps it over Acme\n//! Systems\n//! Ltd. three lines.\n"
         "pub fn legal() {}\n")
    _put(root, "docs/legal/AUTHORS",
         "Acme Systems Incorporated\nAcme Systems Corporation\nAcme Systems Limited\n"
         "Acme Systems GmbH\nAcme Systems Co.\n"
         "Acme Systems Inc\nAcme\u00a0Systems Inc.\n"
         "> Acme\n> Systems Ltd.\n"
         "# Acme\n# Systems Corp.\n"
         "Acme Systems Inc. LLC\n")
    _put(root, ".github/CLA/individual.md", "# Agreement\n\nThis agreement is with Acme\nSystems Inc. and nobody else.\n")
    _put(root, "docs/legal/NOTICE",
         "Acme Systems\n"
         "Copyright (c) 2026 Acme Systems Inc. and the Acme Systems Contributors\n"
         "\n"
         "            Copyright (c) 2008, Willow Garage, Inc. The repository LICENSE applies.\n"
         "Portions copyright Eclipse Foundation Inc.\n"
         "A later line writes it Acme Systems LLC instead.\n")
    _put(root, "docs/page.md", FIXTURE_PAGE)
    _put(root, ".agents/skills/verify-cerulion/references/features/timer.md",
         "[Missing journey](missing-journey.md) and [launch](../../SKILL.md).\n")
    _put(root, ".agents/skills/verify-cerulion/SKILL.md", "# Verify Cerulion\n")
    _put(root, "docs/RELEASE_NOTES", "an all-caps file a page may link\n")
    _put(root, "docs/CLAUDE.md", "@AGENTS.md\n")
    _put(root, "docs/guide.md", "@AGENTS.md\n")
    _put(root, "docs/AGENTS.md", "This guide points at `crates/x/AGENTS.md`.\n")
    _put(root, "docs/internals/gates.md", "The gate list is in `crates/cerulion_core/AGENTS.md`.\n")
    _put(root, ".github/nested/deep/AGENTS.md", "A nested guide names `crates/y/AGENTS.md`.\n")
    _put(root, "docs/PERFORMANCE.md", "# Performance\n\nThe 64 B p50 is 4.08 µs.\n")
    _put(root, "docs/media/used.svg", "<svg/>\n")
    _put(root, "docs/media/orphan.png", "PNG-ish text\n")
    _put(root, "docs/media/index-only.svg", "<svg/>\n")
    _put(root, "docs/media/README.md", "| `index-only.svg` | listed only here |\n")
    _put(root, "docs/media/charts/gen.py", "print('generator')\n")
    _put(root, "docs/benchmarks/README.md", "Packages: pkg-cited\n")
    _put(root, "docs/benchmarks/results/pkg-cited/HEADLINE.md", FIXTURE_HEADLINE)
    _put(root, "docs/benchmarks/results/pkg-cited/lockstep/results.csv", FIXTURE_CSV)
    _put(root, "docs/benchmarks/results/pkg-uncited/HEADLINE.md", "# nobody links this\n")
    _put(root, "benches/README.md", "Trees: latency\n")
    _put(root, "benches/latency/README.md", "# latency bench\n")
    _put(root, "benches/orphanbench/run.sh", "#!/bin/sh\n")
    _put(root, "examples/good_ws/Cargo.toml", "[workspace]\nmembers = [\"nodes/*\"]\n")
    _put(root, "examples/good_ws/graphs/good.yaml", "prefix: good\nnodes: []\n")
    _put(root, "examples/good_ws/nodes/timer/src/lib.rs", FIXTURE_NODE_OK)
    _put(root, "examples/good_ws/nodes/timer/tests/harness.rs", "fn h() { let _ = GraphRuntime::build(a, b, &c, d); }\n")
    _put(root, "examples/good_ws/README.md", "Run: `cerulion graph run good`\n")
    _put(root, "examples/bad_ws/Cargo.toml", "[workspace]\n")
    _put(root, "examples/bad_ws/nodes/two/src/lib.rs", FIXTURE_NODE_BAD)
    _put(root, "examples/bad_ws/nodes/split/src/lib.rs", "mod nested;\n#[cerulion_node]\nstruct One;\n")
    _put(root, "examples/bad_ws/nodes/split/src/nested.rs", "#[cerulion_node]\nstruct Two;\n")
    _put(root, "examples/good_ws/nodes/alternate/src/lib.rs", "mod implementation;\n")
    _put(root, "examples/good_ws/nodes/alternate/src/implementation.rs", "#[cerulion_node]\nstruct Only;\n")
    _put(root, "examples/good_ws/nodes/out_of_line/src/lib.rs",
         "#[cfg(test)]\nmod tests;\n#[cerulion_node]\nstruct Only { value: u32 }\n")
    _put(root, "examples/good_ws/nodes/out_of_line/src/tests.rs", "#[test]\nfn test() {}\n")
    _put(root, "examples/good_ws/nodes/inline_attribute/src/lib.rs",
         "#[cfg(test)] mod tests;\nmod production {\n    #[cerulion_node]\n    struct Only;\n}\n")
    _put(root, "examples/good_ws/nodes/inline_attribute/src/tests.rs", "#[test]\nfn test() {}\n")
    _put(root, "examples/gate_only/Dockerfile", "FROM scratch\n")
    _put(root, "examples/gate_only/graphs/g.yaml", "prefix: g\n")
    _put(root, "examples/gate_only/nodes/n/src/lib.rs", "#[cerulion_node]\nstruct N;\n")
    _put(root, "crates/lib_clean/examples/prog.rs", "fn main() { let cfg = parse_graph(\"prefix: p\"); let _m = TransportManager::get_or_init(); }\n")
    _put(root, "AGENTS.md", "# guide\n\nRun `cargo test -p lib_clean --example prog` never.\n")
    _put(root, "shape/damaged.rs", FIXTURE_DAMAGED)
    _put(root, "shape/careful.rs", FIXTURE_CAREFUL)
    for cmd in (["git", "init", "-q"], ["git", "add", "-A"]):
        r = subprocess.run(cmd, cwd=root, capture_output=True)
        if r.returncode != 0:
            raise CannotRun("fixture git %s failed: %s" % (cmd[1], r.stderr.decode("utf-8", "replace")))


EXPECTED = [
    ("examples-shape", "examples/bad_ws", "no graphs/*.yaml"),
    ("examples-shape", "examples/bad_ws/nodes/two/src/lib.rs", "declares 2 #[cerulion_node]"),
    ("examples-shape", "examples/bad_ws/nodes/split/src/lib.rs", "declares 2 #[cerulion_node]"),
    ("examples-shape", "examples/bad_ws/nodes/two/src/lib.rs", "graph built in code (parse_graph()"),
    ("examples-shape", "examples/bad_ws/nodes/two/src/lib.rs", "graph built in code (Box<dyn NodeEntry>)"),
    ("examples-shape", "examples/bad_ws/nodes/two/src/lib.rs", "graph built in code (GraphRuntime::build)"),
    ("examples-shape", "crates/lib_clean/examples/prog.rs", "graph built in code (parse_graph()"),
    ("examples-shape", "crates/lib_clean/examples/prog.rs", "graph built in code (TransportManager::get_or_init)"),
    ("examples-shape", "docs/page.md", "`cargo ... --example`"),
    ("examples-shape", "AGENTS.md", "`cargo ... --example`"),
    ("docs-refs", "docs/page.md", "link target missing.md"),
    ("docs-refs", ".agents/skills/verify-cerulion/references/features/timer.md",
     "link target missing-journey.md"),
    ("docs-refs", "docs/page.md", "link target STUDIO_MACOS_DOWNLOAD_URL is an unreplaced placeholder token"),
    ("docs-refs", "docs/page.md", "link target ../NOTICE resolves to NOTICE"),
    ("docs-refs", "docs/page.md", "link target media/missing-dark.svg resolves to docs/media/missing-dark.svg"),
    ("docs-refs", "docs/page.md", "link target media/missing-fallback.svg resolves to docs/media/missing-fallback.svg"),
    ("docs-refs", "docs/page.md", "`cerulion graph frobnicate` is not a cerulion verb"),
    ("docs-refs", "docs/page.md", "`cerulion replay` is not a cerulion verb"),
    ("docs-refs", "docs/page.md", "`cerulion account devices purge` is not a cerulion verb"),
    ("docs-refs", "docs/page.md", "`cerulion bogus` is not a cerulion verb"),
    ("docs-refs", "docs/page.md", "`cerulion orphan` is not a cerulion verb"),
    ("docs-refs", "docs/page.md", "`cerulion graph liftoff` is not a cerulion verb"),
    ("docs-refs", "docs/page.md", "pre-move path spelling `cerulion_core/`"),
    ("docs-refs", "docs/page.md", "pre-move path spelling `scripts/`"),
    ("docs-refs", "docs/page.md", "`USER_API.md` no longer exists"),
    ("docs-refs", ALLOW_FILE, "stale allow entry for docs/never.md"),
    ("unreferenced-media", "docs/media/orphan.png", "not referenced"),
    ("unreferenced-media", "docs/media/index-only.svg", "not referenced"),
    ("bench-citation", "docs/benchmarks/results/pkg-uncited", "not linked"),
    ("bench-citation", "benches/orphanbench", "not named"),
    ("shipped-text", "crates/lib_new/src/lib.rs", "typographic dash in shipped text (1 in the file, ledger allows 0)"),
    ("shipped-text", "crates/lib_clean/Cargo.toml", "typographic dash"),
    ("shipped-text", ".github/workflows/ci.yml", "typographic dash"),
    ("shipped-text", "docs/page.md", "typographic dash"),
    ("shipped-text", "crates/lib_clean/src/todo.rs", "`TODO(" + "someone)` names an owner"),
    ("shipped-text", "crates/lib_clean/src/todo.rs", "`FIXME(" + "x)` names an owner"),
    ("shipped-text", "crates/lib_clean/src/id.rs", "tracker id"),
    ("shipped-text", "docs/page.md", "`Rust 1." + "88` is a claim"),
    ("shipped-text", "docs/page.md", "`not yet published" + " to crates.io` is a claim"),
    ("shipped-text", "docs/page.md", "`" + "wait" + "list` is a claim"),
    ("shipped-text", "docs/page.md", "a pictograph on a shipped page (U+1F680)"),
    ("shipped-text", "docs/page.md", "a pictograph on a shipped page (U+26A0)"),
    ("shipped-text", "docs/page.md", "a pictograph on a shipped page (U+FE0F)"),
    ("shipped-text", "README.md", "the legal name reads `ACME SYSTEMS INC.` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    ("shipped-text", "CITATION.cff", "the legal name reads `Acme Systems, Inc.` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    (":3: shipped-text", ".github/CLA/individual.md", "the legal name reads `Acme\\nSystems Inc.` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    ("shipped-text", "docs/legal/NOTICE", "the legal name reads `Acme Systems LLC` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    ("shipped-text", "crates/lib_clean/src/legal.rs", "the legal name reads `Acme Systems Ltd.` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    ("shipped-text", "crates/lib_clean/src/legal.rs", "the legal name reads `Acme Inc.` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    ("shipped-text", "crates/lib_clean/src/legal.rs", "the legal name reads `Acme\\n//! Systems Corp.` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    ("shipped-text", "crates/lib_clean/src/legal.rs", "the legal name reads `Acme\\n//! Systems\\n//! Ltd.` here and `Acme Systems Inc.` in " + ENTITY_FILE),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme Systems Inc.` here, and ` LLC` follows it"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme Systems Incorporated` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme Systems Corporation` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme Systems Limited` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme Systems GmbH` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme Systems Co.` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme Systems Inc` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme\\u00a0Systems Inc.` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme\\n> Systems Ltd.` here"),
    ("shipped-text", "docs/legal/AUTHORS", "the legal name reads `Acme\\n# Systems Corp.` here"),
    ("work-state", "crates/ws_allowed/src/lib.rs", "`history-voice` wording `this commit`: `// this commit renames the flag with nothing excusing it`"),
    ("work-state", "crates/ws/tests/it.rs", "`plan-step` wording `Phase 4`"),
    ("work-state", "crates/ws_ledger/src/above.rs", "`plan-step` wording `chunk 1`: `// chunk 1 wired the seam` (2 such lines in the file, the ledger allows 1)"),
    ("work-state", "crates/ws_ledger/src/above.rs", "`plan-step` wording `chunk 2`: `// chunk 2 wired the drain` (2 such lines in the file, the ledger allows 1)"),
    ("work-state", "crates/ws_ledger/src/below.rs", "the work-state ledger says 3 `plan-step` line(s) but the file carries 1"),
    ("work-state", WORKSTATE_LEDGER_FILE, "names crates/ws_gone/src/lib.rs"),
    ("work-state", WORKSTATE_LEDGER_FILE, "docs/ws_page.md is a user-facing page and may never be ledgered"),
    ("work-state", WORKSTATE_LEDGER_FILE, "`approval-voice` may never be ledgered"),
    ("work-state", "docs/ws_page.md", "`candour-voice` wording `honest`: `The honest wall is client isolation.`"),
    ("numbers-without-data", "README.md", "figure 15.9 is in no shipped package"),
    ("numbers-without-data", "README.md", "figure 9.99 is in no shipped package"),
    ("numbers-without-data", "README.md", "figure 7.77 is in no shipped package"),
    ("agent-file-ref", "docs/page.md", "`AGENTS.md` is an agent instruction file"),
    ("agent-file-ref", "docs/page.md", "`CLAUDE.md` is an agent instruction file"),
    ("agent-file-ref", "docs/guide.md", "`AGENTS.md` is an agent instruction file"),
]


EXPECTED.extend(("work-state", "crates/ws/src/caught.rs", "`%s` wording `%s`: `// %s`" % (key, matched, line)) for key, line, matched in WORKSTATE_CAUGHT)


def self_test(out=sys.stdout):
    arms = 0

    def arm(name, ok, detail=""):
        nonlocal arms
        arms += 1
        if not ok:
            out.write("check_public_surface --self-test: FAIL at arm %r %s\n" % (name, detail))
            sys.exit(1)

    tree = parse_cli_tree(FIXTURE_CLI)
    arm("verb-tree-oracle", tree == EXPECTED_TREE, repr(tree))
    tree = parse_cli_tree(FIXTURE_CLI, [("families/schema.rs", FIXTURE_FAMILY)])
    arm("verb-tree-family", tree == dict(EXPECTED_TREE, schema={"create": {}, "list": {}}), repr(tree))
    try:
        parse_cli_tree(FIXTURE_CLI, [("families/graph.rs", FIXTURE_FAMILY.replace("Schema {", "Graph {"))])
        arm("verb-tree-family-duplicate", False, "a family redefining `graph` was accepted")
    except CannotRun:
        arm("verb-tree-family-duplicate", True)
    tree = parse_cli_tree(FIXTURE_CLI, [("families/schema.rs", FIXTURE_FAMILY.replace(
        "#[derive(Subcommand)]\nenum SchemaCmd", "#[derive(Debug, Subcommand)]\nenum SchemaCmd"))])
    arm("verb-tree-family-debug-derived-root", tree == dict(EXPECTED_TREE, schema={"create": {}, "list": {}}), repr(tree))
    try:
        parse_cli_tree(FIXTURE_CLI, [("families/schema.rs", FIXTURE_FAMILY.replace(
            "#[derive(Subcommand)]\nenum SchemaCmd", "#[derive(Subcommand)]\nenum Stray {\n    Loose,\n}\n\n#[derive(Subcommand)]\nenum SchemaCmd"))])
        arm("verb-tree-family-two-roots", False, "a family module with two top-level enums was accepted")
    except CannotRun:
        arm("verb-tree-family-two-roots", True)
    nested_src = 'const PARENT: &str = "graph";\n\n#[derive(Subcommand)]\nenum GraphExtra {\n    Inspect {\n        name: String,\n    },\n}\n'
    tree = parse_cli_tree(FIXTURE_CLI, (), [("families/nested/graph_extra.rs", nested_src)])
    arm("verb-tree-nested", tree == dict(EXPECTED_TREE, graph=dict(EXPECTED_TREE["graph"], inspect={})), repr(tree))
    commented = '/*\nconst PARENT: &str = "nope";\n*/\n// const PARENT: &str = "nope";\n/*\n#[derive(Subcommand)]\nenum Ghost {\n    Haunt,\n}\n*/\n' + nested_src
    tree = parse_cli_tree(FIXTURE_CLI, (), [("families/nested/graph_extra.rs", commented)])
    arm("verb-tree-nested-commented-decoys", tree == dict(EXPECTED_TREE, graph=dict(EXPECTED_TREE["graph"], inspect={})), repr(tree))
    in_string = 'const DOC: &str = r#"\nconst PARENT: &str = "nope";\n#[derive(Subcommand)]\nenum Ghost {\n    Haunt,\n}\n"#;\n\n' + nested_src
    tree = parse_cli_tree(FIXTURE_CLI, (), [("families/nested/graph_extra.rs", in_string)])
    arm("verb-tree-nested-string-decoys", tree == dict(EXPECTED_TREE, graph=dict(EXPECTED_TREE["graph"], inspect={})), repr(tree))
    for label, bad in (("verb-tree-nested-duplicate", nested_src.replace("Inspect {", "Run {")),
                       ("verb-tree-nested-unknown-parent", nested_src.replace('"graph"', '"nope"')),
                       ("verb-tree-nested-no-parent", nested_src.replace('const PARENT: &str = "graph";', "")),
                       ("verb-tree-nested-two-parents", 'const PARENT: &str = "schema";\n' + nested_src),
                       ("verb-tree-nested-only-commented-parent", nested_src.replace('const PARENT: &str = "graph";', '/*\nconst PARENT: &str = "graph";\n*/'))):
        try:
            parse_cli_tree(FIXTURE_CLI, (), [("families/nested/graph_extra.rs", bad)])
            arm(label, False, "accepted")
        except CannotRun:
            arm(label, True)
    fams = [CLI_FAMILIES_MOD, CLI_FAMILIES_DIR + "schema.rs", CLI_FAMILIES_DIR + "orphan.rs"]
    arm("families-registered-only", registered_family_paths(FIXTURE_FAMILIES_MOD, fams) == [CLI_FAMILIES_DIR + "schema.rs"],
        repr(registered_family_paths(FIXTURE_FAMILIES_MOD, fams)))
    arm("families-nested-module", registered_family_paths(FIXTURE_FAMILIES_MOD, [CLI_FAMILIES_DIR + "schema/mod.rs"]) == [CLI_FAMILIES_DIR + "schema/mod.rs"])
    wrapped_fams = fams + [CLI_FAMILIES_DIR + "service.rs", CLI_FAMILIES_DIR + "doctor.rs"]
    arm("families-wrapped-list", registered_family_paths(FIXTURE_FAMILIES_MOD_WRAPPED, wrapped_fams)
        == ["crates/cerulion_cli/src/families/schema.rs", "crates/cerulion_cli/src/families/service.rs", "crates/cerulion_cli/src/families/doctor.rs"],
        repr(registered_family_paths(FIXTURE_FAMILIES_MOD_WRAPPED, wrapped_fams)))
    arm("families-none-without-registry", registered_family_paths(None, [CLI_FILE]) == [])
    nested_mod = "mod graph_extra;\n\npub(crate) static NESTED: &[&dyn NestedVerbs] = &[&graph_extra::GraphExtra];\n"
    nested_files = [CLI_NESTED_MOD, CLI_NESTED_DIR + "graph_extra.rs", CLI_NESTED_DIR + "orphan.rs"]
    arm("nested-registered-only", registered_nested_paths(nested_mod, nested_files) == [CLI_NESTED_DIR + "graph_extra.rs"],
        repr(registered_nested_paths(nested_mod, nested_files)))
    nested_mod_wrapped = ("mod graph_extra;\nmod topic_extra;\n\npub(crate) static NESTED: &[&dyn NestedVerbs] =\n"
                          "    &[&graph_extra::GraphExtra, &topic_extra::TopicExtra];\n")
    wrapped_nested_files = nested_files + [CLI_NESTED_DIR + "topic_extra.rs"]
    arm("nested-wrapped-list", registered_nested_paths(nested_mod_wrapped, wrapped_nested_files)
        == ["crates/cerulion_cli/src/families/nested/graph_extra.rs", "crates/cerulion_cli/src/families/nested/topic_extra.rs"],
        repr(registered_nested_paths(nested_mod_wrapped, wrapped_nested_files)))
    arm("nested-not-a-family", registered_family_paths(FIXTURE_FAMILIES_MOD, fams + nested_files) == [CLI_FAMILIES_DIR + "schema.rs"])
    for name, mod_src in (("nested-no-registry", None), ("nested-no-list", "mod graph_extra;\n"),
                          ("nested-undeclared-module", nested_mod.replace("mod graph_extra;", ""))):
        try:
            registered_nested_paths(mod_src, nested_files)
            arm(name, False, "the registry was accepted")
        except CannotRun:
            arm(name, True)
    wired = ("mod nested;\n\npub(crate) fn cli_command() -> Command {\n"
             "    let cmd = build(Cli::command());\n"
             "    match nested::attach(cmd, nested::NESTED) {\n        Ok(cmd) => cmd,\n        Err(e) => panic!(\"{e}\"),\n    }\n}\n")
    unwired = wired.replace("nested::attach(cmd, nested::NESTED)", "Ok::<_, String>(cmd)")
    for name, mod_src in (("nested-wired", wired),
                          ("nested-wired-expect", wired.replace("    match nested::attach(cmd, nested::NESTED) {\n        Ok(cmd) => cmd,\n        Err(e) => panic!(\"{e}\"),\n    }\n",
                                                                "    nested::attach(cmd, nested::NESTED).expect(\"nested verbs\")\n"))):
        try:
            check_nested_wiring(mod_src)
            arm(name, True)
        except CannotRun as e:
            arm(name, False, str(e))
    for name, mod_src in (
            ("nested-wiring-no-module", wired.replace("mod nested;", "")),
            ("nested-wiring-no-attach", unwired),
            ("nested-wiring-test-only-attach", unwired + "\n#[cfg(test)]\nmod tests {\n    fn t(c: Command) -> Command {\n"
             "        nested::attach(c, nested::NESTED).unwrap()\n    }\n}\n"),
            ("nested-wiring-helper-attach", unwired + "\nfn helper(c: Command) -> Command {\n"
             "    nested::attach(c, nested::NESTED).unwrap()\n}\n"),
            ("nested-wiring-comment-attach", unwired.replace("Ok::<_, String>(cmd)", "/* nested::attach(cmd, nested::NESTED) */ Ok::<_, String>(cmd)")),
            ("nested-wiring-no-factory", wired.replace("fn cli_command()", "fn other()")),
            ("nested-wiring-result-dropped", wired.replace("    match nested::attach(cmd, nested::NESTED) {\n        Ok(cmd) => cmd,\n        Err(e) => panic!(\"{e}\"),\n    }\n",
                                                           "    let _ = nested::attach(cmd.clone(), nested::NESTED);\n    cmd\n")),
            ("nested-wiring-result-ignored-arm", wired.replace("Ok(cmd) => cmd,", "Ok(_attached) => Cli::command(),")),
            ("nested-wiring-result-statement", wired.replace("        Err(e) => panic!(\"{e}\"),\n    }\n}", "        Err(e) => panic!(\"{e}\"),\n    };\n    Cli::command()\n}"))):
        try:
            check_nested_wiring(mod_src)
            arm(name, False, "the wiring was accepted")
        except CannotRun:
            arm(name, True)
    for name, mod_src, tree_files in (
            ("families-no-registry", None, fams[1:]),
            ("families-no-list", "mod schema;\n", fams),
            ("families-two-lists", FIXTURE_FAMILIES_MOD + FIXTURE_FAMILIES_MOD.split("\n\n")[1], fams),
            ("families-wrapped-and-flat-lists", FIXTURE_FAMILIES_MOD_WRAPPED + FIXTURE_FAMILIES_MOD.split("\n\n")[1], wrapped_fams),
            ("families-undeclared-module", FIXTURE_FAMILIES_MOD.replace("mod schema;", ""), fams),
            ("families-entry-not-a-path", FIXTURE_FAMILIES_MOD.replace("&schema::Schema", "SCHEMA"), fams),
            ("families-no-source", FIXTURE_FAMILIES_MOD, [CLI_FAMILIES_MOD]),
            ("families-two-sources", FIXTURE_FAMILIES_MOD, fams + [CLI_FAMILIES_DIR + "schema/mod.rs"])):
        try:
            registered_family_paths(mod_src, tree_files)
            arm(name, False, "the registry was accepted")
        except CannotRun:
            arm(name, True)
    arm("kebab", kebab("RunWorker") == "run-worker" and kebab("Ros2") == "ros2")
    code, lits = lex_rust('fn f<\'a>(x: &\'a str) { let c = \'"\'; let s = "q \u2014 \\" e"; /* c \u2014 */ // t \u2014\n let r = r#"raw \u2014 "#; }')
    arm("lexer-literals", [b for _, b in lits] == ['q \u2014 \\" e', 'raw \u2014 '], repr(lits))
    arm("lexer-code-view", "\u2014" not in code and "r#" in code and len(code) > 0)
    regions = cfg_test_regions(lex_rust(FIXTURE_NODE_OK)[0])
    arm("cfg-test-region", len(regions) == 1 and regions[0][0] == 19 and regions[0][1] >= 24, repr(regions))
    arm("literal-rewrite-damaged", literal_rewrite_shape(FIXTURE_DAMAGED) == ["/producer/out"])
    arm("literal-rewrite-careful", literal_rewrite_shape(FIXTURE_CAREFUL) == [])
    arm("user-facing-oracle",
        all(is_user_facing(f) for f in ("README.md", "CHANGELOG.md", "docs/page.md", "docs/media/a.svg", "docs/AGENTS.md", "examples/go2/README.md",
                                        "crates/cerulion_bag/README.md", ".github/CONTRIBUTING.md"))
        and not any(is_user_facing(f) for f in ("AGENTS.md", "docs/internals/design.md", "examples/go2/nodes/n/src/lib.rs", "crates/cerulion_bag/AGENTS.md",
                                                "crates/cerulion_bag/src/lib.rs", ".github/workflows/ci.yml", "tools/scripts/install.sh")))
    agent_probe = ("crates/x/AGENTS.md @AGENTS.md AGENTS.md docs/CLAUDE.md MY_AGENTS.md AGENTS.mdown xCLAUDE.md"
                   " AGENTS.md. x.AGENTS.md AGENTS.md.bak")
    arm("agent-file-token-oracle",
        [m.group(1) for m in AGENT_FILE_RE.finditer(agent_probe)]
        == ["AGENTS.md", "AGENTS.md", "AGENTS.md", "CLAUDE.md", "AGENTS.md", "AGENTS.md"],
        repr([m.group(0) for m in AGENT_FILE_RE.finditer(agent_probe)]))
    arm("work-state-exclusions",
        all(WORKSTATE_EXCLUDE_RE.search(f) for f in ("docs/benchmarks/results/pkg/run.log", "Cargo.lock", "examples/go2/Cargo.lock", "docs/legal/HISTORY.md",
                                                     ".github/CLA/individual.md", "LICENSE", "tools/scripts/check_public_surface.py",
                                                     "tools/scripts/check_public_surface.sh", "tools/scripts/leak_scan.py", WORKSTATE_FILE,
                                                     WORKSTATE_LEDGER_FILE, ALLOW_FILE, "crates/native_ros2_messages/msg/std_msgs/String.msg",
                                                     "crates/rmw_cerulion/src/ffi/vendored_bindings.rs", "lint/baselines/prose_comments.json"))
        and not any(WORKSTATE_EXCLUDE_RE.search(f) for f in ("crates/cerulion_core/src/lib.rs", "tools/scripts/check_agents_md.sh", "docs/benchmarks/README.md",
                                                             "crates/native_ros2_messages/src/lib.rs", "docs/page.md", "AGENTS.md", "benches/latency/bench.py",
                                                             "lint/baselines/notes.md", "lint/rules.json", "other/lint/baselines/counts.json")))
    here_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    shipped_name, shipped_err = None, None
    try:
        shipped_name = legal_name(here_root)
        legal_name_mentions_checked(shipped_name)
    except CannotRun as exc:
        shipped_err = str(exc)
    arm("the-shipped-declaration-parses-and-is-matchable", shipped_err is None,
        shipped_err or repr(shipped_name))
    arm("the-declaration-is-a-data-file",
        ENTITY_FILE in DATA_FILES and ENTITY_FILE not in shipped_files([ENTITY_FILE])
        and WORKSTATE_EXCLUDE_RE.search(ENTITY_FILE) is not None)
    arm("visible-writes-out-what-cannot-be-seen",
        visible("a\\b") == "a\\\\b" and visible("a\nb") == "a\\nb" and visible("a\tb") == "a\\tb"
        and visible("a\rb") == "a\\rb" and visible("a\u00a0b") == "a\\u00a0b"
        and visible("a\U0001F680b") == "a\\U0001f680b"
        and visible("a\nb") != visible("a\\nb"),
        repr([visible("a\\b"), visible("a\nb"), visible("a\U0001F680b")]))
    arm("visible-is-the-identity-over-a-declared-name",
        all(visible(c) == c for c in LEGAL_NAME_CHARS), repr(sorted(LEGAL_NAME_CHARS)))
    arm("every-permitted-character-builds-a-usable-name",
        all(legal_name_mentions_checked("A%sB Inc." % c).search("A%sB Inc." % c) is not None
            for c in sorted(LEGAL_NAME_CHARS) if c not in " .,"),
        "one of the permitted characters cannot appear in a declared name")
    arm("the-refusal-names-the-suffixes-the-pattern-holds",
        all(re.compile(LEGAL_SUFFIX).fullmatch(w) for w in LEGAL_SUFFIX_WORDS), repr(LEGAL_SUFFIX_WORDS))
    for _w in LEGAL_SUFFIX_WORDS:
        _name = "Acme Systems " + _w
        try:
            _rx = legal_name_mentions_checked(_name)
        except CannotRun as _exc:
            arm("suffix:" + _w, False, str(_exc))
            continue
        _whole = _rx.search(_name)
        _variant = _rx.search(_name.upper())
        _near = _rx.search("MyAcme Systems " + _w)
        arm("suffix:" + _w,
            _whole is not None and _whole.group(0) == _name
            and _variant is not None and _variant.group(0) != _name
            and _near is None,
            repr([_whole and _whole.group(0), _variant and _variant.group(0), _near and _near.group(0)]))
    arm("a-head-with-a-regex-character-is-a-literal",
        legal_name_mentions("A.B Inc.").search("AxB Inc.") is None
        and legal_name_mentions("A.B Inc.").search("A.B Inc.") is not None)
    arm("an-interior-word-with-a-regex-character-is-a-literal",
        legal_name_mentions("Acme S.T Inc.").search("Acme SxT Inc.") is None
        and legal_name_mentions("Acme S.T Inc.").search("Acme S.T Inc.") is not None)
    arm("a-comma-in-the-declared-name-is-a-separator",
        legal_name_mentions("Acme, Systems Inc.").search("Acme Systems Inc.") is not None
        and legal_name_mentions("Acme, Systems Inc.").search("Acme, Systems Inc.") is not None)
    arm("a-final-stop-is-punctuation-when-the-declaration-omits-it",
        all(mention_is_the_declared_spelling(
                legal_name_mentions_checked(d).search("Shipped by %s. Next." % d).group(0), d)
            for d in ("Acme Systems Ltd", "Acme Systems Inc", "Acme Systems Corp")))
    arm("a-stop-the-page-dropped-is-a-finding",
        not mention_is_the_declared_spelling("Acme Systems Inc", "Acme Systems Inc.")
        and mention_is_the_declared_spelling("Acme Systems Inc.", "Acme Systems Inc"))
    arm("everything-but-the-final-stop-is-exact",
        not mention_is_the_declared_spelling("ACME SYSTEMS INC.", "Acme Systems Inc.")
        and not mention_is_the_declared_spelling("Acme Systems, Inc.", "Acme Systems Inc.")
        and not mention_is_the_declared_spelling("Acme Systems Ltd.", "Acme Systems Inc.")
        and not mention_is_the_declared_spelling("Acme Inc.", "Acme Systems Inc."))
    arm("a-second-suffix-counts-only-on-the-same-line",
        TRAILING_SUFFIX_RE.match(" LLC") is not None
        and TRAILING_SUFFIX_RE.match("\nAB Volvo") is None
        and TRAILING_SUFFIX_RE.match(" ab initio") is None)
    _sh_family = ""
    try:
        _sh = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "check_public_surface.sh"),
                   encoding="utf-8").read()
        if "THE SUFFIX FAMILY is" in _sh and "; the same list" in _sh.split("THE SUFFIX FAMILY is", 1)[1]:
            _sh_family = _sh.split("THE SUFFIX FAMILY is", 1)[1].split("; the same list", 1)[0]
            _sh_family = " ".join(_sh_family.replace("#", " ").split())
    except OSError:
        _sh_family = ""
    arm("a-suffix-that-runs-on-is-not-a-suffix",
        all(legal_name_mentions("Acme Inc.").search("Acme " + t) is None
            for t in ("Inc1", "Inc_", "Inc\u00e9", "Incidentally", "Incs"))
        and legal_name_mentions("Acme Inc.").search("Acme Inc.") is not None
        and legal_name_mentions("Acme Inc.").search("Acme Incorporated") is not None)
    arm("the-header-names-the-family-the-pattern-holds",
        bool(_sh_family)
        and all(re.search(r"(?<![A-Za-z.])" + re.escape(w) + r"(?![A-Za-z.])", _sh_family)
                for w in LEGAL_SUFFIX_WORDS),
        repr(_sh_family))
    arm("the-suffix-family-is-the-list-it-is-meant-to-be",
        LEGAL_SUFFIX_WORDS == ("Inc", "Inc.", "Incorporated", "Corp", "Corp.", "Corporation", "Co.",
                               "LLC", "LLP", "Ltd", "Ltd.", "Limited", "PLC", "GmbH", "AG",
                               "S.A.", "B.V.", "AB", "Oy", "A/S"), repr(LEGAL_SUFFIX_WORDS))
    arm("the-character-set-holds-the-punctuation-a-name-takes",
        frozenset("&.,-'/()") <= LEGAL_NAME_CHARS, repr(sorted(LEGAL_NAME_CHARS)))
    arm("the-refusal-message-names-every-suffix",
        all(w in ", ".join(LEGAL_SUFFIX_WORDS) for w in LEGAL_SUFFIX_WORDS))
    arm("the-longest-run-of-name-words-is-the-mention",
        [x.group(0) for x in legal_name_mentions("Acme Robotics Co., Ltd.").finditer("Acme Robotics Co., Ltd.")]
        == ["Acme Robotics Co., Ltd."])
    arm("one-sig-fig", all(ONE_SIG_FIG_RE.match(x) for x in ("100", "10", "2", "500")) and not any(ONE_SIG_FIG_RE.match(x) for x in ("87", "104", "4.08", "311")))
    count_words = {"seven": 7, "eight": 8, "nine": 9, "ten": 10, "eleven": 11, "twelve": 12}
    header_line = open(os.path.join(here_root, "tools/scripts/check_public_surface.sh"), encoding="utf-8").read().split("\n")[3]
    header_words = header_line.split()
    arm("the-shell-header-counts-the-classes-the-table-holds",
        len(header_words) > 1 and count_words.get(header_words[1].lower()) == len(CLASSES),
        "%r against %d classes" % (header_line, len(CLASSES)))
    with tempfile.TemporaryDirectory(prefix="public-surface-selftest-") as tmp:
        root = os.path.join(tmp, "tree")
        os.makedirs(root)
        build_fixture(root)
        import io

        buf = io.StringIO()
        rc = run_tree(root, buf)
        text = buf.getvalue()
        lines = text.rstrip("\n").split("\n")
        arm("fixture-exit-1", rc == 1, "rc=%d" % rc)
        arm("summary-last", lines[-1].startswith("check_public_surface: FAIL ("), lines[-1])
        findings = [l for l in lines if re.match(r"^\S+:\d+: [a-z-]+: ", l)]
        arm("every-finding-has-file-line-class", all(re.match(r"^[^:]+:\d+: (%s): .+" % "|".join(re.escape(c) for c in CLASSES), l) for l in findings))
        for cls, path, sub in EXPECTED:
            marker = (cls + ": ") if cls.startswith(":") else (": %s: " % cls)
            hit = [l for l in findings if l.startswith(path + ":") and marker in l and sub in l]
            arm("expected:%s:%s:%s" % (cls, path, sub), len(hit) >= 1, "\n" + text)
        arm("no-unexpected-findings", len(findings) == len(EXPECTED), "expected %d findings, got %d:\n%s" % (len(EXPECTED), len(findings), text))
        for path in ("examples/good_ws", "examples/good_ws/nodes/timer/src/lib.rs", "examples/good_ws/nodes/timer/tests/harness.rs",
                     "examples/good_ws/nodes/alternate/src/lib.rs", "examples/good_ws/nodes/alternate/src/implementation.rs",
                     "examples/good_ws/nodes/out_of_line/src/lib.rs",
                     "examples/good_ws/nodes/inline_attribute/src/lib.rs",
                     "crates/lib_ledgered/src/lib.rs", "crates/lib_clean/src/lib.rs", "crates/lib_clean/tests/it.rs",
                     "crates/test_fixtures/fx/src/lib.rs", "crates/lib_new/Cargo.toml", "CHANGELOG.md", "docs/media/used.svg",
                     "docs/benchmarks/results/pkg-cited", "benches/latency", "docs/PERFORMANCE.md", "examples/good_ws/README.md",
                     "docs/CLAUDE.md", "docs/AGENTS.md", "docs/internals/gates.md",
                     ".github/nested/deep/AGENTS.md"):
            arm("control:" + path, not any(l.startswith(path + ":") for l in findings), "\n" + text)
        for ctl_text, ctl_rel in ((" Acme Systems Co-operative ", "README.md"),
                          (" Acme works with Foo Inc. ", "README.md"),
                          (" Acme Robotics Systems Inc. ", "README.md"),
                          ("Acme Robotics Inc. is a different company", "README.md"),
                          ("MyAcme Systems, Inc.", "README.md"),
                          ("The Acme Systems Inc.", "README.md"),
                          ("Acme Systems Incidentally", "README.md"),
                          ("Acme Systems\n\nIncorporated feedback", "README.md"),
                          ("Acme Systems Corp.", "crates/lib_clean/tests/it.rs"),
                          ("@AGENTS.md", "docs/CLAUDE.md"),
                          ("crates/x/AGENTS.md", "docs/AGENTS.md"),
                          ("crates/cerulion_core/AGENTS.md", "docs/internals/gates.md"),
                          ("crates/y/AGENTS.md", ".github/nested/deep/AGENTS.md"),
                          ("RELEASE_NOTES", "docs/page.md")):
            body = open(os.path.join(root, ctl_rel), encoding="utf-8").read()
            arm("control-text-is-in-the-fixture:" + ctl_text.strip()[:34], ctl_text.strip() in body, ctl_rel)
        for sub in ("`cerulion graph run`", "`cerulion graph validate`", "`cerulion graph run-worker`", "`cerulion ros`", "`cerulion viz`",
                    "`cerulion make-it-so`", "`cerulion account devices list`", "graph bogus", "figure 4.08", "figure 5.54", "figure 15.89",
                    "figure 45.78", "figure 11.0", "figure 43.4", "figure 100", "figure 10 ", "`TODO(needs-calibration)`", "crates/cerulion_core/`", "\u2713", "\u2717",
                    "Eclipse Foundation", "Willow Garage", "MyAcme", "Incidentally", "Acme Systems Corp.",
                    "Co-operative", "works with Foo", "Acme Robotics Systems", "Acme Robotics Inc.",
                    "git revert <this commit>", "does not reverse this commit", "RELEASE_NOTES",
                    "docs/CLAUDE.md", "docs/AGENTS.md:", "docs/internals/"):
            arm("control-message:" + sub, not any(sub in l for l in findings), "\n" + text)
        ws_patterns = load_workstate_patterns(root)
        ws_compiled = dict((key, re.compile(source)) for key, source, _instead in ws_patterns)
        arm("work-state-key-set", sorted(ws_compiled) == sorted(set(key for key, _l, _m in WORKSTATE_CAUGHT)), repr(sorted(ws_compiled)))
        for key, line, matched in WORKSTATE_CAUGHT:
            m = ws_compiled[key].search(line)
            arm("work-state-caught:" + key, m is not None and m.group(0) == matched, repr(m and m.group(0)))
        for key, line in WORKSTATE_NEIGHBOURS:
            arm("work-state-neighbour:" + key, not any(rx.search(line) for rx in ws_compiled.values()), line)
        ws_lines = [l for l in findings if ": work-state: " in l]
        for path in ("crates/ws/src/controls.rs", "crates/ws_ledger/src/at.rs", "crates/lib_clean/src/todo.rs", "docs/ws_allowed.md",
                     "docs/benchmarks/results/pkg-cited/run.log", "docs/legal/HISTORY.md", ALLOW_FILE):
            arm("work-state-control:" + path, not any(l.startswith(path + ":") for l in ws_lines), "\n" + text)
        arm("work-state-note-per-fired-key", all(any(l.startswith("note: work-state: %s: write instead: " % key) for l in lines) for key in ws_compiled), text)
        arm("placeholder-is-a-finding-not-a-note",
            not any(l.startswith("note: docs-refs:") for l in lines)
            and any(l.startswith("docs/page.md:") and "STUDIO_MACOS_DOWNLOAD_URL is an unreplaced placeholder token" in l for l in findings), text)
        arm("allow-entry-excused-gate-only", not any(l.startswith("examples/gate_only:") and "no Cargo.toml" in l for l in findings))
        agent_lines = [l for l in findings if ": agent-file-ref: " in l]
        arm("the-agent-file-exclusion-is-the-name-not-the-content",
            open(os.path.join(root, "docs/CLAUDE.md"), encoding="utf-8").read()
            == open(os.path.join(root, "docs/guide.md"), encoding="utf-8").read()
            and any(l.startswith("docs/guide.md:1: agent-file-ref: ") for l in agent_lines)
            and not any(l.startswith("docs/CLAUDE.md:") for l in agent_lines), "\n".join(agent_lines))
        arm("one-agent-file-finding-per-line",
            len([l for l in agent_lines if l.startswith("docs/page.md:")]) == 2, "\n".join(agent_lines))
        arm("remedy-per-failing-class", all(any(l.startswith("remedy: %s: " % c) for l in lines) for c in CLASSES if c != "string-literal-rewrite"), text)
        clean = os.path.join(tmp, "clean")
        os.makedirs(clean)
        _put(clean, CLI_FILE, FIXTURE_CLI)
        _put(clean, PHRASES_FILE, open(os.path.join(root, PHRASES_FILE), encoding="utf-8").read())
        real_patterns = open(os.path.join(root, WORKSTATE_FILE), encoding="utf-8").read()
        _put(clean, WORKSTATE_FILE, real_patterns)
        _put(clean, ENTITY_FILE, "# the declared legal name\nAcme Systems Inc.\n")
        _put(clean, "README.md", "# clean\n\nRun `cerulion graph run demo`.\n\n"
             "Acme Systems Inc. ships it, and The Acme Systems Inc. is the same name with a word in front.\n")
        for cmd in (["git", "init", "-q"], ["git", "add", "-A"]):
            subprocess.run(cmd, cwd=clean, capture_output=True, check=True)
        buf2 = io.StringIO()
        rc2 = run_tree(clean, buf2)
        arm("clean-tree-exit-0", rc2 == 0 and buf2.getvalue().startswith("check_public_surface: OK ("), buf2.getvalue())
        arm("the-summary-names-what-the-legal-name-rule-judged",
            "legal-name=`Acme Systems Inc.` in 2 mention(s)" in buf2.getvalue(), buf2.getvalue())
        arm("the-summary-names-what-the-agent-file-rule-judged",
            "agent-file-ref over 1 user-facing file(s)" in buf2.getvalue(), buf2.getvalue())
        named = open(os.path.join(clean, "README.md"), encoding="utf-8").read()
        _put(clean, "README.md", "# clean\n\nRun `cerulion graph run demo`.\n")
        buf2c = io.StringIO()
        rc2c = run_tree(clean, buf2c)
        arm("a-tree-that-never-writes-the-name-is-a-finding",
            rc2c == 1 and "is written nowhere in shipped text" in buf2c.getvalue()
            and "in 0 mention(s)" in buf2c.getvalue(), buf2c.getvalue())
        _put(clean, ALLOW_FILE,
             "%s | shipped-text | is written nowhere | the floor is the guard this class stands behind\n" % ENTITY_FILE)
        buf2d = io.StringIO()
        rc2d = run_tree(clean, buf2d)
        arm("the-floor-cannot-be-waived",
            rc2d == 1 and "is written nowhere in shipped text" in buf2d.getvalue()
            and "stale allow entry" in buf2d.getvalue(), buf2d.getvalue())
        os.remove(os.path.join(clean, ALLOW_FILE))
        _put(clean, "README.md", named)
        clean_readme = open(os.path.join(clean, "README.md"), encoding="utf-8").read()
        _put(clean, "README.md", clean_readme + "\nAcme Systems, Inc. is the wrong spelling.\n")
        buf2b = io.StringIO()
        rc2b = run_tree(clean, buf2b)
        arm("a-second-run-reads-the-tree-as-it-is-now",
            rc2b == 1 and "Acme Systems, Inc." in buf2b.getvalue(), buf2b.getvalue())
        _put(clean, "README.md", clean_readme + "\nA dash \u2014 here.\n")
        regenerate_ledger(clean, io.StringIO())
        arm("the-dash-regenerator-reads-the-tree-as-it-is-now",
            "1 README.md" in open(os.path.join(clean, LEDGER_FILE), encoding="utf-8").read(),
            open(os.path.join(clean, LEDGER_FILE), encoding="utf-8").read())
        os.remove(os.path.join(clean, LEDGER_FILE))
        clean_cli = open(os.path.join(clean, CLI_FILE), encoding="utf-8").read()
        _put(clean, CLI_FILE, "// Phase 4 wired the seam\n" + clean_cli)
        regenerate_workstate_ledger(clean, io.StringIO())
        arm("the-work-state-regenerator-reads-the-tree-as-it-is-now",
            ("1 plan-step " + CLI_FILE) in open(os.path.join(clean, WORKSTATE_LEDGER_FILE), encoding="utf-8").read(),
            open(os.path.join(clean, WORKSTATE_LEDGER_FILE), encoding="utf-8").read())
        _put(clean, CLI_FILE, clean_cli)
        os.remove(os.path.join(clean, WORKSTATE_LEDGER_FILE))
        _put(clean, "README.md", clean_readme)
        def cannot_run(name, needle, call):
            try:
                call()
                arm(name, False, "ran")
            except CannotRun as exc:
                arm(name, needle in str(exc), str(exc))

        entity_body = open(os.path.join(clean, ENTITY_FILE), encoding="utf-8").read()
        for name, body, needle in (
                ("legal-name-file-empty-stops-the-run", "# only a comment\n", "declares no name"),
                ("legal-name-file-two-names-stops-the-run", "Acme Systems Inc.\nOther Holdings Ltd.\n", "declares 2 names"),
                ("legal-name-file-leading-whitespace-stops-the-run", "  Acme Systems Inc.\n", "leading or trailing whitespace"),
                ("legal-name-file-trailing-whitespace-stops-the-run", "Acme Systems Inc.  \n", "leading or trailing whitespace"),
                ("legal-name-that-is-only-a-suffix-stops-the-run", "LLC\n", "a suffix and no name"),
                ("legal-name-with-no-known-suffix-stops-the-run", "Acme Systems Robotics\n", "reads as nothing"),
                ("legal-name-the-rule-reads-as-shorter-stops-the-run", "Acme Inc. of Delaware\n", "reads as `Acme Inc.`"),
                ("legal-name-with-an-invisible-character-stops-the-run", "Acme\u200bSystems Inc.\n", "U+200B, which is outside"),
                ("legal-name-with-a-no-break-space-stops-the-run", "Acme\u00a0Systems Inc.\n", "U+00A0, which is outside"),
                ("legal-name-with-a-combining-mark-stops-the-run", "Acme\u034fSystems Inc.\n", "U+034F, which is outside"),
                ("legal-name-with-a-variation-selector-stops-the-run", "Acme\ufe0fSystems Inc.\n", "U+FE0F, which is outside"),
                ("legal-name-with-a-homoglyph-stops-the-run", "Acme Systems \u0406nc.\n", "U+0406, which is outside")):
            _put(clean, ENTITY_FILE, body)
            cannot_run(name, needle, lambda: run_tree(clean, io.StringIO()))
        entity_path = os.path.join(clean, ENTITY_FILE)
        with open(entity_path, "wb") as fh:
            fh.write(b"\xff\xfe" + "Acme Systems Inc.".encode("utf-16-le"))
        cannot_run("legal-name-file-unreadable-stops-the-run", "cannot read",
                   lambda: run_tree(clean, io.StringIO()))
        os.remove(entity_path)
        cannot_run("legal-name-file-missing-stops-the-run", "it declares the legal name",
                   lambda: run_tree(clean, io.StringIO()))
        _put(clean, ENTITY_FILE, entity_body)
        _put(clean, WORKSTATE_FILE, real_patterns + "session-id-two \\bqt\\d+\\b drop it\n")
        cannot_run("malformed-pattern-line-stops-the-run", "%s:%d: a pattern line is" % (WORKSTATE_FILE, real_patterns.count("\n") + 1),
                   lambda: run_tree(clean, io.StringIO()))
        for name, body, needle in (
                ("pattern-two-fields", "plan-step | \\bchunk\n", "a pattern line is"),
                ("pattern-four-fields", "plan-step | a | b | c\n", "a pattern line is"),
                ("pattern-empty-field", "plan-step |  | c\n", "a pattern line is"),
                ("pattern-bad-key", "Plan Step | a | c\n", "is not lower-case words"),
                ("pattern-regex-does-not-compile", "plan-step | ( | c\n", "does not compile"),
                ("pattern-regex-matches-empty", "plan-step | a* | c\n", "matches the empty string"),
                ("pattern-key-twice", "plan-step | a | c\nplan-step | b | c\n", "appears twice"),
                ("pattern-file-empty", "# only a comment\n", "holds no pattern")):
            _put(clean, WORKSTATE_FILE, body)
            cannot_run(name, needle, lambda: load_workstate_patterns(clean))
        os.remove(os.path.join(clean, WORKSTATE_FILE))
        cannot_run("missing-pattern-file-cannot-run", WORKSTATE_FILE + " is missing", lambda: run_tree(clean, io.StringIO()))
        import contextlib

        buf_main = io.StringIO()
        with contextlib.redirect_stdout(buf_main):
            rc_main = main(["--root", clean])
        arm("missing-pattern-file-exit-3", rc_main == 3 and buf_main.getvalue().startswith("check_public_surface: CANNOT RUN: "), "rc=%d %s" % (rc_main, buf_main.getvalue()))
        _put(clean, WORKSTATE_FILE, real_patterns)
        for name, body, needle in (
                ("ledger-line-shape", "many plan-step a.rs\n", "a ledger line is"),
                ("ledger-zero-count", "0 plan-step a.rs\n", "a ledger line is"),
                ("ledger-unknown-key", "1 plan-stair a.rs\n", "is not a key of"),
                ("ledger-listed-twice", "1 plan-step a.rs\n2 plan-step a.rs\n", "is listed twice")):
            _put(clean, WORKSTATE_LEDGER_FILE, body)
            cannot_run(name, needle, lambda: load_workstate_ledger(clean, set(ws_compiled)))
        os.remove(os.path.join(clean, WORKSTATE_LEDGER_FILE))
        _put(clean, ALLOW_FILE, "README.md | work-state | * | a whole-file waiver is refused for this class\n")
        cannot_run("work-state-allow-star-refused", "names the one finding", lambda: load_allow(clean))
        os.remove(os.path.join(clean, ALLOW_FILE))
        os.remove(os.path.join(clean, CLI_FILE))
        subprocess.run(["git", "add", "-A"], cwd=clean, capture_output=True, check=True)
        cannot_run("no-cli-fails-closed", CLI_FILE, lambda: run_tree(clean, io.StringIO()))
        regenerate_ledger(root, io.StringIO())
        buf3 = io.StringIO()
        run_tree(root, buf3)
        arm("regenerated-ledger-clears-dash-findings", not any(re.match(r"^\S+:\d+: shipped-text: .*dash", l) for l in buf3.getvalue().split("\n")), buf3.getvalue())
        scanned = [f for f in tracked_files(root) if not WORKSTATE_EXCLUDE_RE.search(f)]
        saved_jobs = os.environ.get(JOBS_ENV)
        try:
            os.environ[JOBS_ENV] = "1"
            serial, serial_mode = workstate_scan(root, scanned, ws_patterns)
            os.environ[JOBS_ENV] = "2"
            pooled, pooled_mode = workstate_scan(root, scanned, ws_patterns)
            os.environ[JOBS_ENV] = "lots"
            cannot_run("jobs-env-is-validated", JOBS_ENV, lambda: workstate_scan(root, scanned, ws_patterns))
        finally:
            if saved_jobs is None:
                os.environ.pop(JOBS_ENV, None)
            else:
                os.environ[JOBS_ENV] = saved_jobs
        arm("serial-scan-found-the-fixture", serial_mode == "one process" and sum(len(v) for v in serial.values()) >= len(WORKSTATE_CAUGHT), serial_mode)
        arm("pool-equals-serial", pooled == serial, "%s: %r" % (pooled_mode, pooled))
        regenerate_workstate_ledger(root, io.StringIO())
        regenerated = open(os.path.join(root, WORKSTATE_LEDGER_FILE), encoding="utf-8").read()
        buf4 = io.StringIO()
        run_tree(root, buf4)
        ws_after = [l for l in buf4.getvalue().split("\n") if ": work-state: " in l and not l.startswith(("note:", "remedy:"))]
        never_ledgered_rows = sum(1 for key, _l, _m in WORKSTATE_CAUGHT if key in WORKSTATE_NEVER_LEDGERED)
        arm("regenerated-work-state-ledger-leaves-the-user-facing-page-and-the-never-ledgered-key",
            len(ws_after) == never_ledgered_rows + 1 and any(l.startswith("docs/ws_page.md:3: ") for l in ws_after)
            and any("`approval-voice` wording" in l for l in ws_after), "\n".join(ws_after))
        arm("regenerated-work-state-ledger-never-writes-a-never-ledgered-key",
            not any(" %s " % key in regenerated for key in WORKSTATE_NEVER_LEDGERED), regenerated)
        arm("regenerated-work-state-ledger-rows",
            "\n2 plan-step crates/ws_ledger/src/at.rs\n" in regenerated and "\n2 plan-step crates/ws_ledger/src/above.rs\n" in regenerated
            and "\n1 plan-step crates/ws_ledger/src/below.rs\n" in regenerated
            and "\n%d plan-step crates/ws/src/caught.rs\n" % sum(1 for key, _l, _m in WORKSTATE_CAUGHT if key == "plan-step") in regenerated
            and "docs/" not in regenerated.split("#")[-1] and "ws_gone" not in regenerated, regenerated)
    out.write("check_public_surface --self-test: OK (%d arms: %d expected findings, the negative controls, the verb-tree oracle, the lexer, the fail-closed and ledger arms, "
              "and for work-state every key caught and their neighbours silent, the ledger at, above and below its count, the user-facing page nobody may ledger, "
              "for agent-file-ref the planted mentions, the files excluded by name (two beside the same line under another name, one at a nested path) and the internals page "
              "outside the rule, the shell header's class count against the class tuple, "
              "the malformed and the missing pattern file, the allow list before the count, and the pool against one process [%s])\n" % (arms, len(EXPECTED), pooled_mode))
    return 0


def main(argv):
    mode = "tree"
    root = None
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--self-test":
            mode = "self-test"
        elif a == "--regenerate-dash-ledger":
            mode = "regenerate"
        elif a == "--regenerate-workstate-ledger":
            mode = "regenerate-workstate"
        elif a == "--root":
            if i + 1 >= len(argv):
                sys.stderr.write("check_public_surface: --root needs a directory\n")
                return 2
            root = argv[i + 1]
            i += 1
        else:
            sys.stderr.write("check_public_surface: unknown argument %s\n" % a)
            return 2
        i += 1
    if root is None:
        root = os.getcwd()
    try:
        if mode == "self-test":
            return self_test()
        if mode == "regenerate":
            return regenerate_ledger(root)
        if mode == "regenerate-workstate":
            return regenerate_workstate_ledger(root)
        return run_tree(root)
    except CannotRun as exc:
        sys.stdout.write("check_public_surface: CANNOT RUN: %s\n" % exc)
        return 3


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
