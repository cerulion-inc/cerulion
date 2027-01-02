#!/usr/bin/env python3

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from concurrent.futures.process import BrokenProcessPool
from dataclasses import dataclass
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile
from tokenize import TokenError
from unittest.mock import patch

import check_no_prose_comments as prose
import check_public_surface as surface

ROOT = Path(__file__).resolve().parents[2]
REGISTRY = "lint/rules.json"
HOT_SCRIPT = "tools/scripts/check_hot_path_allocs.sh"
RUST = "rust_lint_suppressions"
KNOWN = "hot_path_known_allocs"
UNMATCHED = "hot_path_unmatched_allocs"
DASH = "public_surface_dash_ledger"
WORDS = "public_surface_workstate_ledger"
PROSE = "prose_comments"
RUST_SCOPE = ("crates/", "examples/", "benches/")
HOT_SCOPE = ("crates/cerulion_core/src/", "crates/cerulion_tf/src/")
VENDORED = "crates/rmw_cerulion/src/ffi/vendored_bindings.rs"


class CannotRun(Exception):
    pass


def git(root, *args, missing_ok=False):
    run = subprocess.run(["git", *args], cwd=root, capture_output=True)
    if missing_ok and run.returncode == 1 and not run.stderr:
        return None
    if run.returncode:
        raise CannotRun(
            f"git {' '.join(args)} exited {run.returncode}: "
            f"{run.stderr.decode(errors='replace').strip()}; fetch the base or repair the checkout"
        )
    return run.stdout


def resolve_base(root, explicit, env=None):
    env = os.environ if env is None else env

    def resolve(ref):
        result = git(root, "rev-parse", "--verify", "--quiet", "--end-of-options",
                     ref + "^{commit}", missing_ok=True)
        return result.decode().strip() if result is not None else None

    if explicit is not None:
        refs = [explicit]
    elif ref := env.get("GITHUB_BASE_REF"):
        refs = [f"origin/{ref}", ref]
    elif (env.get("GITHUB_EVENT_NAME") in ("pull_request", "pull_request_target")
          or re.fullmatch(r"refs/pull/[0-9]+/merge", env.get("GITHUB_REF", ""))) and resolve("HEAD^2"):
        refs = ["HEAD^1"]
    else:
        refs = ["origin/main"]
    for ref in refs:
        if sha := resolve(ref):
            return sha
    raise CannotRun(f"cannot resolve base {refs!r}; fetch it or pass --base-ref <commit>")


def files_from_git(root, rev=None, *, untracked=False):
    if rev is not None:
        args = ("ls-tree", "-r", "--name-only", "-z", rev)
    elif untracked:
        args = ("ls-files", "-z", "--others", "--exclude-standard")
    else:
        args = ("ls-files", "-z")
    return set(git(root, *args).decode("utf-8", "surrogateescape").split("\0")) - {""}


def blob(root, rev, path):
    return git(root, "show", f"{rev}:{path}")


def blobs(root, rev, paths):
    objects = {}
    if paths:
        for entry in git(root, "ls-tree", "-rz", rev).split(b"\0"):
            if not entry:
                continue
            metadata, name = entry.split(b"\t", 1)
            mode, kind, oid = metadata.split()
            path = os.fsdecode(name)
            if mode != b"120000" and kind == b"blob" and path in paths:
                objects[path] = oid
    batch = sorted(objects)
    if batch:
        requests = b"".join(objects[path] + b"\n" for path in batch)
        run = subprocess.run(["git", "cat-file", "--batch"], cwd=root,
                             input=requests, capture_output=True)
        if run.returncode:
            raise CannotRun(f"git cat-file at {rev} failed: {os.fsdecode(run.stderr).strip()}")
        data, cursor = run.stdout, 0
        for path in batch:
            header_end = data.find(b"\n", cursor)
            fields = data[cursor:header_end].split()
            if header_end == -1 or len(fields) != 3 or fields[1] != b"blob" or not fields[2].isdigit():
                raise CannotRun(f"{rev}:{path}: Git did not return a readable blob; fetch the base")
            end = header_end + 1 + int(fields[2])
            if data[end:end + 1] != b"\n":
                raise CannotRun(f"{rev}:{path}: truncated Git blob; fetch the base")
            yield path, data[header_end + 1:end]
            cursor = end + 1
        if cursor != len(data):
            raise CannotRun(f"git cat-file at {rev} returned unexpected trailing bytes")


@dataclass(frozen=True)
class Object:

    pairs: list


@dataclass(frozen=True)
class Rule:
    name: str
    baseline: str
    scope: tuple
    exclusions: tuple
    fix: str

    def covers(self, path):
        return path.startswith(self.scope) and path not in self.exclusions


def read_json(raw, label):
    try:
        return json.loads(raw, object_pairs_hook=Object)
    except (ValueError, UnicodeError) as exc:
        raise CannotRun(f"{label}: invalid JSON; repair the file: {exc}") from exc


def registry_object(value):
    if not isinstance(value, Object) or len(dict(value.pairs)) != len(value.pairs):
        raise CannotRun(f"{REGISTRY}: expected an object with unique keys; restore the rule registry")
    return dict(value.pairs)


def load_rules(root):
    data = registry_object(read_json((root / REGISTRY).read_bytes(), REGISTRY))
    scopes = {RUST: RUST_SCOPE, KNOWN: HOT_SCOPE, UNMATCHED: HOT_SCOPE,
              DASH: ("",), WORDS: ("",), PROSE: ("",)}
    if data.keys() != scopes.keys():
        raise CannotRun(f"{REGISTRY}: restore the required rules {', '.join(scopes)}")
    result = {}
    for name, scope in scopes.items():
        entry = registry_object(data[name])
        baseline = (f"tools/scripts/{name}.txt" if name in (DASH, WORDS)
                    else f"lint/baselines/{name}.json")
        exclusions = (VENDORED,) if name == RUST else prose.EXCLUDED if name == PROSE else ()
        if (entry.keys() != {"baseline", "scope", "generated_exclusions", "remediation"}
                or entry["baseline"] != baseline or entry["scope"] != list(scope)
                or entry["generated_exclusions"] != list(exclusions)
                or not isinstance(entry["remediation"], str) or not entry["remediation"].strip()):
            raise CannotRun(f"{REGISTRY}: {name}: restore the baseline, scope, exclusions and remediation")
        result[name] = Rule(name, baseline, scope, exclusions, entry["remediation"])
    return result


def rust_tokens(source):
    i, end = 0, len(source)
    while i < end:
        c = source[i]
        i += 1
        if c.isspace():
            continue
        if c == "/" and source.startswith("/", i):
            nl = source.find("\n", i)
            i = end if nl == -1 else nl + 1
            continue
        if c == "/" and source.startswith("*", i):
            i += 1
            depth = 1
            while depth and i < end:
                if source.startswith("/*", i):
                    depth += 1
                    i += 2
                elif source.startswith("*/", i):
                    depth -= 1
                    i += 2
                else:
                    i += 1
            continue
        start = i - 1
        if c in ("b", "c") and source.startswith(("r", '"', "'"), i):
            c = source[i]
            i += 1
        if c == "r":
            j = i
            while j < end and source[j] == "#":
                j += 1
            if source.startswith('"', j):
                stop = '"' + "#" * (j - i)
                close = source.find(stop, j + 1)
                i = end if close == -1 else close + len(stop)
                yield "<literal>"
                continue
            if j == i + 1 and j < end and (source[j].isalpha() or source[j] == "_"):
                start, i = j, j + 1
                c = source[j]
        if c == '"':
            while i < end:
                char = source[i]
                i += 1
                if char == "\\":
                    i += 1
                elif char == '"':
                    break
            yield "<literal>"
        elif c == "'":
            j = i
            if source.startswith("\\u{", j):
                close = source.find("}", j + 3)
                j = end if close == -1 else close + 1
            elif source.startswith("\\x", j):
                j += 4
            elif source.startswith("\\", j):
                j += 2
            else:
                j += 1
            if source.startswith("'", j):
                i = j + 1
                yield "<literal>"
            else:
                yield "'"
        elif c.isalnum() or c == "_":
            while i < end and (source[i].isalnum() or source[i] == "_"
                               or ("a" + source[i]).isidentifier()):
                i += 1
            yield source[start:i]
        else:
            yield c


def rust_suppressions(source, forbidden=None):
    tokens = list(rust_tokens(source))
    closing = {"[": "]", "(": ")", "{": "}"}
    ends, stack = {}, []
    for i, token in enumerate(tokens):
        if token in closing:
            stack.append(i)
        elif token in ("]", ")", "}"):
            if stack and closing[tokens[stack[-1]]] == token:
                ends[stack.pop()] = i
            else:
                stack.clear()

    count = 0

    def arguments(opening):
        first, end = opening + 1, ends[opening]
        j = first
        while j < end:
            if tokens[j] == ",":
                if j > first:
                    yield first
                first = j + 1
            j = ends.get(j, j) + 1
        if end > first:
            yield first

    for i, token in enumerate(tokens):
        if token != "#":
            continue
        bracket = i + (2 if tokens[i + 1:i + 2] == ["!"] else 1)
        if tokens[bracket:bracket + 1] == ["$"]:
            count += 1
            continue
        if bracket not in ends or tokens[bracket] != "[":
            continue
        metas = [bracket + 1]
        while metas:
            first = metas.pop()
            name = tokens[first]
            if name == "$":
                count += 1
                continue
            if tokens[first + 1:first + 2] != ["("] or first + 1 not in ends:
                continue
            args = arguments(first + 1)
            if name in ("allow", "expect"):
                for arg in args:
                    if tokens[arg:arg + 2] == ["reason", "="]:
                        continue
                    count += 1
                    if forbidden is not None and tokens[arg] == "warnings" and tokens[arg + 1] != ":":
                        forbidden.add(name)
            elif name == "cfg_attr":
                next(args, None)
                metas.extend(args)
    return count


BANNERS = {"KNOWN HOT-PATH ALLOCATIONS": KNOWN, "ANNOTATIONS ON UNMATCHED LINES": UNMATCHED}


def hot_counts(root, strict=True):
    run = subprocess.run(["bash", HOT_SCRIPT], cwd=root, text=True, capture_output=True)
    if run.returncode not in (0, 1) or (strict and run.returncode != 0):
        raise CannotRun(f"{HOT_SCRIPT}: repair the classifier inputs (exit {run.returncode}):\n"
                        f"{run.stdout}{run.stderr}")
    result = {name: Counter() for name in BANNERS.values()}
    for title, name in BANNERS.items():
        headings = list(re.finditer(rf"^{title} \(([0-9]+)\).*\n", run.stderr, re.M))
        if not headings:
            if title in run.stderr:
                raise CannotRun(f"{HOT_SCRIPT}: cannot read {title}; restore its report format")
            continue
        if len(headings) != 1:
            raise CannotRun(f"{HOT_SCRIPT}: repeated {title}; restore its report format")
        heading = headings[0]
        body = run.stderr[heading.end():].split("\n\n", 1)[0]
        for row in body.splitlines():
            match = re.fullmatch(r"    (.+?):[0-9]+:.*", row)
            if not match:
                raise CannotRun(f"{HOT_SCRIPT}: invalid {title} record: {row!r}")
            result[name][(match[1], "")] += 1
        if sum(result[name].values()) != int(heading[1]):
            raise CannotRun(f"{HOT_SCRIPT}: {title} report disagrees with its total")
    if not strict and run.returncode:
        print(run.stdout + run.stderr, file=sys.stderr)
    return result, run.returncode


def historical_hot(root, rev, files):
    with tempfile.TemporaryDirectory(prefix="debt-hot-", dir="/tmp") as temporary:
        target = Path(temporary)
        inputs = {path for path in files if path.startswith(HOT_SCOPE) and path.endswith(".rs")}
        for path, contents in blobs(root, rev, inputs | {HOT_SCRIPT}):
            dest = target / path
            dest.parent.mkdir(parents=True, exist_ok=True)
            dest.write_bytes(contents)
        return hot_counts(target)[0]


def rust_source(path):
    return path.endswith(".rs") and path.startswith(RUST_SCOPE) and path != VENDORED


def source_chunk(task):
    root, paths = task
    measured = []
    for path in paths:
        target = root / path
        if not target.is_file():
            continue
        symlink = target.is_symlink()
        if symlink and not rust_source(path):
            continue
        try:
            data = target.read_bytes()
            forbidden = set()
            rust = 0
            if rust_source(path):
                rust = rust_suppressions(data.decode("utf-8"), forbidden)
            count = 0 if symlink else len(prose.findings(path, data))
            if count or rust or forbidden:
                measured.append((path, rust, count, forbidden, None if symlink else sha256(data).digest()))
        except (OSError, UnicodeError, ValueError, SyntaxError, TokenError) as exc:
            raise CannotRun(f"{path}: cannot scan source: {exc}") from exc
    return measured


def scan_sources(root, paths):
    paths = sorted(path for path in paths if prose.kind(path) or rust_source(path))
    jobs = max(1, min(4, (os.cpu_count() or 2) // 2))
    if len(paths) < 128 or jobs == 1:
        return source_chunk((root, paths))
    chunks = [[] for _ in range(jobs * 4)]

    def size(path):
        try:
            return (root / path).stat().st_size
        except FileNotFoundError:
            return 0

    for i, path in enumerate(sorted(paths, key=size, reverse=True)):
        chunks[i % len(chunks)].append(path)
    try:
        with ProcessPoolExecutor(max_workers=jobs) as pool:
            return sorted(row for part in pool.map(source_chunk, ((root, chunk) for chunk in chunks)) for row in part)
    except (OSError, BrokenProcessPool):
        return source_chunk((root, paths))


def measure_public(root, tracked, with_public_surface):
    patterns = surface.load_workstate_patterns(str(root))
    result = {}
    public_exit = 0
    if with_public_surface:
        dash_counts, result[WORDS] = {}, {}
        public_exit = surface.run_tree(str(root), dash_counts=dash_counts, word_counts=result[WORDS])
        result[DASH] = {(path, ""): count for path, count in dash_counts.items()}
    else:
        allow = surface.load_allow(str(root))
        _, hits, _ = surface.workstate_live_hits(str(root), sorted(tracked), patterns, allow)
        result[WORDS] = {(path, key): len(lines)
                         for path, keys in hits.items() for key, lines in keys.items()}
        result[DASH] = {}
        for path in surface.shipped_files(tracked):
            if not (path.endswith((".rs", ".md")) or Path(path).name == "Cargo.toml"
                    or path.startswith(".github/workflows/")):
                continue
            source = surface.read_text(str(root), path)
            if source is not None and ("\u2013" in source or "\u2014" in source):
                if count := surface.dash_surface(path, source)[0]:
                    result[DASH][(path, "")] = count
    return result, {key for key, _, _ in patterns}, public_exit


def measure(root, tracked, with_public_surface):
    result, hot_exit = hot_counts(root, strict=False)
    failed = hot_exit != 0
    result[RUST], result[PROSE] = {}, {}
    fingerprints = {}
    untracked = files_from_git(root, untracked=True)
    for path, rust, count, forbidden, fingerprint in scan_sources(root, tracked | untracked):
        if rust:
            result[RUST][(path, "")] = rust
        if count:
            result[PROSE][(path, "")] = count
        if fingerprint is not None:
            fingerprints[path] = fingerprint
        for attribute in sorted(forbidden):
            print(f"{path}: {RUST}: replace {attribute}(warnings) with specifically named lints",
                  file=sys.stderr)
            failed = True
    try:
        public, keys, public_exit = measure_public(root, tracked, with_public_surface)
    except (surface.CannotRun, OSError, UnicodeError) as exc:
        print(f"check_debt_ratchet: public surface inconclusive: {exc}", file=sys.stderr)
        return result, set(), fingerprints, failed, True
    result.update(public)
    return result, keys, fingerprints, failed or public_exit == 1, False


def read_rows(rule, raw, label, keys):
    if rule.name not in (DASH, WORDS):
        data = read_json(raw, label)
        if not isinstance(data, Object):
            raise CannotRun(f"{label}: {rule.name}: use a JSON object of paths and counts")
        if rule.name == PROSE and [path for path, _ in data.pairs] != sorted(path for path, _ in data.pairs):
            raise CannotRun(f"{label}: sort the prose ledger by path")
        return [((path, ""), count) for path, count in data.pairs]
    rows = []
    for number, line in enumerate(raw.decode("utf-8").splitlines(), 1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        parts = line.split(maxsplit=2 if rule.name == WORDS else 1)
        if len(parts) != (3 if rule.name == WORDS else 2):
            raise CannotRun(f"{label}:{number}: {rule.name}: restore the ledger row format")
        count, path = parts[0], parts[-1].rstrip()
        key = parts[1] if rule.name == WORDS else ""
        if key and key not in keys:
            raise CannotRun(f"{label}:{number}: {rule.name}: unknown ledger key {key!r}; repair the row")
        try:
            if re.fullmatch(r"-?[0-9]+", count):
                if rule.name == WORDS and count.startswith("0") and count != "0":
                    raise ValueError("leading zero")
                count = int(count)
        except ValueError as exc:
            raise CannotRun(f"{label}:{number}: {rule.name}: invalid count; repair the row") from exc
        rows.append(((path, key), count))
    return rows


def finding(rule, item, base, baseline, actual, detail):
    path, key = item
    suffix = f" ({key})" if key else ""
    print(f"{path}{suffix}: {rule.name}: base={base}, baseline={baseline}, actual={actual}: "
          f"{detail} ({rule.baseline}). {rule.fix}", file=sys.stderr)


def validate(rule, rows, tracked, base, working, actual, origin):
    seen = set()
    ok = True
    for item, count in rows:
        path, _ = item
        if (item in seen or type(count) is not int or count <= 0 or path not in tracked
                or not rule.covers(path)):
            finding(rule, item, base.get(item, 0) if base is not None else count,
                    count if working is None else working.get(item, 0), actual.get(item, 0),
                    f"invalid {origin} row ({count!r}): use one positive integer per tracked path/key")
            ok = False
        seen.add(item)
    return ok


def source_ceiling(root, rev, paths, name, actual, fingerprints):
    counts = {}
    for file, data in blobs(root, rev, paths):
        item = (file, "")
        if file in fingerprints and sha256(data).digest() == fingerprints[file]:
            counts[item] = actual.get(item, 0)
        elif name == RUST:
            counts[item] = rust_suppressions(data.decode("utf-8"))
        else:
            counts[item] = len(prose.findings(file, data))
    return counts


def extend_prose_ceiling(root, rev, tracked, ceiling, working, actual, fingerprints):
    paths = {file for (file, key), count in working.items() if count > ceiling.get((file, key), 0)
             and file in tracked and prose.kind(file) in {"rust", "yaml"}}
    script = "tools/scripts/check_no_prose_comments.py"
    marker = rb"(?m)^SCOPE_VERSION = (?:[2-9]|[1-9][0-9]+)$"
    if not paths or script in tracked and re.search(marker, blob(root, rev, script)):
        return
    counts = source_ceiling(root, rev, paths, PROSE, actual, fingerprints)
    legacy_paths = {file for file in paths if prose.kind(file, legacy=True)}
    for item, count in counts.items():
        if item[0] not in legacy_paths:
            ceiling[item] = count
    for file, data in blobs(root, rev, legacy_paths):
        item = (file, "")
        increase = counts[item] - len(prose.findings(file, data, legacy=True))
        ceiling[item] = ceiling.get(item, 0) + max(0, increase)


def report_prose_lines(root, path):
    for line, remedy in prose.findings(path, (root / path).read_bytes())[:10]:
        print(f"{path}:{line}: {remedy}", file=sys.stderr)


def check(root, ref, ratchet_down, with_public_surface=False):
    rules = load_rules(root)
    base = resolve_base(root, ref)
    tracked = {path for path in files_from_git(root) if (root / path).is_file()}
    base_files = files_from_git(root, base)
    head = git(root, "rev-parse", "--verify", "HEAD").decode().strip()
    head_files = base_files if head == base else files_from_git(root, head)
    actuals, keys, fingerprints, failed, inconclusive = measure(root, tracked, with_public_surface)
    prior_hot = None
    pending = {}
    for name, rule in rules.items():
        if name not in actuals:
            continue
        actual = actuals[name]
        path = rule.baseline
        rows = read_rows(rule, (root / path).read_bytes(), path, keys)
        working = dict(rows)
        if path in base_files:
            base_rows = read_rows(rule, blob(root, base, path), f"{base}:{path}", keys)
            ceiling = dict(base_rows)
            if not validate(rule, base_rows, base_files, None, working, actual, "base"):
                failed = True
                continue
            if name == PROSE:
                extend_prose_ceiling(root, base, base_files, ceiling, working, actual, fingerprints)
        elif name in (RUST, PROSE):
            paths = {file for file, _ in working.keys() | actual.keys()
                     if file in base_files and rule.covers(file)
                     and (file.endswith(".rs") if name == RUST else prose.kind(file))}
            ceiling = source_ceiling(root, base, paths, name, actual, fingerprints)
        elif name in (KNOWN, UNMATCHED):
            if prior_hot is None:
                prior_hot = historical_hot(root, base, base_files)
            ceiling = prior_hot[name]
        else:
            raise CannotRun(f"{path}: {name}: missing from base {base}; fetch a base with the ledger")
        can_write = ratchet_down and name not in (DASH, WORDS)
        valid_paths = tracked | (base_files | head_files) if can_write else tracked
        if not validate(rule, rows, valid_paths, ceiling, None, actual, "working"):
            failed = True
            continue
        head_ceiling = None
        if head != base and path in head_files:
            head_rows = read_rows(rule, blob(root, head, path), f"HEAD:{path}", keys)
            if not validate(rule, head_rows, head_files, None, working, actual, "HEAD"):
                failed = True
                continue
            head_ceiling = dict(head_rows)
            if name == PROSE:
                extend_prose_ceiling(root, head, head_files, head_ceiling, working, actual, fingerprints)
        for item in sorted(working.keys() | actual.keys()):
            limit, saved, count = ceiling.get(item, 0), working.get(item, 0), actual.get(item, 0)
            if saved > limit or (head_ceiling is not None and saved > head_ceiling.get(item, 0)):
                detail = "ledger count increased"
                if head_ceiling is not None:
                    detail += f"; HEAD={head_ceiling.get(item, 0)}"
            elif count > saved or (count != saved and not can_write):
                detail = "measured count differs from ledger"
            else:
                continue
            finding(rule, item, limit, saved, count, detail)
            if name == PROSE and count:
                report_prose_lines(root, item[0])
            failed = True
        if can_write and working != actual:
            pending[path] = {file: count for (file, _), count in sorted(actual.items())}

    if failed:
        return 1
    if inconclusive:
        return 2
    for path, rows in pending.items():
        (root / path).write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
        print(f"{path}: lowered to {sum(rows.values())} finding(s)")
    print(f"check_debt_ratchet: {len(rules)} rules match their ledgers and Git ceilings ({base})")
    return 0


def self_test(*, only_prose=False):
    source = r"""
        #[allow(dead_code)]
        #![expect(unused)]
        #[cfg_attr(all(), allow(dead_code, reason = "comma, bracket )"))]
        # [ cfg_attr (
            test , expect ( unused )
        ) ]
        # ! [cfg_attr(any(unix, target_os = "x"), doc = r#"[)]"#,
                      cfg_attr(test, allow(a), cfg_attr(all(), expect(b))), allow(c))]
        // #[allow(dead_code)]
        /* /* #[allow(x)] */ */
        let _ = "#[allow(x)] \" #[allow(y)]";
        let _ = b"#[allow(x)]";
        let _ = c"#[allow(x)]";
        let _ = r"#[allow(x)]";
        let _ = r##"#[allow(x)]"##;
        let _ = br#"#[allow(x)]"#;
        let _ = cr#"#[allow(x)]"#;
        let _ = '\'';
        let _ = '\u{005b}';
        let _ = b']';
        fn sample<'a>() { 'label: loop { break 'label; } }
        #[cfg_attr(test, doc = "allow(x)", other({ ["allow(x)"] }))]
        # /* outer /* inner */ */ [r#allow(nonstandard_style)]
    """
    if rust_suppressions(source) != 8:
        raise AssertionError(f"Rust lexer: expected 8 suppressions, got {rust_suppressions(source)}")
    for attribute, count in (
        ('#[allow(missing_docs, reason = "ok")]', 1),
        ('#[allow(missing_docs, dead_code, reason = "ok")]', 2),
        ('#![expect(clippy::one, clippy::two, reason = "one, two",)]', 2),
        ('#[cfg_attr(test, expect(unused, missing_docs), $m)]', 3),
    ):
        if rust_suppressions(attribute) != count:
            raise AssertionError(f"{attribute}: expected {count} suppressions")

    isolated = {"GIT_CONFIG_GLOBAL": os.devnull, "GIT_CONFIG_NOSYSTEM": "1"}
    with patch.dict(os.environ, isolated), tempfile.TemporaryDirectory(prefix="debt-git-", dir="/tmp") as directory:
        for name in ("GIT_INDEX_FILE", "GIT_DIR", "GIT_WORK_TREE"):
            os.environ.pop(name, None)
        root = Path(directory)
        script = "tools/scripts/check_debt_ratchet.py"
        word_file = "fixture.txt"
        rust_file = "crates/sample.rs"
        remove_file = "crates/remove.rs"
        dash_file = "docs/internals/sample.md"
        hot_file = "crates/cerulion_core/src/graph/sample.rs"
        rust_ledger = f"lint/baselines/{RUST}.json"
        hot_ledger = f"lint/baselines/{KNOWN}.json"
        prose_file = "sample.sh"
        prose_link = "sample-link.sh"
        prose_ledger = prose.BASELINE
        comment = "# fixture prose\n"
        unmatched_ledger = f"lint/baselines/{UNMATCHED}.json"
        dash_ledger = f"tools/scripts/{DASH}.txt"
        words_ledger = f"tools/scripts/{WORDS}.txt"
        dash = chr(0x2014)
        suppression = "#[allow(missing_docs)]\nfn sample() {}\n"
        allocation = "fn sample() { let v = Vec::new(); } // hot-path-alloc-known: sample\n"
        unmatched = "fn hot(&mut self) {\n    // hot-path-alloc-ok: fixture\n    self.buf.push(8);\n}\n"

        def put(path, content):
            target = root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text(content, encoding="utf-8")

        def save():
            git(root, "add", ".")
            git(root, "-c", "user.name=Fixture", "-c", "user.email=fixture@example.invalid",
                "commit", "-qm", "Fixture")

        def expect(code, case, *args, base="base", mentions=()):
            run = subprocess.run([sys.executable, "-B", script, "--base-ref", base, *args],
                                 cwd=root, capture_output=True, text=True)
            combined = run.stdout + run.stderr
            if code != run.returncode or not all(term in combined for term in mentions):
                raise AssertionError(f"{case}: expected exit {code}, got {run.returncode}\n{combined}")
            print(f"check_debt_ratchet fixture: {case}: exit {code}")

        def reset():
            git(root, "reset", "--hard", "clean")
            git(root, "clean", "-fd")

        git(root, "init", "-q")
        template = {script, REGISTRY, HOT_SCRIPT, "tools/scripts/check_public_surface.py",
                    "tools/scripts/check_no_prose_comments.py", "tools/scripts/source_lexers.py",
                    "tools/scripts/leak_scan.py"}
        put(".gitignore", "/tools/scripts/leak_scan.py\n")
        for path in sorted(template):
            target = root / path
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / path, target)
        wording = "draft-" + "label"
        put(surface.WORKSTATE_FILE, f"fixture-key | {wording} | describe the result\n")
        put(word_file, wording + "\n")
        put(dash_file, f"Sentence {dash} next.\n")
        put(rust_file, suppression * 2)
        put(prose_file, comment)
        (root / prose_link).symlink_to(comment.rstrip())
        put(remove_file, suppression)
        for scope in ("cerulion_core/src/transport", "cerulion_core/src/graph",
                      "cerulion_core/src/graph/node_plugin_abi", "cerulion_core/src/graph/node_host_abi",
                      "cerulion_tf/src"):
            put(f"crates/{scope}/sample.rs", "")
        put("crates/cerulion_core/src/scheduler/mod.rs", "#[cfg(test)]\nmod wake;\n")
        put(hot_file, allocation + unmatched)
        put(dash_ledger, f"1 {dash_file}\n")
        put(words_ledger, f"1 fixture-key {word_file}\n")
        entity = "Oak Meadow Inc.\n"
        put(surface.ENTITY_FILE, entity)
        put(surface.PHRASES_FILE, "an unrelated" + " fixture phrase\n")
        put("LICENSE", entity)
        put(surface.CLI_FILE, "#[derive(Subcommand)]\npub enum Commands {\n    Sample,\n}\n")
        save()
        git(root, "tag", "bootstrap")
        put(rust_ledger, json.dumps({rust_file: 2, remove_file: 1}))
        hot_prose_count = len(prose.findings(HOT_SCRIPT, (root / HOT_SCRIPT).read_bytes()))
        put(prose_ledger, json.dumps({prose_file: 1, HOT_SCRIPT: hot_prose_count}, sort_keys=True))
        put(hot_ledger, json.dumps({hot_file: 1}))
        put(unmatched_ledger, json.dumps({hot_file: 1}))
        save()
        git(root, "tag", "clean")
        git(root, "tag", "base")
        expect(0, "clean")
        expect(0, "clean bootstrap", base="bootstrap")
        if not only_prose:
            public = "--with-public-surface"
            expect(0, "public surface counts match", public, mentions=("check_public_surface: OK",))
            put(dash_file, f"Sentence {dash} next {dash} end.\n")
            expect(1, "public surface failure", public, mentions=("check_public_surface: FAIL", DASH))
            reset()
            put(surface.ENTITY_FILE, "")
            expect(2, "public surface cannot run", public, mentions=(surface.ENTITY_FILE, "inconclusive"))
            put("extra.sh", comment)
            expect(1, "prose failure takes precedence", public,
                   mentions=(surface.ENTITY_FILE, "inconclusive", "extra.sh:1: remove the prose comment"))
            put(rust_file, suppression * 3)
            put(hot_file, allocation * 2 + unmatched * 2)
            expect(1, "other rules still report findings", public,
                   mentions=(RUST, KNOWN, UNMATCHED, "extra.sh:1: remove the prose comment"))
            reset()
        (root / prose_link).unlink()
        put(prose_link, comment)
        put(prose_ledger, json.dumps({prose_file: 1, prose_link: 1, HOT_SCRIPT: hot_prose_count}, sort_keys=True))
        expect(1, "symlink target cannot establish a prose ceiling", base="bootstrap",
               mentions=(prose_link, "base=0"))
        reset()

        yaml_file = "examples/foo/graph.yaml"
        scan_script = "tools/scripts/check_no_prose_comments.py"
        scanner = (root / scan_script).read_text(encoding="utf-8")
        old_rows = (root / prose_ledger).read_text(encoding="utf-8")
        put(scan_script, scanner.replace(f"SCOPE_VERSION = {prose.SCOPE_VERSION}\n", ""))
        put(yaml_file, comment + "nodes: []\n")
        save()
        git(root, "tag", "before-yaml")
        put(scan_script, scanner)
        rows = {**json.loads(old_rows), yaml_file: 1}
        put(prose_ledger, json.dumps(rows, sort_keys=True))
        expect(0, "existing YAML at expanded scope", base="before-yaml")
        git(root, "add", ".")
        expect(0, "existing YAML staged at expanded scope", base="before-yaml")
        put(yaml_file, comment * 2 + "nodes: []\n")
        put(prose_ledger, json.dumps({**rows, yaml_file: 2}, sort_keys=True))
        expect(1, "YAML increase at expanded scope", base="before-yaml", mentions=(yaml_file, "base=1"))
        put(yaml_file, comment + "nodes: []\n")
        put(prose_ledger, json.dumps(rows, sort_keys=True))
        save()
        git(root, "tag", "after-yaml")
        put(yaml_file, comment * 2 + "nodes: []\n")
        put(prose_ledger, json.dumps({**rows, yaml_file: 2}, sort_keys=True))
        expect(1, "YAML increase after expansion", base="after-yaml", mentions=(yaml_file, "base=1"))
        reset()

        bumps = [
            (prose_file, comment * 2, prose_ledger, json.dumps({prose_file: 2, HOT_SCRIPT: hot_prose_count}, sort_keys=True), PROSE),
            (rust_file, suppression * 3, rust_ledger, json.dumps({rust_file: 3, remove_file: 1}), RUST),
            (hot_file, allocation * 2 + unmatched, hot_ledger, json.dumps({hot_file: 2}), KNOWN),
            (hot_file, allocation + unmatched * 2, unmatched_ledger,
             json.dumps({hot_file: 2}), UNMATCHED),
            (dash_file, f"Sentence {dash} next {dash} end.\n", dash_ledger, f"2 {dash_file}\n", DASH),
            (word_file, (wording + "\n") * 2, words_ledger, f"2 fixture-key {word_file}\n", WORDS),
        ]
        for file, content, ledger, rows, name in bumps:
            put(file, content)
            put(ledger, rows)
            if name in (RUST, KNOWN, UNMATCHED, PROSE):
                expect(1, f"{name} bootstrap increase", base="bootstrap", mentions=(name, file))
            save()
            expect(1, f"{name} coordinated increase", mentions=(name, file, "ledger count increased"))
            if name in (RUST, KNOWN, UNMATCHED, PROSE):
                expect(1, f"{name} committed bootstrap increase", base="bootstrap", mentions=(name, file))
            reset()
            if name == PROSE:
                put(prose_file, "")
                expect(1, "stale prose count", mentions=(PROSE, prose_file, "actual=0"))
                reset()
                put("new.sh", comment)
                expect(1, "untracked prose", mentions=(PROSE, "new.sh:1: remove the prose comment", "base=0"))
                reset()
                if only_prose:
                    return 0

        put(rust_file, suppression)
        put(rust_ledger, json.dumps({rust_file: 1, remove_file: 1}))
        save()
        put(rust_file, suppression * 2)
        put(rust_ledger, json.dumps({rust_file: 2, remove_file: 1}))
        expect(1, "working increase above HEAD", base="bootstrap", mentions=(RUST, "HEAD=1"))
        reset()

        put(rust_file, suppression + suppression.replace("missing_docs", 'missing_docs, reason = "ok"'))
        expect(0, "reason is not a lint")
        put(rust_file, suppression + suppression.replace("missing_docs", "missing_docs, dead_code"))
        expect(1, "second lint in existing suppression", mentions=(RUST, rust_file, "actual=3"))
        for splice in ("#[$b]", "#[$b(dead_code)]", "#![$b]", "#$b", "#!$b", "# /* comment */ $b"):
            put(rust_file, suppression * 2 + f"macro_rules! m {{ ($b:tt) => {{ {splice} fn f() {{}} }}; }}")
            expect(1, f"macro attribute splice {splice}", mentions=(RUST, rust_file, "actual=3"))
        for attribute, syntax in (("allow", "#[allow(warnings)]"),
                                  ("expect", "#![cfg_attr(test, expect(warnings, reason = \"fixture\"))]")):
            put(rust_file, suppression + syntax + "\n")
            expect(1, f"blanket {attribute} at the existing ceiling",
                   mentions=(rust_file, f"replace {attribute}(warnings) with specifically named lints"))
        reset()

        new_file = "crates/new.rs"
        put(new_file, "#[allow(dead_code)]\nfn new() {}\n")
        expect(1, "untracked Rust suppression", mentions=(RUST, new_file, "actual=1"))
        gitignore = root / ".gitignore"
        ignore_rules = gitignore.read_text(encoding="utf-8")
        put(".gitignore", ignore_rules + new_file + "\n")
        expect(0, "ignored Rust file")
        put(".gitignore", ignore_rules)
        git(root, "add", new_file)
        put(rust_ledger, json.dumps({rust_file: 2, remove_file: 1, new_file: 1}))
        expect(1, "new baseline path", mentions=(RUST, new_file, "base=0"))
        reset()
        for label, value in (("zero", 0), ("negative", -1), ("non-integer", True),
                             ("stale", 1)):
            put(rust_ledger, json.dumps({rust_file: value, remove_file: 1}))
            expect(1, label, mentions=(RUST, rust_file, "actual=2"))
        put(rust_ledger, json.dumps({rust_file: 2, remove_file: 1, "crates/missing.rs": 1}))
        expect(1, "nonexistent path", mentions=(RUST, "crates/missing.rs"))
        put(rust_ledger, f'{{"{rust_file}": 2, "{rust_file}": 2, "{remove_file}": 1}}')
        expect(1, "duplicate row", mentions=(RUST, rust_file))
        put(rust_ledger, "[")
        expect(2, "unreadable JSON", mentions=(rust_ledger,))
        reset()
        for invalid in (f"0 {dash_file}\n", f"1 {dash_file}\n1 {dash_file}\n", "1 missing.md\n"):
            put(dash_ledger, invalid)
            expect(1, "invalid dash row", mentions=(DASH,))
        put(dash_ledger, "unparseable\n")
        expect(2, "unreadable ledger", mentions=(DASH,))
        reset()

        put(dash_file, "Sentence.\n")
        expect(1, "stale dash ledger", mentions=(DASH, dash_file, "baseline=1, actual=0"))
        expect(1, "ratchet down requires a matching dash ledger", "--ratchet-down", mentions=(DASH,))
        reset()

        put(rust_file, suppression)
        put(remove_file, "")
        expect(1, "stale baseline", mentions=(RUST, "baseline=1, actual=0"))
        expect(0, "ratchet down", "--ratchet-down")
        if json.loads((root / rust_ledger).read_text(encoding="utf-8")) != {rust_file: 1}:
            raise AssertionError("ratchet down must lower the count and remove the zero row")
        expect(0, "lowered baseline")
        put(rust_file, suppression * 2)
        expect(1, "ratchet down refuses to raise", "--ratchet-down", mentions=(RUST,))
        if json.loads((root / rust_ledger).read_text(encoding="utf-8")) != {rust_file: 1}:
            raise AssertionError("ratchet down rewrote the ledger on failure")
        expect(2, "missing base", base="invalid-base", mentions=("--base-ref",))
        put(REGISTRY, "[")
        expect(2, "corrupt registry", mentions=(REGISTRY,))
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description='Check measured lint debt against the working ledger and Git base')
    parser.add_argument("--base-ref", help="Git commit that limits the working ledger")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--ratchet-down", action="store_true", help="lower JSON counts to measured counts")
    mode.add_argument("--self-test", action="store_true", help="run isolated Git and lexer fixtures")
    mode.add_argument("--with-public-surface", action="store_true", help="reuse the public surface measurements")
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return self_test() if args.self_test else check(ROOT, args.base_ref, args.ratchet_down, args.with_public_surface)
    except (CannotRun, surface.CannotRun, OSError, ValueError, SyntaxError) as exc:
        print(f"check_debt_ratchet: cannot run: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
