#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only

import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

from source_lexers import ShellLexer, shell_comments


ROOT = Path(__file__).resolve().parents[2]
YAML_TO_JSON = r"""
class GitHubScalarScanner < Psych::ScalarScanner
  def tokenize(value)
    return value if /\A(?:yes|no|on|off|y|n)\z/i.match?(value)
    super
  end
end

class WorkflowPolicyError < StandardError; end

# Only actual environment maps get case-sensitive keys. A job can be named env.
KEY_SCOPES = {
  workflow: { 'jobs' => :jobs, 'env' => :env },
  job: { 'steps' => :steps, 'env' => :env },
  action: { 'runs' => :runs },
  runs: { 'steps' => :steps },
  step: { 'env' => :env },
}

def check_keys(node, scope)
  if node.is_a?(Psych::Nodes::Alias)
    raise WorkflowPolicyError, "YAML aliases are not allowed on line #{node.start_line + 1}"
  elsif node.is_a?(Psych::Nodes::Mapping)
    seen = {}
    node.children.each_slice(2) do |key, value|
      check_keys(key, nil) if key.is_a?(Psych::Nodes::Alias)
      raise "expected a scalar key on line #{key.start_line + 1}" unless key.is_a?(Psych::Nodes::Scalar)
      if key.value == '<<'
        raise WorkflowPolicyError, "YAML merge keys are not allowed on line #{key.start_line + 1}"
      end
      name = scope == :env ? key.value : key.value.downcase
      if seen.key?(name)
        message = "duplicate key #{key.value.inspect} on line #{key.start_line + 1}"
        raise WorkflowPolicyError, message if seen[name] != key.value
        raise message
      end
      seen[name] = key.value
      child_scope = scope == :jobs ? :job : KEY_SCOPES.dig(scope, name)
      check_keys(value, child_scope)
    end
  elsif node.is_a?(Psych::Nodes::Sequence)
    node.children.each { |child| check_keys(child, scope == :steps ? :step : nil) }
  end
end

result = ARGV.map do |file|
  begin
    stream = Psych.parse_stream(File.read(file), filename: file)
    raise 'expected one YAML document' unless stream.children.length == 1
    scope = file.start_with?('.github/workflows/') ? :workflow : :action
    check_keys(stream.children[0].root, scope)
    loader = Psych::ClassLoader::Restricted.new([], [])
    scanner = GitHubScalarScanner.new(loader)
    value = Psych::Visitors::ToRuby.new(scanner, loader).accept(stream.children[0])
    raise 'expected a YAML mapping' unless value.is_a?(Hash)
    value
  rescue WorkflowPolicyError => error
    warn "workflow policy: #{file}: #{error.message}"
    exit 1
  rescue StandardError => error
    abort "#{file}: #{error.message}"
  end
end
puts JSON.generate(result)
"""
PIN = re.compile(r"[0-9a-f]{40}")
EXPRESSION = re.compile(r"\$\{\{((?:'(?:[^']|'')*'|[^'])*?)\}\}", re.DOTALL)
TOKEN = re.compile(r"'(?:[^']|'')*'|[A-Za-z_][A-Za-z0-9_-]*|&&|\|\||==|!=|[^\s]")
UNTRUSTED = tuple(tuple(path.split(".")) for path in (
    "github.event.issue.title", "github.event.issue.body",
    "github.event.pull_request.title", "github.event.pull_request.body",
    "github.event.pull_request.head.ref", "github.event.pull_request.head.label",
    "github.event.comment.body", "github.event.review.body",
    "github.event.review_comment.body", "github.event.head_commit.message",
    "github.event.commits", "github.event.discussion.title", "github.event.discussion.body",
    "github.event.workflow_run.head_branch", "github.event.workflow_run.head_commit",
    "github.event.head_commit.author", "github.event.pull_request.head.repo.default_branch",
    "github.event.pages", "github.event.inputs",
    "github.head_ref",
))
CHANGES_RESULT = re.compile(r"needs\s*\.\s*changes\s*\.\s*result", re.IGNORECASE)
NEED_RESULT = re.compile(r"needs(?:\s*\.\s*([A-Za-z_][\w-]*)|\s*\[\s*'([A-Za-z_][\w-]*)'\s*\])"
                         r"(?:\s*\.\s*result|\s*\[\s*'result'\s*\])", re.IGNORECASE)
ALWAYS = re.compile(r"\balways\s*\(\s*\)", re.IGNORECASE)
STATUS_CALLS = {"always", "cancelled", "failure", "success"}
CHANGES_GATE = re.compile(r"needs \. changes \. (?:result == 'success'|outputs \. [a-z_][a-z0-9_-]* == 'true')")
GUARD_ECHO_TEXT = re.compile(r"[&|;`<>\\]|\$\(")
BALANCED_ECHO_QUOTES = re.compile(r'''(?:[^'"\n]|'[^'\n]*'|"[^"\n]*")*''')
ROUTING_LANE = re.compile(r"^([ \t]*)lane_routing\(\)[ \t]*\{[ \t]*\n(.*?)^\1\}", re.M | re.S)
ROUTING_SELFTESTS = ("check_doc_oracle.py", "check_no_prose_comments.py")
MISSING = object()


def ci_get(mapping, key, default=None):
    if isinstance(mapping, dict):
        for name, value in mapping.items():
            if name.lower() == key:
                return value
    return default


def expression(value):
    value = value.strip()
    return value[3:-2].strip() if value.startswith("${{") and value.endswith("}}") else value


def forbidden_references(script):
    for match in EXPRESSION.finditer(script):
        tokens = TOKEN.findall(match[1].lower())
        for index, token in enumerate(tokens):
            if token != "github" or (index and tokens[index - 1] == "."):
                continue
            fields = [token]
            cursor = index + 1
            while cursor + 1 < len(tokens):
                if tokens[cursor] == ".":
                    fields.append(tokens[cursor + 1])
                    cursor += 2
                elif (cursor + 2 < len(tokens) and tokens[cursor] == "[" and
                      tokens[cursor + 1].startswith("'") and tokens[cursor + 2] == "]"):
                    fields.append(tokens[cursor + 1][1:-1])
                    cursor += 3
                else:
                    break
            fields = tuple(fields)
            for path in UNTRUSTED:
                if fields[:len(path)] == path:
                    yield ".".join(path)
                elif len(fields) < len(path) and fields == path[:len(fields)]:
                    yield ".".join(fields)


def default_shell(scope, fallback=MISSING):
    return ci_get(ci_get(ci_get(scope, "defaults"), "run"), "shell", fallback)


def top_level_conjuncts(tokens):
    groups = []
    parts = []
    start = 0
    outer_end = None
    for index, token in enumerate(tokens):
        if token in ("(", "["):
            groups.append(")" if token == "(" else "]")
        elif token in (")", "]"):
            if not groups or groups.pop() != token:
                return []
            if not groups and outer_end is None:
                outer_end = index
        elif not groups:
            if token == "||":
                return []
            if token == "&&":
                parts.append(tokens[start:index])
                start = index + 1
    if groups or not tokens:
        return []
    if tokens[0] == "(" and outer_end == len(tokens) - 1:
        return top_level_conjuncts(tokens[1:-1])
    return parts + [tokens[start:]]


def has_changes_guard(job, workflow):
    if ci_get(job, "continue-on-error", False) is not False:
        return False
    for step, script in result_check_steps(job, workflow):
        script = re.sub(r"\A[ \t\n]*(?:set -euo pipefail[ \t]*;?[ \t]*\n)?", "", script)
        sources = [r'\$\{\{\s*(?i:' + CHANGES_RESULT.pattern + r')\s*\}\}']
        env = ci_get(step, "env")
        if isinstance(env, dict):
            for key, value in env.items():
                if (isinstance(key, str) and re.fullmatch(r"[A-Z_][A-Z0-9_]*", key)
                        and isinstance(value, str) and EXPRESSION.fullmatch(value.strip())
                        and CHANGES_RESULT.fullmatch(expression(value))):
                    sources.append(r"\$" + key)
        for source in sources:
            if re.fullmatch(r'test "' + source + r'" = success', script.rstrip()):
                return True
            match = re.match(r'if \[ "' + source + r'" != (?:success|\'success\') \]; then\n'
                             r'(?:[ \t]+echo ([^\n]*)\n)?[ \t]+exit 1\nfi(?:[ \t]+#[^\n]*)?[ \t]*(?:\n|\Z)',
                             script)
            if match is None:
                continue
            if match[1] is None:
                return True
            echo = match[1].rstrip().removesuffix(">&2")
            if not GUARD_ECHO_TEXT.search(echo) and BALANCED_ECHO_QUOTES.fullmatch(echo):
                return True
    return False


def result_check_steps(job, workflow):
    shell_default = default_shell(job, default_shell(workflow))
    for step in ci_get(job, "steps", []):
        if ci_get(step, "continue-on-error", False) is not False:
            continue
        script = ci_get(step, "run")
        shell = ci_get(step, "shell", shell_default)
        if not isinstance(script, str) or shell not in (MISSING, "bash", "sh"):
            continue
        condition = ci_get(step, "if", MISSING)
        if condition is not MISSING and (
            not isinstance(condition, str) or not ALWAYS.fullmatch(expression(condition))
        ):
            continue
        yield step, script


def result_dependency(match):
    if match is not None and (ref := NEED_RESULT.fullmatch(match[1].strip())):
        return (ref[1] or ref[2]).lower()


def property_paths(tokens, root):
    for i, token in enumerate(tokens):
        if token != root or (i and tokens[i - 1] == "."):
            continue
        path, j = [root], i + 1
        while j + 1 < len(tokens):
            if tokens[j] == ".":
                path.append(tokens[j + 1])
                j += 2
            elif (j + 2 < len(tokens) and tokens[j] == "[" and tokens[j + 2] == "]"
                  and tokens[j + 1].startswith("'")):
                path.append(tokens[j + 1][1:-1])
                j += 3
            else:
                break
        yield path


SHELL_NAME = r"[A-Za-z_][A-Za-z_0-9]*"
SHELL_VAR = re.compile(rf"\$(?:({SHELL_NAME})|\{{({SHELL_NAME})(?=[}}:#%+?/=-]))")
SHELL_QUOTED = re.compile(r"""\\.|"(?:\\.|[^"\\])*"|\$'(?:\\.|[^'\\])*'|'[^']*'""", re.DOTALL)
SHELL_PREFIX = re.compile(r"^(?:(?:if|then|elif|else|do|while|until|!|\{)\s+)+")
SHELL_TEST = re.compile(r"^(?:\[\[?|test)\s+")
SHELL_FOR = re.compile(rf"^for\s+({SHELL_NAME})\s+in\s+(.*)")
SHELL_NONZERO_EXIT = re.compile(r"^exit\s+[1-9][0-9]*$")
SHELL_ASSIGN = re.compile(rf"^({SHELL_NAME})=")
SHELL_COND_HEAD = re.compile(r"^(?:if|elif|while|until)\s+")
SHELL_SEP = re.compile(r"\s*(;;|&&|\|\||[;|&)])")


def shell_test_args(active):
    if not SHELL_TEST.match(active):
        return None
    try:
        head, *args = shlex.split(active)
    except ValueError:
        return None
    if head in ("[", "[["):
        end = "]" if head == "[" else "]]"
        if not args or args.pop() != end:
            return None
    if head != "[[" and args[:1] == ["!"]:
        args = args[1:]
    return head, args


def shell_block_end(items, index, opener, closer):
    depth = 1
    for j in range(index + 1, len(items)):
        head = items[j][0].split(None, 1)[0] if items[j][0] else ""
        if head == opener:
            depth += 1
        elif head == closer:
            depth -= 1
            if depth == 0:
                return j
    return len(items)


def shell_or_chain_end(items, index):
    depth = 0
    for j in range(index + 1, len(items)):
        raw, sep = items[j]
        stripped = raw.strip()
        if stripped.startswith("{"):
            depth += 1
        if stripped == "}" or stripped.endswith("}"):
            depth = max(0, depth - 1)
        if depth == 0 and sep not in ("||", "&&"):
            return j + 1
    return len(items)


def shell_effects(items, start, end):
    exits, assigned = False, set()
    for raw, _ in items[start:end]:
        command = SHELL_PREFIX.sub("", raw).strip()
        if SHELL_NONZERO_EXIT.fullmatch(command):
            exits = True
        elif match := SHELL_ASSIGN.match(command):
            assigned.add(match[1])
    return exits, assigned


def tested_results(script, sources):
    def replace_expression(match):
        if dep := result_dependency(match):
            name = f"__result_{len(sources)}"
            while name in script or name in sources:
                name += "_"
            sources[name] = dep
            return "${" + name + "}"
        return "unresolved"

    script = EXPRESSION.sub(replace_expression, script)
    lexer = ShellLexer(script, capture=True)
    lexer.shell(capture=True)
    for left, right in sorted(lexer.comments, reverse=True):
        script = script[:left] + " " * (right - left) + script[right:]
    for left, right in sorted(lexer.substitutions, reverse=True):
        script = script[:left] + " " * (right - left) + script[right:]
    spans = sorted(lexer.commands)
    items = []
    for index, (left, right) in enumerate(spans):
        next_left = spans[index + 1][0] if index + 1 < len(spans) else len(script)
        sep_match = SHELL_SEP.match(script[right:next_left])
        sep = sep_match[1] if sep_match else ""
        items.append((script[left:right].replace("\\\n", "").strip(), sep))

    def branch_effects(index, raw, sep, errexit):
        if re.match(r"^(?:if|elif)\s+", raw):
            return shell_effects(items, index + 1, shell_block_end(items, index, "if", "fi"))
        if re.match(r"^case\s+", raw):
            return shell_effects(items, index + 1, shell_block_end(items, index, "case", "esac"))
        if SHELL_COND_HEAD.match(raw):
            return False, set()
        if sep == "||":
            return shell_effects(items, index + 1, shell_or_chain_end(items, index))
        if sep in ("", ";") and errexit:
            return True, set()
        return False, set()

    def checked_vars(active):
        parsed = shell_test_args(active)
        if parsed is None:
            return set()
        head, args = parsed
        found = set()
        if len(args) == 2 and args[0] in ("-n", "-z"):
            found.update(m[1] or m[2] for m in SHELL_VAR.finditer(args[1]))
        elif head == "[[" or len(args) == 3:
            for i, op in enumerate(args[1:-1], 1):
                if op in ("=", "==", "!="):
                    found.update(m[1] or m[2] for m in SHELL_VAR.finditer(args[i - 1]))
                    found.update(m[1] or m[2] for m in SHELL_VAR.finditer(args[i + 1]))
        return found

    loops = []
    errexit = True
    checks = []
    failing_vars = {}

    def dependencies(text):
        loop_inputs = dict(loops)
        for match in SHELL_VAR.finditer(text):
            name = match[1] or match[2]
            if name in loop_inputs:
                yield from loop_inputs[name]
            elif name in sources:
                yield sources[name]

    for index, (raw, sep) in enumerate(items):
        command = SHELL_PREFIX.sub("", raw)
        if command == "done" and loops:
            loops.pop()
            continue
        if re.fullmatch(r"set\s+(?:\+e|\+o\s+errexit)", command):
            errexit = False
            continue
        if re.fullmatch(r"set\s+(?:-[a-zA-Z]*e[a-zA-Z]*|-o\s+errexit)", command):
            errexit = True
            continue
        active = SHELL_QUOTED.sub(
            lambda match: re.sub(r"\\.", " ", match[0]) if match[0].startswith('"') else "''", command
        )
        if match := SHELL_FOR.match(active):
            loops.append((match[1], set(dependencies(match[2]))))
            continue
        exits, assigned = branch_effects(index, raw, sep, errexit)
        if exits:
            for var in checked_vars(active):
                failing_vars[var] = max(failing_vars.get(var, -1), index)
        deps = set()
        if parsed := shell_test_args(active):
            head, args = parsed
            if head == "[[" or len(args) == 3:
                for i, op in enumerate(args[1:-1], 1):
                    if op in ("=", "==", "!="):
                        deps.update(dependencies(args[i - 1]))
                        deps.update(dependencies(args[i + 1]))
        elif match := re.match(r"case\s+(.+?)\s+in(?:\s|$)", active):
            deps.update(dependencies(match[1]))
        if deps:
            checks.append((index, deps, exits, assigned))

    for index, deps, exits, assigned in checks:
        if exits or any(failing_vars.get(var, -1) > index for var in assigned):
            yield from deps


def unchecked_results(job, needs, workflow):
    remaining = {name.lower() for name in needs if name.lower() != "changes"}
    for step, script in result_check_steps(job, workflow):
        job_env, step_env = ci_get(job, "env"), ci_get(step, "env")
        env = (job_env if isinstance(job_env, dict) else {}) | (step_env if isinstance(step_env, dict) else {})
        sources = {name: dep for name, value in env.items()
                   if re.fullmatch(SHELL_NAME, name) and isinstance(value, str)
                   and (dep := result_dependency(EXPRESSION.fullmatch(value.strip())))}
        remaining.difference_update(tested_results(script, sources))
    return sorted(remaining)


def inspect_mapping(node, where, issues):
    uses = ci_get(node, "uses", MISSING)
    if uses is not MISSING:
        if not isinstance(uses, str):
            issues.append(f"{where}: uses must be a string")
        elif any(char.isspace() for char in uses):
            issues.append(f"{where}: uses must not contain whitespace")
        elif not uses.startswith(("./", "docker://")):
            name, sep, version = uses.rpartition("@")
            if not name or "@" in name or not sep or not PIN.fullmatch(version):
                issues.append(f"{where}: pin uses {uses!r} to a full lowercase 40-hex commit SHA")
            name_lower = (name if sep else uses).lower()
            if name_lower == "actions/checkout" or name_lower.startswith("actions/checkout/"):
                if ci_get(ci_get(node, "with"), "persist-credentials") is not False:
                    issues.append(f"{where}: set with.persist-credentials: false on actions/checkout")
    script = ci_get(node, "run")
    if isinstance(script, str):
        for path in sorted(set(forbidden_references(script))):
            issues.append(f"{where}: pass {path} via step env: instead of interpolating it inside run:")


def inspect_steps(node, where, issues):
    steps = ci_get(node, "steps")
    if isinstance(steps, list):
        for index, step in enumerate(steps, 1):
            inspect_mapping(step, f"{where}.steps[{index}]", issues)


def inspect_routing(job, where, issues):
    commands = set()
    for step in ci_get(job, "steps", []):
        script = ci_get(step, "run")
        if isinstance(script, str) and (match := ROUTING_LANE.search(script)):
            commands.update(line.strip() for line in match[2].splitlines())
    for script in ROUTING_SELFTESTS:
        command = f"python3 -B tools/scripts/{script} --self-test"
        if command not in commands:
            issues.append(f"{where}: run {command} in lane_routing")


def check(root):
    workflows = sorted(path for ext in ("yml", "yaml") for path in (root / ".github/workflows").glob(f"*.{ext}"))
    actions = sorted(path for ext in ("yml", "yaml") for path in (root / ".github/actions").rglob(f"action.{ext}"))
    paths = workflows + actions
    if not workflows:
        print("check_workflows: no .yml or .yaml workflows found under .github/workflows", file=sys.stderr)
        return 2
    relative = [path.relative_to(root).as_posix() for path in paths]
    try:
        run = subprocess.run(["ruby", "-ryaml", "-rjson", "-e", YAML_TO_JSON, *relative], cwd=root,
                             capture_output=True, text=True, check=False)
        if run.returncode:
            detail = run.stderr.strip()
            if run.returncode == 1 and detail.startswith("workflow policy: "):
                print(f"check_workflows: {detail}", file=sys.stderr)
                return 1
            print(f"check_workflows: cannot parse YAML: {detail}", file=sys.stderr)
            return 2
        loaded = json.loads(run.stdout)
    except (OSError, ValueError) as error:
        print(f"check_workflows: cannot load YAML using Ruby: {error}", file=sys.stderr)
        return 2

    issues = []
    for path, value in zip(paths, loaded):
        where = path.relative_to(root).as_posix()
        if path.parent == root / ".github/workflows":
            is_ci = path.stem == "ci"
            jobs = ci_get(value, "jobs")
            if is_ci and (not isinstance(jobs, dict) or any(not isinstance(job, dict) for job in jobs.values())):
                print(f"check_workflows: {where}: expected a jobs mapping", file=sys.stderr)
                return 2
            if not isinstance(jobs, dict):
                continue
            for name, job in jobs.items():
                job_path = f"{where}.jobs.{name}"
                inspect_mapping(job, job_path, issues)
                inspect_steps(job, job_path, issues)
                if not isinstance(job, dict):
                    continue
                needs = ci_get(job, "needs", [])
                if isinstance(needs, str):
                    needs = [needs]
                if (not isinstance(needs, list) or any(not isinstance(need, str) for need in needs)
                        or not isinstance(ci_get(job, "steps", []), list)):
                    print(f"check_workflows: {job_path}: invalid needs or steps", file=sys.stderr)
                    return 2
                condition = expression(str(ci_get(job, "if", "")))
                tokens = TOKEN.findall(condition.lower())
                calls = {name for name, arg in zip(tokens, tokens[1:]) if name in STATUS_CALLS and arg == "("}
                needs_changes = any(need.lower() == "changes" for need in needs)
                if (needs_changes or len(needs) >= 2) and ci_get(job, "continue-on-error", False) is not False:
                    issues.append(f"{job_path}: remove job-level continue-on-error")
                if "always" in calls or (len(needs) >= 2 and calls & {"failure", "cancelled"}):
                    for need in unchecked_results(job, needs, value):
                        issues.append(f"{job_path}: check needs.{need}.result in a run step")
                if is_ci and name == "lint-gates":
                    inspect_routing(job, job_path, issues)
                if not needs_changes:
                    continue
                if not calls:
                    continue
                if "always" in calls:
                    guarded = ALWAYS.fullmatch(condition) and has_changes_guard(job, value)
                else:
                    guarded = (len(needs) == 1 and any(
                        CHANGES_GATE.fullmatch(" ".join(part)) for part in top_level_conjuncts(tokens)
                    )) or has_changes_guard(job, value)
                if not guarded:
                    issues.append(f"{job_path}: fail the job unless needs.changes.result is success; "
                                  "use a step that checks the classifier result")
        else:
            inspect_steps(ci_get(value, "runs"), f"{where}.runs", issues)
    if issues:
        print("\n".join(issues), file=sys.stderr)
        return 1
    print(f"check_workflows: checked {len(workflows)} workflow(s) and {len(actions)} action(s)")
    return 0


def self_test():
    sha = "a" * 40
    checkout = f"      - uses: actions/checkout@{sha}\n"
    clean = "jobs:\n  a:\n    steps:\n" + checkout + "        with: {persist-credentials: false}\n"
    doc_test = "python3 -B tools/scripts/check_doc_oracle.py --self-test"
    prose_test = "python3 -B tools/scripts/check_no_prose_comments.py --self-test"
    routing = ("  lint-gates:\n    steps:\n      - run: |\n          lane_routing() {\n"
               f"            {doc_test}\n            {prose_test}\n          }}\n          lane_routing\n")
    fan_in = """  sum:
    needs: [changes, a]
    if: ${{ always() }}
    steps:
      - run: echo checked
"""
    guarded = """      - env:
          CHANGES_RESULT: ${{ needs.changes.result }}
          A_RESULT: ${{ needs.a.result }}
        run: |
          set -euo pipefail
          if [ "$CHANGES_RESULT" != success ]; then
            exit 1
          fi
          for part in "a=${A_RESULT}"; do
            test "${part#*=}" = success || exit 1
          done
"""
    valid_fan_in = clean + fan_in.replace("      - run: echo checked\n", guarded)
    extra_fan_in = valid_fan_in.replace(
        "needs: [changes, a]", "needs: [changes, a, lint-clippy-extra]"
    ).replace(
        ' "a=${A_RESULT}"', ' "a=${A_RESULT}" "lint-clippy-extra=${LINT_CLIPPY_EXTRA}"'
    ).replace(
        "          A_RESULT: ${{ needs.a.result }}\n",
        "          A_RESULT: ${{ needs.a.result }}\n"
        "          LINT_CLIPPY_EXTRA: ${{ needs.lint-clippy-extra.result }}\n",
    )
    missing_extra = extra_fan_in.replace(' "lint-clippy-extra=${LINT_CLIPPY_EXTRA}"', "")
    extra_fixture = "check needs.lint-clippy-extra.result"
    extra_test = 'test "$LINT_CLIPPY_EXTRA" = success'
    extra_step = (
        "      - env: {LINT_CLIPPY_EXTRA: '${{ needs.lint-clippy-extra.result }}'}\n"
        f"        run: '{extra_test}'\n"
    )
    single_need = fan_in.replace("[changes, a]", "[changes]")
    short_guard = '      - run: test "${{ needs.changes.result }}" = success\n'
    upper_fan_in = fan_in.replace("needs: [changes, a]", "NEEDS: [changes, j]").replace(
        "if: ${{ always() }}", "IF: '${{ always() }}'")
    custom_shell = "true {0}"
    workflow_shell = f"defaults: {{run: {{shell: '{custom_shell}'}}}}\n"
    job_shell = f"    DEFAULTS: {{RUN: {{SHELL: '{custom_shell}'}}}}\n"
    tag_checkout = "      - USES: actions/checkout@v4\n"
    bad_composite = "runs:\n  using: composite\n  steps:\n" + tag_checkout
    aliased_checkout = ("env: &settings {persist-credentials: true}\n" + clean.split("        with:")[0]
                        + "        with: *settings\n")
    merged_checkout = clean.replace("  a:\n", "  a:\n    env: &override {persist-credentials: true}\n").replace(
        "{persist-credentials: false}", "{<<: *override, persist-credentials: false}")
    cases = (
        ("fan-in checks every result", valid_fan_in, 0, "checked 1 workflow"),
        ("fan-in unused result alias", valid_fan_in.replace('"a=${A_RESULT}"', '"a=success"'),
         1, "check needs.a.result"),
        ("fan-in commented result alias", valid_fan_in.replace('for part in "a=${A_RESULT}"; do',
          'for part in "a=success"; do # ${A_RESULT}'), 1, "check needs.a.result"),
        ("clean", clean, 0, "checked 1 workflow"),
        ("tag pin", clean.replace(checkout, "      - uses: Actions/Checkout@v4\n"), 1, "40-hex"),
        ("uppercase tag pin", clean.replace(checkout, tag_checkout), 1, "40-hex"),
        ("escaped pin", clean.replace(checkout, '      - uses: "actions/checkout\\x40v4"\n'), 1, "40-hex"),
        *((f"checkout subpath {subpath!r}", clean.split("        with:")[0].replace("checkout@", subpath + "@"),
           1, "persist-credentials") for subpath in ("checkout/subdir", "checkout/")),
        *((f"uses whitespace {uses!r}", clean.replace(checkout, f'      - uses: "{uses}"\n'),
           1, "must not contain whitespace")
          for uses in (f" actions/checkout@{sha}", f"actions/checkout@{sha} ", f"actions/checkout @{sha}",
                       " ./local", "docker://image ")),
        ("missing credentials option", clean.split("        with:")[0], 1, "persist-credentials"),
        ("string credentials option", clean.replace("false", '"false"'), 1, "persist-credentials"),
        ("ambiguous credentials option", clean.replace("false", "off"), 1, "persist-credentials"),
        ("uppercase with", clean.replace("with:", "WITH:"), 0, "checked 1 workflow"),
        ("case-colliding credentials", clean.replace("persist-credentials: false}",
         "Persist-Credentials: true, persist-credentials: false}"), 1, "duplicate key"),
        ("aliased checkout options", aliased_checkout, 1, "YAML aliases"),
        ("merged checkout options", merged_checkout, 1, "YAML merge keys"),
        ("alias in composite action", "runs:\n  using: composite\n  steps:\n"
         "    - &step {run: echo checked, shell: bash}\n    - *step\n", 1, "YAML aliases",
         ".github/actions/example/action.yml"),
        ("case-sensitive env", clean + "        ENV: {RUN: '${{ github.event.issue.title }}', run: literal}\n",
         0, "checked 1 workflow"),
        ("job named env", clean.replace("  a:\n", "  env:\n    NAME: one\n    name: two\n"), 1, "duplicate key"),
        ("unsafe run", clean + "      - run: echo ${{ github.event.pull_request.title }}\n", 1, "step env:"),
        ("uppercase unsafe run", clean + "      - RUN: echo ${{ github.event.pull_request.title }}\n", 1, "step env:"),
        *((f"unsafe event expression {ref}", clean + "      - run: echo ${{ " + ref + " }}\n", 1, "step env:")
          for ref in ("toJSON(github)", "github[format('{0}', 'head_ref')]", "(github).head_ref",
                      "toJSON(github.event.pull_request)", "toJSON(github.event)", "toJSON(github.event.issue)",
                      "toJSON(github.event.pull_request.head)", "github.event.workflow_run.head_branch",
                      "github.event.workflow_run.head_commit.id", "github.event.head_commit.author.name",
                      "github.event.pull_request.head.repo.default_branch", "github.event.pages[0].title",
                      "github.event.inputs.tag")),
        ("safe event field", clean + "      - run: echo ${{ github.event.pull_request.number }}\n",
         0, "checked 1 workflow"),
        ("safe root field", clean + "      - run: echo ${{ github.sha }}\n", 0, "checked 1 workflow"),
        ("bracket reference", clean + "      - run: echo ${{ GitHub['event'].pull_request['title'] }}\n",
         1, "step env:"),
        ("expression string", clean + "      - run: echo ${{ 'github.event.pull_request.title' }}\n",
         0, "checked 1 workflow"),
        ("fan-in missing guard", clean + fan_in, 1, "jobs.sum: fail the job"),
        ("uppercase fan-in missing guard", clean.replace("jobs:", "JOBS:") + upper_fan_in,
         1, "jobs.sum: fail the job"),
        ("uppercase dependency missing guard", clean + single_need.replace("[changes]", "[Changes]"),
         1, "jobs.sum: fail the job"),
        *((f"unguarded condition {cond}", clean + job.replace("always()", cond), 1, "jobs.sum: fail the job")
          for job, cond in ((single_need, "!cancelled()"), (single_need, "failure()"),
                            (single_need, "success() || failure()"), (fan_in, "!cancelled()"),
                            (single_need, "!CANCELLED () && needs.changes.outputs.code != 'false'"),
                            (single_need, "!cancelled() && needs.changes.outputs.code == 'true' || failure()"),
                            (single_need, "!cancelled() && (needs.changes.result == 'success' || true)"),
                            (single_need, "!cancelled() && contains('needs.changes.result == ''success''', 'a')"),
                            (fan_in, "!cancelled() && needs.changes.result == 'success'"))),
        *((f"guarded condition {cond}", clean + single_need.replace("always()", cond), 0, "checked 1 workflow")
          for cond in ("!cancelled() && needs.changes.result == 'success'",
                       "(!CANCELLED () && NEEDS.CHANGES.OUTPUTS.CODE == 'true')",
                       "!cancelled() && (github.event_name == 'push' || failure()) && "
                       "needs.changes.result == 'success'")),
        ("status name inside string", clean + single_need.replace("always()", "contains('failure()', 'a')"),
         0, "checked 1 workflow"),
        ("single need with step guard", clean + single_need.replace("always()", "!cancelled()").replace(
         "      - run: echo checked\n", short_guard), 0, "checked 1 workflow"),
        ("fan-in with non-always step guard", valid_fan_in.replace("always()", "!cancelled()"),
         0, "checked 1 workflow"),
        ("fan-in unused result", clean + fan_in.replace("      - run:", "      - env: "
         "{CHANGES_RESULT: '${{ needs.changes.result }}'}\n        run:"), 1, "jobs.sum: fail the job"),
        ("fan-in may skip failure", clean + fan_in.replace("always()", "always() && needs.changes.result == 'success'")
         .replace("      - run: echo checked\n", guarded), 1, "jobs.sum: fail the job"),
        ("fan-in valid", valid_fan_in, 0, "checked 1 workflow"),
        ("fan-in extra result checked", extra_fan_in, 0, "checked 1 workflow"),
        ("fan-in extra result checked separately", missing_extra + extra_step, 0, "checked 1 workflow"),
        ("fan-in conditional extra check", missing_extra +
         extra_step.replace("      - env:", "      - if: false\n        env:"), 1, extra_fixture),
        *((f"fan-in extra result only logged: {run}", missing_extra + "          " + run + "\n", 1, extra_fixture)
          for run in ("echo '$LINT_CLIPPY_EXTRA'", 'echo "${LINT_CLIPPY_EXTRA}"',
                      'echo "${{ needs.lint-clippy-extra.result }}"',
                      """test '$LINT_CLIPPY_EXTRA' = success""",
                      'for part in "$LINT_CLIPPY_EXTRA"; do echo "$part"; done')),
        *((f"fan-in extra result custom shell: {shell}", missing_extra +
           extra_step.replace(f"run: '{extra_test}'", f"shell: {shell}\n        run: |\n          # {extra_test}"),
           1, extra_fixture) for shell in ("bash -e {0}", "python")),
        ("fan-in job tolerates error", extra_fan_in.replace("    needs:", "    continue-on-error: true\n    needs:"),
         1, "remove job-level continue-on-error"),
        ("classifier consumer tolerates error", clean +
         single_need.replace("    if: ${{ always() }}", "    continue-on-error: true"),
         1, "remove job-level continue-on-error"),
        *((f"fan-in drops result with {call}", missing_extra.replace("always()", call), 1, extra_fixture)
          for call in ("!cancelled()", "FaIlUrE()", "CANCELLED()")),
        ("fan-in direct result comparison", missing_extra + '          [ "${{ needs.lint-clippy-extra.result }}" = success ]\n',
         0, "checked 1 workflow"),
        ("fan-in case result comparison", missing_extra +
         '          case "$LINT_CLIPPY_EXTRA" in success) ;; *) exit 1 ;; esac\n',
         0, "checked 1 workflow"),
        *((f"fan-in non-failing check: {label}", missing_extra + body, 1, extra_fixture)
          for label, body in (
              ("warning-only if", '          if [ "$LINT_CLIPPY_EXTRA" != success ]; then echo failed; fi\n'),
              ("exit zero if", '          if [ "$LINT_CLIPPY_EXTRA" != success ]; then exit 0; fi\n'),
              ("unchecked accumulator", '          if [ "$LINT_CLIPPY_EXTRA" != success ]; then bad="x"; fi\n'),
              ("warning-only or", '          [ "$LINT_CLIPPY_EXTRA" = success ] || echo failed\n'),
              ("true fallback", '          [ "$LINT_CLIPPY_EXTRA" = success ] || true\n'),
              ("and list", '          test "$LINT_CLIPPY_EXTRA" = success && echo ok\n          echo done\n'),
              ("warning-only case", '          case "$LINT_CLIPPY_EXTRA" in success) ;; *) echo failed ;; esac\n'),
              ("errexit disabled", '          set +e\n          test "$LINT_CLIPPY_EXTRA" = success\n'),
          )),
        ("fan-in accumulator fails step", missing_extra +
         '          if [ "$LINT_CLIPPY_EXTRA" != success ]; then bad="$bad extra"; fi\n'
         '          if [ -n "$bad" ]; then echo failed; exit 1; fi\n',
         0, "checked 1 workflow"),
        ("fan-in stderr echo", valid_fan_in.replace("            exit 1", '            echo "failed" >&2\n'
         "            exit 1"), 0, "checked 1 workflow"),
        ("fan-in fi comment", valid_fan_in.replace("          fi\n", "          fi # stop on failure\n"),
         0, "checked 1 workflow"),
        *((f"fan-in fi suffix {suffix!r}", valid_fan_in.replace("          fi\n", f"          fi{suffix}\n"),
           1, "jobs.sum: fail the job") for suffix in (" &", " | true || true", "; true", " && true", " || true", " \\")),
        *((f"fan-in guard condition {cond!r}", valid_fan_in.replace("      - env:", f"      - if: {cond}\n        env:"),
           1, "jobs.sum: fail the job") for cond in ('""', "${{ }}", "null", "false", "success()")),
        ("fan-in step always", valid_fan_in.replace("      - env:", "      - if: ${{ always() }}\n        env:"),
         0, "checked 1 workflow"),
        ("fan-in echo with control operator", valid_fan_in.replace("            exit 1", "            echo hi && exit 0\n"
         "            exit 1"), 1, "jobs.sum: fail the job"),
        ("fan-in echo with continuation", valid_fan_in.replace("            exit 1", "            echo hi \\\n"
         "            exit 1"), 1, "jobs.sum: fail the job"),
        ("fan-in custom step shell", valid_fan_in.replace("        run: |", f"        shell: {custom_shell}\n        run: |"),
         1, "jobs.sum: fail the job"),
        ("fan-in custom job shell", valid_fan_in.replace("  sum:\n", "  sum:\n" + job_shell),
         1, "jobs.sum: fail the job"),
        ("fan-in custom workflow shell", workflow_shell + valid_fan_in,
         1, "jobs.sum: fail the job"),
        ("fan-in step shell takes precedence", workflow_shell
         + valid_fan_in.replace("        run: |", "        SHELL: bash\n        run: |"), 0, "checked 1 workflow"),
        ("routing self-tests", clean + routing, 0, "checked 1 workflow"),
        ("missing doc self-test", clean + routing.replace(doc_test, ":"),
         1, f"run {doc_test} in lane_routing"),
        ("quoted prose self-test", clean + routing.replace(prose_test, f"echo '{prose_test}'"),
         1, f"run {prose_test} in lane_routing"),
        ("doc self-test outside routing", clean + routing.replace(doc_test, ":") + f"          {doc_test}\n",
         1, f"run {doc_test} in lane_routing"),
        ("invalid YAML", "jobs: [\n", 2, "cannot parse YAML"),
        ("duplicate key", clean.replace("false}", "false, persist-credentials: true}"), 2, "duplicate key"),
        ("missing Ruby", clean, 2, "using Ruby"),
        ("yaml workflow", clean.replace(checkout, tag_checkout), 1, "extra.yaml.jobs.a.steps[1]",
         ".github/workflows/extra.yaml"),
        ("yaml CI fan-in", clean + fan_in, 1, "ci.yaml.jobs.sum: fail the job", ".github/workflows/ci.yaml"),
        ("yaml composite action", bad_composite, 1, "my-act/action.yaml.runs.steps[1]",
         ".github/actions/my-act/action.yaml"),
        ("nested composite action", bad_composite, 1, "nested/my-act/action.yml.runs.steps[1]",
         ".github/actions/nested/my-act/action.yml"),
    )
    for label, contents, expected, diagnostic, *location in cases:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            workflow = root / ".github/workflows/ci.yml"
            path = root / location[0] if location else workflow
            if path.is_relative_to(root / ".github/actions"):
                workflow.parent.mkdir(parents=True)
                workflow.write_text(clean, encoding="utf-8")
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(contents, encoding="utf-8")
            env = {"PATH": str(root)} if label == "missing Ruby" else None
            run = subprocess.run([sys.executable, "-B", __file__, "--repo", str(root)],
                                 env=env, capture_output=True, text=True)
            if run.returncode != expected or diagnostic not in run.stdout + run.stderr:
                print(f"{label}: expected exit {expected}, got {run.returncode}\n{run.stdout}{run.stderr}",
                      file=sys.stderr)
                return 1
    print(f"check_workflows: self-test passed ({len(cases)} cases)")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description='Check GitHub Actions workflow policy')
    parser.add_argument("--repo", type=Path, default=ROOT)
    parser.add_argument("--self-test", action="store_true")
    return parser


def main():
    parser = build_parser()
    args = parser.parse_args()
    return self_test() if args.self_test else check(args.repo)


if __name__ == "__main__":
    sys.exit(main())
