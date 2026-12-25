"""Find jobs a successful merge-queue run already executed for a push to main."""

import itertools
import json
import os
import re
import subprocess
import sys
from collections import Counter, defaultdict
from dataclasses import dataclass
from pathlib import Path

from ci_cache_policy_check import Job, Map, ParseError, Parser, Scalar, Seq, norm

WORKFLOW = Path(".github/workflows/ci.yml")
MAIN = "refs/heads/main"
QUEUE_BRANCH = "gh-readonly-queue/main/"
OUTPUT = "needs.changes.outputs.queue_reused"
GUARD = " && (github.event_name != 'push' || !contains(" + OUTPUT + ", '|{}|'))"
MATRIX_FIELD = re.compile(r"\$\{\{\s*matrix\.([a-zA-Z0-9_]+)\s*\}\}")
NON_PR_MATRIX = re.compile(
    r"""fromJSON\(github\.event_name != 'pull_request' && '(\[[^']+\])' \|\| '\[[^']+\]'\)"""
)
EVENT_INPUT = re.compile(r"\b(?:github\.(?:ref|event)|GITHUB_(?:EVENT|REF))\w*\b")
MAC_ROUTE = "needs.changes.outputs.code == 'true' && 'macos-latest' || 'ubuntu-latest'"


@dataclass(frozen=True)
class Leg:
    name: str
    runner: str
    steps: dict[str, str]
    filters_packages: bool = False


FULL_SELECTION = Leg("Changed paths", "ubuntu-latest", {"Queue selected the full workspace": "success"})


def expression(text):
    text = norm(text)
    if text.startswith("${{") and text.endswith("}}"):
        return text[3:-2].strip()
    return text


def expand(text, matrix):
    result = MATRIX_FIELD.sub(lambda match: str(matrix[match[1]]), text)
    if "${{" in result:
        raise ValueError(f"cannot render {text!r}")
    return result


def axes(job):
    strategy = job.node.get("strategy")
    if strategy is None:
        return {}
    matrix = strategy.get("matrix") if isinstance(strategy, Map) else None
    if not isinstance(matrix, Map) or any(matrix.has(key) for key in ("include", "exclude")):
        raise ValueError(f"{job.job_id}: expected a matrix of simple axes")
    result = {}
    for key in matrix.keys():
        values = matrix.get(key)
        if isinstance(values, Seq) and all(isinstance(value, Scalar) for value in values.items):
            result[key] = [value.value for value in values.items]
        elif isinstance(values, Scalar) and (match := NON_PR_MATRIX.fullmatch(expression(values.value))):
            # The same OS list applies on a push and in the merge queue.
            result[key] = json.loads(match[1])
        else:
            raise ValueError(f"{job.job_id}: cannot expand matrix axis {key!r}")
        if not result[key] or any(not isinstance(value, str) for value in result[key]):
            raise ValueError(f"{job.job_id}: invalid matrix axis {key!r}")
    return result


def scalar_values(mapping):
    if mapping:
        for key in mapping.keys():
            node = mapping.get(key)
            if not isinstance(node, Scalar):
                raise ValueError(f"cannot read the value of {key!r}")
            yield node.value or ""


def expected_leg(job, name, matrix):
    runner = job.node.get("runs-on").value
    runner = "macos-latest" if expression(runner) == MAC_ROUTE else expand(runner, matrix)
    steps = {}
    for step in job.steps:
        cond = expression(step.cond)
        step_name = expand(step.name or f"Run {step.uses}", matrix)
        if step_name in steps or not (step.name or step.uses):
            raise ValueError(f"{job.job_id}: steps need distinct, readable names")
        if step.node.has("continue-on-error") and not (
            step_name == "Upload the cargo timing reports"
            and (step.uses or "").startswith("actions/upload-artifact@")
        ):
            raise ValueError(f"{job.job_id}: a step can report success after failure")
        # Cache key scope can differ; the commands and their inputs cannot.
        inputs = [step.run or "", *scalar_values(step.env)]
        if not (step.uses or "").startswith("actions/cache/restore@"):
            inputs.extend(scalar_values(step.with_))
        if any(EVENT_INPUT.search(value) for value in inputs):
            raise ValueError(f"{job.job_id}: step command depends on the event or ref")
        # Path-selection predicates must have run the work, which is the
        # opposite of the corresponding selection marker. A shard-only step
        # can be skipped by a leg that would also skip it on main.
        if step_name.startswith("selection marker, ") and cond.startswith("!contains(fromJSON(needs.changes.outputs.pkgs), "):
            steps[step_name] = "skipped"
        elif match := re.fullmatch(r"matrix\.([a-zA-Z0-9_]+) == (\d+)", cond):
            steps[step_name] = "success" if matrix[match[1]] == match[2] else "skipped"
        else:
            steps[step_name] = "success"
    # These commands can finish successfully after doing only the subset
    # selected by the classifier, without a skipped test step in the API.
    filters_packages = any(
        env and env.has("CI_SELECTED_PACKAGES") for env in [job.env, *(step.env for step in job.steps)]
    )
    return Leg(name, runner, steps, filters_packages)


def workflow_jobs(text):
    jobs = Parser(text).parse().get("jobs")
    if not isinstance(jobs, Map):
        raise ValueError("missing jobs mapping")
    plan = {}
    names = Counter()
    for job_id in jobs.keys():
        job = Job(job_id, jobs.get(job_id))
        cond = expression(job.cond)
        opted_in = OUTPUT in cond
        name = job.node.get("name")
        template = name.value if name else job_id
        matrix = axes(job)
        combinations = (dict(zip(matrix, row)) for row in itertools.product(*matrix.values()))
        legs = []
        for values in combinations:
            rendered = expand(template, values)
            names[rendered] += 1
            if opted_in:
                legs.append(expected_leg(job, rendered, values))
        if opted_in:
            needs = job.node.get("needs")
            if not cond.endswith(GUARD.format(job_id)) or not isinstance(needs, Seq) or [
                need.value for need in needs.items
            ] != ["changes"]:
                raise ValueError(f"{job_id}: expected the push-only reuse guard and needs: [changes]")
            if any(step.is_save or step.is_combined_cache or step.is_prune for step in job.steps):
                raise ValueError(f"{job_id}: cache writers must run on main")
            if any(EVENT_INPUT.search(value) for value in scalar_values(job.env)):
                raise ValueError(f"{job_id}: job environment depends on the event or ref")
            if not legs or not job.steps:
                raise ValueError(f"{job_id}: no executable legs")
            plan[job_id] = legs
    for legs in plan.values():
        for leg in legs:
            if names[leg.name] != 1:
                raise ValueError(f"{leg.name!r}: ambiguous job name")
    return plan


def read_api(endpoint, key):
    response = subprocess.run(
        ["gh", "api", "--paginate", "--slurp", endpoint],
        check=True, capture_output=True, text=True, timeout=25,
    )
    pages = json.loads(response.stdout)
    total = pages[0]["total_count"]
    rows = [row for page in pages for row in page[key]]
    if any(page["total_count"] != total for page in pages) or len(rows) != total:
        raise ValueError("incomplete Actions API listing")
    if len({row["id"] for row in rows}) != len(rows):
        raise ValueError("duplicate Actions API records")
    return rows


def leg_passed(leg, records):
    if len(records) != 1:
        return False
    job = records[0]
    if job["status"] != "completed" or job["conclusion"] != "success" or leg.runner not in job["labels"]:
        return False
    steps = defaultdict(list)
    for step in job["steps"]:
        steps[step["name"]].append((step["status"], step["conclusion"]))
    return all(steps[name] == [("completed", result)] for name, result in leg.steps.items())


def may_hold_proof(run):
    """The queue merges once the required contexts pass, while other jobs of
    the same run can still be working. Each job is proven on its own, so an
    unfinished run counts and a run that ended any way but green does not."""
    if run["status"] == "completed":
        return run["conclusion"] == "success"
    return run["conclusion"] is None


def is_main_push(env):
    return env.get("GITHUB_EVENT_NAME") == "push" and env.get("GITHUB_REF") == MAIN


def find_reuse(env, plan, api):
    if not is_main_push(env):
        return None, []
    repo, head = env["GITHUB_REPOSITORY"], env["GITHUB_SHA"]
    if not re.fullmatch(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+", repo) or not re.fullmatch(r"[0-9a-f]{40}", head):
        raise ValueError("invalid push repository or SHA")
    actions = f"repos/{repo}/actions"
    runs = api(
        f"{actions}/workflows/ci.yml/runs?event=merge_group&head_sha={head}&per_page=100",
        "workflow_runs",
    )
    for run in runs:
        if not (
            run["event"] == "merge_group" and run["head_sha"] == head
            and run["head_branch"].startswith(QUEUE_BRANCH) and run["path"] == str(WORKFLOW)
            and run["head_repository"]["full_name"] == repo
            and may_hold_proof(run)
        ):
            continue
        run_id, attempt = run["id"], run["run_attempt"]
        if type(run_id) is not int or type(attempt) is not int or min(run_id, attempt) < 1:
            raise ValueError("invalid Actions run ID or attempt")
        jobs = api(f"{actions}/runs/{run_id}/attempts/{attempt}/jobs?per_page=100", "jobs")
        by_name = defaultdict(list)
        for job in jobs:
            if (job["run_id"], job["run_attempt"], job["head_sha"]) != (run_id, attempt, head):
                raise ValueError("Actions job belongs to another run, attempt, or commit")
            by_name[job["name"]].append(job)
        full_selection = leg_passed(FULL_SELECTION, by_name[FULL_SELECTION.name])
        return run_id, sorted(
            job_id for job_id, legs in plan.items()
            if all(
                (not leg.filters_packages or full_selection) and leg_passed(leg, by_name[leg.name])
                for leg in legs
            )
        )
    return None, []


def publish_reuse(env, read_workflow, api):
    """Write only complete proof to stdout, leaving it empty on uncertainty."""
    if not is_main_push(env):
        return
    try:
        plan = workflow_jobs(read_workflow())
        run_id, reused = find_reuse(env, plan, api)
    except (OSError, subprocess.SubprocessError, ValueError, ParseError, LookupError, TypeError, AttributeError):
        print("::warning::Could not verify merge queue coverage; running full CI.", file=sys.stderr)
        return
    if reused:
        print(f"Merge queue run {run_id} covered {len(reused)} jobs: {', '.join(reused)}", file=sys.stderr)
        print("|" + "|".join(reused) + "|")
    else:
        print("No reusable merge queue jobs; running full CI.", file=sys.stderr)


def read_workflow():
    return WORKFLOW.read_text(encoding="utf-8")


def main():
    if sys.argv[1:] == ["--check-workflow"]:
        plan = workflow_jobs(read_workflow())
        if not plan:
            raise ValueError("no jobs opt in to queue reuse")
        print(f"Queue reuse policy: {len(plan)} jobs, {sum(map(len, plan.values()))} legs")
        return
    publish_reuse(os.environ, read_workflow, read_api)


if __name__ == "__main__":
    main()
