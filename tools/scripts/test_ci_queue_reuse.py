"""Oracles for the optional push reuse decision and the real aggregate scripts."""

import contextlib
import io
import json
import os
import re
import subprocess
import tempfile
import unittest
from pathlib import Path

import ci_queue_reuse as reuse
from ci_cache_policy_check import Job, Parser


HEAD = "ab" * 20
PUSH = {
    "GITHUB_EVENT_NAME": "push",
    "GITHUB_REF": "refs/heads/main",
    "GITHUB_SHA": HEAD,
    "GITHUB_REPOSITORY": "owner/project",
}
RUN = {
    "id": 41, "run_attempt": 2, "event": "merge_group", "head_sha": HEAD,
    "head_branch": "gh-readonly-queue/main/pr-1", "path": ".github/workflows/ci.yml",
    "head_repository": {"full_name": "owner/project"},
    "status": "completed", "conclusion": "success",
}
LIST = f"repos/owner/project/actions/workflows/ci.yml/runs?event=merge_group&head_sha={HEAD}&per_page=100"
JOBS = "repos/owner/project/actions/runs/41/attempts/2/jobs?per_page=100"
WORKFLOW = """
jobs:
  single:
    needs: [changes]
    name: Single check
    runs-on: ubuntu-latest
    if: ${{ !cancelled() && (github.event_name != 'push' || !contains(needs.changes.outputs.queue_reused, '|single|')) }}
    steps:
      - name: Test package
        if: contains(fromJSON(needs.changes.outputs.pkgs), 'pkg')
        run: cargo test -p pkg
      - name: selection marker, pkg
        if: ${{ !contains(fromJSON(needs.changes.outputs.pkgs), 'pkg') }}
        run: echo skipped
  pair:
    needs: [changes]
    name: Pair (${{ matrix.shard }})
    runs-on: macos-latest
    if: ${{ !cancelled() && (github.event_name != 'push' || !contains(needs.changes.outputs.queue_reused, '|pair|')) }}
    strategy:
      matrix:
        shard: [0, 1]
    steps:
      - name: Check shard
        env:
          CI_SELECTED_PACKAGES: ${{ needs.changes.outputs.pkgs }}
        run: cargo test -p pkg
      - name: Check extras
        if: matrix.shard == 0
        run: cargo test -p extra
  writer:
    runs-on: ubuntu-latest
    steps:
      - name: Build package
        run: cargo build -p pkg
      - uses: actions/cache/save@v6
"""


def job(name, runner, steps, **changes):
    return {
        "name": name, "labels": [runner], "run_id": 41, "run_attempt": 2, "head_sha": HEAD,
        "status": "completed", "conclusion": "success",
        "steps": [
            {"name": step_name, "status": "completed", "conclusion": conclusion}
            for step_name, conclusion in steps
        ],
        **changes,
    }


def successful_jobs():
    return [
        job("Single check", "ubuntu-latest", [("Test package", "success"), ("selection marker, pkg", "skipped")]),
        job("Pair (0)", "macos-latest", [("Check shard", "success"), ("Check extras", "success")]),
        job("Pair (1)", "macos-latest", [("Check shard", "success"), ("Check extras", "skipped")]),
        job("Changed paths", "ubuntu-latest", [("Queue selected the full workspace", "success")]),
    ]


class QueueReuseTest(unittest.TestCase):
    def verify(self, expected, *, env=PUSH, runs=(RUN,), jobs=None, calls=()):
        plan = reuse.workflow_jobs(WORKFLOW)
        for _ in range(2):
            observed = []

            def read(url, key):
                observed.append((url, key))
                if (url, key) == (LIST, "workflow_runs"):
                    return runs
                self.assertEqual((url, key), (JOBS, "jobs"))
                return jobs if jobs is not None else successful_jobs()

            self.assertEqual(reuse.find_reuse(env, plan, read), expected)
            self.assertEqual(observed, list(calls))

    def test_success_reuses_only_successful_present_jobs(self):
        self.verify((41, ["pair", "single"]), calls=((LIST, "workflow_runs"), (JOBS, "jobs")))

    @contextlib.contextmanager
    def fake_gh(self, reply, status=0):
        """Put a real `gh` executable with one fixed reply first on PATH."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "reply").write_text(reply, encoding="utf-8")
            program = root / "gh"
            program.write_text(
                f"#!/bin/sh\nprintf '%s\\n' \"$@\" > '{root}/args'\ncat '{root}/reply'\nexit {status}\n",
                encoding="utf-8",
            )
            program.chmod(0o755)
            path = os.environ["PATH"]
            os.environ["PATH"] = f"{directory}{os.pathsep}{path}"
            try:
                yield root / "args"
            finally:
                os.environ["PATH"] = path

    def read_pages(self, pages):
        with self.fake_gh(json.dumps(pages)) as args:
            rows = reuse.read_api(LIST, "workflow_runs")
            self.assertEqual(args.read_text().splitlines(), ["api", "--paginate", "--slurp", LIST])
        return rows

    def test_api_reader_joins_every_page(self):
        pages = [{"total_count": 3, "workflow_runs": [{"id": 1}, {"id": 2}]},
                 {"total_count": 3, "workflow_runs": [{"id": 3}]}]
        self.assertEqual(self.read_pages(pages), [{"id": 1}, {"id": 2}, {"id": 3}])
        self.assertEqual(self.read_pages([{"total_count": 0, "workflow_runs": []}]), [])

    def test_api_reader_refuses_partial_or_duplicate_rows(self):
        for label, pages in (
            ("missing row", [{"total_count": 2, "workflow_runs": [{"id": 1}]}]),
            ("total changed", [{"total_count": 2, "workflow_runs": [{"id": 1}]},
                               {"total_count": 3, "workflow_runs": [{"id": 2}]}]),
            ("same row twice", [{"total_count": 2, "workflow_runs": [{"id": 1}, {"id": 1}]}]),
        ):
            with self.subTest(label), self.assertRaises(ValueError):
                self.read_pages(pages)

    def test_unusable_api_reply_leaves_full_push(self):
        complete = json.dumps([{"total_count": 0, "workflow_runs": []}])
        for label, reply, status in (
            ("command failed", complete, 1), ("not JSON", "<html>", 0), ("no pages", "[]", 0),
            ("error object", '[{"message": "Bad credentials"}]', 0),
        ):
            out, err = io.StringIO(), io.StringIO()
            with self.subTest(label), self.fake_gh(reply, status) as args, \
                    contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
                reuse.publish_reuse(PUSH, lambda: WORKFLOW, reuse.read_api)
                self.assertTrue(args.exists())
                self.assertEqual(out.getvalue(), "")
                self.assertIn("Could not verify merge queue coverage", err.getvalue())

    def test_unfinished_queue_run_reuses_only_its_finished_jobs(self):
        both = ((LIST, "workflow_runs"), (JOBS, "jobs"))
        for status in ("in_progress", "queued", "waiting"):
            run = dict(RUN, status=status, conclusion=None)
            with self.subTest(status=status):
                self.verify((41, ["pair", "single"]), runs=[run], calls=both)
                jobs = successful_jobs()
                # One shard still runs, so the push must run the whole job.
                jobs[2].update(status="in_progress", conclusion=None)
                self.verify((41, ["single"]), runs=[run], jobs=jobs, calls=both)
                jobs[2].update(status="completed", conclusion="failure")
                self.verify((41, ["single"]), runs=[run], jobs=jobs, calls=both)

    def test_queue_run_that_ended_without_success_leaves_full_push(self):
        for status, conclusion in (
            ("completed", "failure"), ("completed", "cancelled"), ("completed", None), ("in_progress", "failure"),
        ):
            with self.subTest(status=status, conclusion=conclusion):
                self.verify((None, []), runs=[dict(RUN, status=status, conclusion=conclusion)],
                            calls=((LIST, "workflow_runs"),))

    def test_no_queue_run_leaves_full_push(self):
        self.verify((None, []), runs=[], calls=((LIST, "workflow_runs"),))

    def test_wrong_commit_event_base_workflow_or_repo_does_not_count(self):
        for change in (
            {"head_sha": "cd" * 20}, {"event": "pull_request"},
            {"head_branch": "gh-readonly-queue/other/pr-1"}, {"path": ".github/workflows/other.yml"},
            {"head_repository": {"full_name": "other/project"}},
        ):
            with self.subTest(change=change):
                self.verify((None, []), runs=[dict(RUN, **change)], calls=((LIST, "workflow_runs"),))

    def test_pull_request_queue_dispatch_and_non_main_do_not_read_api(self):
        for event, ref in (
            ("pull_request", "refs/pull/1/merge"), ("merge_group", "refs/heads/gh-readonly-queue/main/pr-1"),
            ("workflow_dispatch", "refs/heads/main"), ("push", "refs/heads/other"),
        ):
            with self.subTest(event=event, ref=ref):
                self.verify((None, []), env=dict(PUSH, GITHUB_EVENT_NAME=event, GITHUB_REF=ref))

    def test_skipped_or_missing_step_or_job_cannot_credit_a_leg(self):
        for stage in ("selection", "unknown", "missing_leg", "skipped_leg", "duplicate_leg", "wrong_os"):
            jobs = successful_jobs()
            if stage == "selection":
                jobs[0] = job("Single check", "ubuntu-latest", [("Test package", "skipped"), ("selection marker, pkg", "success")])
            elif stage == "unknown":
                jobs[0]["steps"] = jobs[0]["steps"][1:]
            elif stage == "missing_leg":
                del jobs[2]
            elif stage == "skipped_leg":
                jobs[2]["conclusion"] = "skipped"
            elif stage == "duplicate_leg":
                jobs.append(jobs[2].copy())
            elif stage == "wrong_os":
                jobs[2]["labels"] = ["ubuntu-latest"]
            with self.subTest(stage=stage):
                wanted = ["pair"] if stage in ("selection", "unknown") else ["single"]
                self.verify((41, wanted), jobs=jobs, calls=((LIST, "workflow_runs"), (JOBS, "jobs")))

    def test_successful_step_that_filters_internally_needs_full_selection(self):
        for steps in ([], [("Queue selected the full workspace", "skipped")]):
            jobs = successful_jobs()
            jobs[-1] = job("Changed paths", "ubuntu-latest", steps)
            self.verify((41, ["single"]), jobs=jobs, calls=((LIST, "workflow_runs"), (JOBS, "jobs")))

    def test_cli_api_errors_at_either_read_publish_no_skip_output(self):
        for failure_at in (LIST, JOBS):
            with self.subTest(failure_at=failure_at):
                def read(url, key):
                    if url == failure_at:
                        raise subprocess.CalledProcessError(1, ["gh", "api"])
                    self.assertEqual((url, key), (LIST, "workflow_runs"))
                    return [RUN]

                with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err:
                    reuse.publish_reuse(PUSH, lambda: WORKFLOW, read)
                self.assertEqual(out.getvalue(), "")
                self.assertIn("running full CI", err.getvalue())

    def test_complete_proof_is_published_for_the_workflow(self):
        for _ in range(2):
            with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err:
                reuse.publish_reuse(
                    PUSH, lambda: WORKFLOW, lambda _, key: [RUN] if key == "workflow_runs" else successful_jobs()
                )
            self.assertEqual(out.getvalue(), "|pair|single|\n")
            self.assertIn("Merge queue run 41 covered 2 jobs", err.getvalue())

    def test_mixed_attempt_is_not_a_source_of_coverage(self):
        jobs = successful_jobs()
        jobs[0]["run_attempt"] = 1
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()):
            reuse.publish_reuse(PUSH, lambda: WORKFLOW, lambda _, key: [RUN] if key == "workflow_runs" else jobs)
        self.assertEqual(out.getvalue(), "")

    def test_invalid_plan_refuses_a_cache_writer_and_an_event_specific_test(self):
        for bad in (
            WORKFLOW.replace(
                "  writer:\n    runs-on: ubuntu-latest",
                "  writer:\n    runs-on: ubuntu-latest\n    needs: [changes]\n"
                "    if: ${{ !cancelled() && (github.event_name != 'push' || !contains(needs.changes.outputs.queue_reused, '|writer|')) }}",
            ),
            WORKFLOW.replace("run: cargo test -p extra", "env:\n          BASE: ${{ github.event.before }}\n        run: cargo test -p extra"),
        ):
            with self.assertRaises(ValueError):
                reuse.workflow_jobs(bad)

    def test_every_aggregate_accepts_only_its_proven_skips_on_push(self):
        text = reuse.WORKFLOW.read_text(encoding="utf-8")
        jobs = Parser(text).parse().get("jobs")
        candidates = reuse.workflow_jobs(text)
        checked = 0
        for job_id in jobs.keys():
            aggregate = Job(job_id, jobs.get(job_id))
            if reuse.expression(aggregate.cond) != "always()":
                continue
            needs = [node.value for node in aggregate.node.get("needs").items]
            parts = set(needs) & candidates.keys()
            if not parts:
                continue
            checked += 1
            self.assertIn("changes", needs, job_id)
            step, = aggregate.steps
            self.assertEqual(step.env.get("QUEUE_REUSED").value,
                             "${{ github.event_name == 'push' && needs.changes.outputs.queue_reused || '' }}")
            part_env = {
                re.fullmatch(r"\$\{\{\s*needs\.([a-z0-9-]+)\.result\s*\}\}", step.env.get(key).value)[1]: key
                for key in step.env.keys() if key != "QUEUE_REUSED"
            }
            self.assertEqual(set(part_env), set(needs))
            script = step.run.replace("${{ github.event_name }}", "push")
            results = dict.fromkeys(part_env.values(), "success")
            for state in ("skipped", "failure", "cancelled"):
                with self.subTest(aggregate=job_id, part="changes", state=state):
                    env = dict(os.environ, **results, QUEUE_REUSED="|changes|", GITHUB_EVENT_NAME="push")
                    env[part_env["changes"]] = state
                    proc = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True)
                    self.assertNotEqual(proc.returncode, 0, proc.stdout + proc.stderr)
            for part in parts:
                for state, proof, passes in (
                    ("skipped", f"|{part}|", True), ("skipped", f"|{part}-other|", False),
                    ("skipped", "", False), ("failure", f"|{part}|", False),
                    ("cancelled", f"|{part}|", False),
                ):
                    with self.subTest(aggregate=job_id, part=part, state=state, proof=proof):
                        env = dict(os.environ, **results, QUEUE_REUSED=proof, GITHUB_EVENT_NAME="push")
                        env[part_env[part]] = state
                        proc = subprocess.run(["bash", "-c", script], env=env, capture_output=True, text=True)
                        self.assertEqual(proc.returncode == 0, passes, proc.stdout + proc.stderr)
        self.assertGreaterEqual(checked, 10)


if __name__ == "__main__":
    unittest.main()
