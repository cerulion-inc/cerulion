# Collect fleet evidence from ROS launch tests

`cerulion fleet test` runs an existing test for each selected unit, model and
firmware case. This experimental command requires Unix, Python 3 and your
existing test environment. The CLI includes the collector. You do not need
a source checkout, a separate Python package or a different ROS middleware.
The optional release sequence and recovery adapters below require Python 3.9
or newer.

Use independent, isolated CI fixtures only. The command after `--` runs with
your permissions. Keep test processes in the group the runner starts. Do
not use this runner to control hardware.

Run `cerulion fleet collector-id` on the **same CLI build** used for testing.
It prints a JSON object with the `collector` SHA256 from the embedded Python
source. Compare it to `command.json` for a local `--inputs` run. This is
neither the executable hash nor proof of the origin of a saved run.

To pin an approved source tree before a run, use `fleet fingerprint` with
the same public input list, inventory, runtime ID and literal test arguments:

```sh
cerulion fleet fingerprint --inputs inputs.json --runtime-id "$RUNTIME_ID" \
    -- python3 -m pytest -q test_cell.py
```

On Unix with Python 3, this prints JSON containing `build_id` and `manifest`
(the contents expected in `command.json`). It never runs the test or opens an
existing qualification. Compare both fields against the later run in CI.
Pin the result independently, using a trusted checkout and the same CLI.
The fingerprint hashes inventory bytes without checking the inventory's
meaning. It cannot establish runtime identity, test success or approval.

## Receiving multiple releases

For the four-stage maintenance cycle, have the protected application gate
emit [approved records](../../docs/user-api.md#cerulion-fleet-seal-experimental).
For example, on each successful CI stage, with the job's own stage, execution
ordinal and independent requirements:

```python
with (passed / f"{stage}.json").open("x") as out:
    json.dump(dict(version=1, stage=stage, ordinal=ordinal, project_passed=True,
                   requirements=ci), out)
```

Run `cerulion fleet seal --exports staged/runs --approvals protected/passed --output protected/register.json`
once before transport. Do not construct records on the receiving desk.
This replaces the register loop below, not independent fixture recording,
application checks or protected CI storage.

For other stage sequences, after independent application checks and successful `fleet verify --release`,
seal each closed public export **before transport**. Stage ordinary files and
directories only. Omit ROS log pointers such as `latest` when preparing
the export, before verification. Never edit the producer archive. Every
export member is read for hashing; include only public material.

```python
import json
from ci_record import delivery_stage

# The producer supplies rows in execution order, with independent CI records.
stages = [
    delivery_stage(name, ordinal, exports / name, ci_by_stage[name],
                   same_build_as=required_prior_build.get(name))
    for ordinal, name in execution_order
]
with (protected / "register.json").open("x") as out:
    json.dump({"version": 1, "stages": stages}, out)
```

Use 1 to 128 unique names (1 to 64 lowercase ASCII letters, digits, underscores
or hyphens), increasing unsigned ordinals and globally unique run and job
IDs. For example, map rollback to reference and restored to proposal in
`required_prior_build` to require exact build equality. This does not prove
a deployed rollback. Protect the register and any original exports separately.
An export digest binds sorted names, file contents and directory structure,
not timestamps, owners or permissions. Repacking must preserve the tree.

At receipt, use [fleet receive](../../docs/user-api.md#cerulion-fleet-receive-experimental).
Keep all sources immutable. Rerun the same command for independent review;
a saved verdict alone is not an authorization.

## Connect an existing test

The runner adds `cerulion_fleet` to the test's Python import path and keeps
the existing ROS paths. Select your test fixture
with `FLEET_UNIT`, `FLEET_MODEL` and `FLEET_FIRMWARE`. In the test, after checking
the actual device response and confirming delivery, record one observation:

```python
from cerulion_fleet import record

record(unit=device.serial, model=device.model, firmware=device.version,
       status="pass", commands=len(trace.requests))
```

Use observed identifiers as strings. Do not copy the expected values from the
environment. For a withdrawal test, check the exact refusal and record
`status="refuse"` with zero commands. A failed assertion, nonzero process exit,
missing observation or wrong job cannot turn into a pass. A process that exits
zero without an observation is unverified. Call `record` once per test command.

On an unverified receipt, the collector saves `commands: null`. Treat
older unverified counts as unknown too, even when the number is zero.
Check the endpoint log for possible activity before starting a new run.
A timed-out operation may have completed on the device.

### Adapt a test that writes a JSON report

If the test already accepts environment variables for a station, session
and output file, use the embedded adapter. For example:

```python
from cerulion_fleet import run_json_test
from inspection_checks import verify_delivery

run_json_test(["launch_test", "test_bin.py"],
              unit_env="STATION", session_env="SESSION", report_env="BATCH_REPORT",
              session_field="session", identity_fields=("serial", "family", "version"),
              decisions_field="decisions", check=verify_delivery)
```

The three environment names must be distinct and unused. The adapter
passes the requested unit, a fresh job ID and an unused report path to the
command. It waits for a successful exit and checks the echoed session before
calling your function with the parsed report. Return `("pass", count)` or
`("refuse", 0)` only after checking the actual application result. Raise on
any discrepancy. The three identity fields must come from observations.
By default the report is saved as `<job>.json` in the job directory.
Set `report_dir` to an existing directory to collect reports elsewhere.

Omit `decisions_field` unless the report contains public labels suitable for
sharing. When configured, passing jobs must supply 1 to 64 ordered labels.
Each must match `[A-Za-z0-9_][A-Za-z0-9_.-]{0,63}`. Omit the field on refusals.
Direct callers can use `record(..., decisions=labels)` instead. Compare
like-for-like sample sequences: a change in the inputs or their order can
change the labels even when the policy stays the same.

To stop a passing test from silently changing the approved result, add
`expected_decisions` to a version 2 pass case in your **independently
reviewed** inventory:

```json
{"unit":"west","model":"lift","firmware":"3","expect":"pass",
 "expected_decisions":["adjust","review","ok","review","adjust"]}
```

Use the same order as the approved test inputs. The collector stops further
jobs for that unit on a mismatch. Other units can finish. A missing label
also blocks the case. The CLI reports positions starting at 1. Keep checking
the source measurements and endpoint; identical labels by themselves do
not establish which samples were tested.

When the report includes exact fixture inputs, pass a nonempty mapping
of public field names to approved JSON values as `expected_fields` to
`run_json_test`. For example, load a trusted, immutable reference supplied
by CI and include it in the declared inputs:

```python
approved = json.loads(Path("reference.json").read_text())
fields = approved[os.environ["FLEET_UNIT"]]
# Add expected_fields=fields to the call above.
```

An entry might be `{"source":"B","mount_mm":80,"samples":[-96,-95,-80,-65,-64]}`.
Use public names starting with an ASCII letter or underscore, then up to
63 letters, digits, dots, underscores or hyphens. The adapter checks only
those top-level fields before calling your application check. It compares
the full values in order for arrays, with no numeric tolerance or boolean
coercion. On a mismatch it leaves the job unverified and names the fields
and up to 64 differing positions per array in the job log. Keep calibration
and raw samples separate so compensating changes cannot cancel out. Never
derive this reference from the candidate's output or editable configuration.
This check relies on your test reporting actual observations.

### Check the endpoint before a positive test

Two simulator sessions can return identical readings even when a routing
change swaps their units. The expected inventory alone cannot detect this.
The optional [reference fixture](identified_test.py) runs inside the test
environment. Copy it alongside your test or put its directory on the test's
Python path. It is not part of the embedded collector.

```python
from identified_test import qualify

with simulator.connect() as session:
    qualify(session.identify, lambda: check_inspection(session))
```

Use one fixed session with bounded reads and no reconnect or failover.
The simulator's read-only identification call must return a dictionary
with a fresh echoed `challenge` and independently observed `unit`, `model`
and `firmware` strings. The session must stay bound to that endpoint until
the test finishes. If it disconnects, fail the test. Never copy expected
fields into the response. A fresh reply rules out an old cached response;
it does not authenticate the peer.

On an identity mismatch the example records the observed identity and
zero commands without calling the inspection. A missing or stale identity
raises an error. Let it fail the test. On a match, your inspection callback
checks delivery and behavior and returns `("pass", count)` or `("fail", count)`.
The helper records the result. Do not call `record` a second time. Keep
withdrawal tests separate: a wrong endpoint is never a verified refusal.

## Release handoff from CI

Use `--inputs` for CLI and Studio release verification. A test with only
`--build-id` supports coverage and resume but has no release manifest. Keep
the two digests distinct: CI identifies the full external build; the CLI
identifies the staged public inputs, inventory, command, runtime and collector.

1. Start in a new isolated folder. Put the approved inventory in
   `release/inventory.json`, create `release/reports/` and stage the public
   source and inputs list in `release/inputs/`. Include `ci-build.sha256` in
   that list. Write the external build's 64 lowercase hex characters to it
   without a newline. Compute that external digest before adding the file.
2. On a trusted copy of the approved inputs, call [ci_record.py](ci_record.py)
   before testing. Persist the plan under a fresh run ID in protected CI
   storage. Use the same pinned CLI, runtime, command and public files on
   the test runner. Do not prepare the plan from returned artifacts.

   ```python
   plan = ci_record.prepare(run_id, ci_build, inventory="release/inventory.json",
       inputs="release/inputs/inputs.json", runtime_id=runtime_id,
       command=["python3", "-B", "case.py"])
   ```

3. Run from `release/inputs` with a trusted fixture. At its entry, capture
   `ci_record.assignment(run_id)` once per job in a separate CI event stream.
   Use the CI run ID supplied by the runner. The event records job, requested
   unit, model and firmware. Independently observe the station and write its
   public report to `../reports/<FLEET_JOB>.json` before reporting success.
   Keep source, run records and launch events immutable. Never infer an
   assignment from a saved receipt.

   ```sh
   cerulion fleet test --inputs inputs.json --inventory ../inventory.json \
     --run-id "$RUN_ID" --runtime-id "$RUNTIME_ID" --out ../qualification \
     -- python3 -B case.py
   ```

4. Require successful collection, shutdown and project checks. Preserve
   incomplete attempts separately. Prepare the independent expected field
   mappings, version and cases described in [the API](../../docs/user-api.md#cerulion-fleet-verify-experimental),
   omitting the four plan fields and each case's job. Call
   `ci_record.requirements(plan, expected, events)` and save its JSON as
   `trusted/ci.json` outside the release. Retain the plan and full CI build
   record separately. Use your CI system's authenticated artifact store to
   protect these records. The example neither signs nor authenticates files.
5. From the parent of `release/`, run
   `cerulion fleet verify --release release --requirements trusted/ci.json --json`.
   Only exit 0 verifies the saved evidence. In Studio inspect the release
   folder and choose **Verify release against CI…** with the independent
   trusted folder. Neither check authorizes deployment.

## Run and recover

Use a reviewed version 2 inventory independent of your driver settings. Each
entry in `pairs` names a `unit`, `model`, `firmware` and `expect` value. Keep a
separate entry for each installed unit, even for identical models. CI supplies
a fresh run ID and a SHA256 build ID covering the application, driver, profile,
test fixtures, configuration and environment. Use immutable inputs and keep
the complete output directory private to this job.

```sh
cerulion fleet test --run-id "$RUN_ID" --build-id "$BUILD_ID" \
  -- python3 -m pytest -q test_station.py
```

For local qualification or a release handoff, declare public inputs instead of supplying
`--build-id`. For example, save this list as `inputs.json`:

```json
["test_station.py", "fixture.json", "policy.txt"]
```

```sh
cerulion fleet test --inputs inputs.json --runtime-id "$RUNTIME_ID" \
  -- python3 -m pytest -q test_station.py
```

Supply a nonsecret identity for the pinned runtime, such as a container
digest. List each public source or fixture file once, relative to the list.
Use ordinary files only. Never include secrets, links, hidden paths,
directories, parent traversal, globs or commands. The runner reads only the
named inputs. It includes the inventory automatically.

The local build ID is a SHA256 digest of the inventory bytes, declared
file names and contents, runtime ID, test arguments and embedded collector.
Keep the inputs immutable for the whole run. The runner prints the IDs,
generates a random run ID unless you supply `--run-id`, and loads the
original ID on resume. Resume rejects changed inputs or a switch between
local and CI IDs before starting tests. A changed file requires a fresh
run. This check covers only declared dependencies. It cannot verify the
runtime identity you supply or authenticate the snapshot.

For `--inputs` on a fresh bind mount, stage the inventory, input list and
declared files on local storage inside CI before qualification. Run the
tests against these stable copies. A change to file metadata such as
`ctime` during testing blocks publication even if the hashes match.
Inspect the inputs and start a fresh run in a new directory after drift.

The defaults are `--inventory fleet.json` and `--out qualification` relative
to the current directory. A fresh run requires a new output directory.
To run a subset, add one or more `--unit NAME` options before `--`.
The whole inventory is still checked, so missing cases return nonzero.

By default the runner starts one case at a time. When each simulated station
has independent CI fixtures, set `--jobs` to an integer from 1 to 32:

```sh
cerulion fleet test --run-id "$RUN_ID" --build-id "$BUILD_ID" --jobs 2 \
  -- python3 -m pytest -q test_station.py
```

This runs at most two different units at once. Cases for a single unit run
one at a time in inventory order. A free slot can take the next eligible
case while another unit is still running. The test must isolate its own
ROS traffic, ports and files. Commands share the working directory. The
runner does not assign ROS domains, choose middleware or infer concurrency
from the environment. Keep the default if fixtures share resources.

When `ROS_LOG_DIR` is unset or empty, each command gets its own `ros-logs`
directory beside its `test.log`. The runner creates the directory and sets
`ROS_LOG_DIR` to its absolute path. Nested ROS logs and the `latest` link
can stay in place when you resume. If you supply a nonempty `ROS_LOG_DIR`,
the runner passes it through unchanged. Use a wrapper to give concurrent
launches separate paths under that directory, or run one case at a time.

Each case gets 300 seconds by default. To change the deadline, pass
`--timeout-seconds N` before `--` with an integer from 1 to 86400. On timeout
the runner sends SIGTERM to the test process group, then SIGKILL after a
short grace period. The job's `test.log` records the timeout, `exit.json`
contains 124 and the receipt is unverified, even for a late pass.

Keep the entire output directory. The runner saves each request before
launch and each completed job's `receipt.json` before reusing that slot.
Each invocation appends new receipts in inventory order, regardless of
finish order. The private job receipts retain the observations. Until
validation finishes, the aggregate marks new successful cases `unverified`
and keeps failure diagnostics. The runner validates a private candidate,
rechecks declared inputs and commits by atomically replacing
`fleet-results.json`. A forced kill can leave the aggregate behind the
individual job files. The checker refuses snapshots with a sibling
`.in-progress` marker, even if all the receipts look complete.
If it remains after the runner stops, inspect the job logs and start a fresh
run, even if every job that started has a receipt.

If the only gaps are cases that never started, repeat the original command with
`--resume` before `--` and no unit filter. Keep the inventory, run ID, build
ID and test command unchanged. For a local run keep `--inputs` and
`--runtime-id` instead of supplying a build ID. Only missing cases run.

When a case fails or has no verified observation, the runner skips later
cases for that unit. Other selected units finish independently. It never
retries a case. For a failed, unverified or interrupted job, inspect the
job's `test.log` and correct the cause. Start a fresh run with a new run ID
and output directory. Resume refuses unresolved attempts, missing receipts
or disagreement between the job files and aggregate.

The output directory contains `fleet.json`, `fleet-run.json` and
`fleet-results.json`. They describe this CI run, not subsequent edits.
To check the saved snapshot without running tests:

```sh
cerulion fleet check --inventory qualification/fleet.json \
  --evidence qualification/fleet-results.json --run-id "$RUN_ID" --build-id "$BUILD_ID"
```

The tool trusts the CI environment and test observations. It cannot authenticate
copied files, infer which build a station runs, or validate your test oracle.

For release handoffs use `fleet verify --release DIR --requirements FILE`.
Keep the separate CI record outside DIR. Supply both inventories, including
DIR/inventory.json, and keep DIR/inputs and DIR/reports free of extra files.
A successful snapshot check alone does not verify the release order.

If CI publishes a separate release inventory, supply it with `--inventory`
to check both copies against the independent digest.

For a saved local v2 run with public JSON reports, use
[`fleet verify`](../../docs/user-api.md#cerulion-fleet-verify-experimental)
to check the declared files and reconcile each job with independent CI
requirements. Save the run, build and job assignments in trusted CI while
collecting. Keep application assertions in the adapter.

## Diagnose a change between two local runs

Keep a passing `--inputs` directory as `last-good`. Compare a later run
without rebuilding or rerunning either test:

```sh
cerulion fleet diff --baseline last-good --candidate qualification --json
```

Keep `command.json` alongside the three snapshot files in each directory.
Use distinct run IDs. Copies of the same run are rejected. On a fresh
mount, changed filesystem metadata alone leaves the file list unchanged,
but mount paths in test arguments or compiled bytes can cause differences.
The comparison lists changed file names, other changed inputs and cases
whose outcomes differ. A change from `verified` to `verified_refusal`
means the unit now correctly refuses the request without commands.
For matching passing cases, `decision_changes` reports changes to opt-in
labels independently of qualification. A missing sequence on one side is
shown as `not recorded`. A recovery must match the baseline's recorded
decisions as well as its build and qualification.
An absent case left the inventory; a missing
case still needs a receipt. Inspect failed or unverified jobs in the
candidate logs. Exit 0 means the saved candidate verified, 1 means blocked
with a report, and 2 means the comparison was invalid. These differences
cannot identify a cause or qualify the current workspace.

## Hand a recovery to a second engineer

The optional [Python example](recovery_handoff.py) uses a CLI that supports
`fleet diff --recovery`. It runs on trusted CI artifacts only. It is not
embedded in the CLI or an approval to deploy.

Create a new folder with `evidence/baseline/qualification`,
`evidence/candidate/qualification` and `evidence/recovery/qualification`.
Stage the corresponding project logs, inputs and trace records under each
run. Include only reviewed, nonsecret files. Use immutable ordinary files
and no links. Do not run scripts from the attachment.

Provide two functions from your trusted project:

- `check_ci(evidence)` checks the original CI exits, input hashes and
  run identities against your release records. Raise on any discrepancy.
  Return relative file names under `evidence` for the reviewer to open.
- `verify(qualification, run_id)` checks actual endpoint traces for that
  run, including the application outcome. Return a dictionary keyed by
  the requested (unit, model, firmware). Each value is an
  `Observation(unit, model, firmware, commands, status)` from the trace.
  If a job recorded public decisions, also pass `decisions=tuple(labels)`
  from the independent trace. A missing or different sequence blocks handoff.
  Never substitute the requested identity, receipt or a default zero.

```python
from recovery_handoff import handoff

# CI: publish the folder only on success. Save the digest separately in CI.
pin = handoff(folder, verify=verify, check_ci=check_ci)

# Recipient: use the trusted CI digest and trusted local tools.
handoff(copy, verify=verify, check_ci=check_ci, expected_digest=pin)
```

The first call creates `REVIEW.md` at the folder root. The evidence digest
includes directory names, even for empty directories. Preserve them during
transport. The second call checks the evidence digest, repeats the CLI
and project checks, and requires
byte-identical Markdown. Keep the files together when copying. Require a
trusted pin before starting recipient verification. A digest inside an
untrusted copy cannot authenticate it. Record the cause, decision and
remaining risks separately. Later workspace edits require fresh CI.

For several incidents, call `review_queue(root, pins, verify=verify, check_ci=check_ci)`.
Use a nonempty, independently supplied mapping of ticket labels to distinct
CI digests. Place each complete attachment under `root/<label>/`. Read the
ticket list from CI, never from the directories that happened to arrive.
Parse that list strictly and reject duplicate keys. Use ordinary, unlinked
directories and the same trusted tools used to generate the reports.

Each returned entry contains either `comparison` and `report` (a relative
path to the reproduced Markdown), or only `blocked` with the error.
A malformed list or unexpected verifier error can abort the call. Fail
the batch if the call raises or any entry is blocked. Never use a report
from a blocked entry. Decide separately whether to accept each recovery.

## Prevent an omitted unit from changing the release requirements

Supply `--inventory` from an independently reviewed CI artifact and keep
it immutable. If the application also carries a proposed inventory, compare
it before any test starts. The optional [requirements example](requirements_check.py)
checks version 2 unit, model, firmware and expected outcome, allowing only
order and formatting differences:

```python
from requirements_check import check_inventory

check_inventory(approved_inventory, staged_inventory)
```

Stop on any exception. Run the collector with the approved copy, including
on resume. Compare archived inventories with that same approved file before
acceptance. The check cannot discover missing robots if both inventories
come from the same incomplete list. Physical identity, protocol validation
and the original CI verdict remain independent checks.

### Review a correction and a rollback rehearsal

The optional [sequence adapter](release_sequence.py) requires Python 3.9 or
newer. It checks five completed local CI releases in order:
`reference`, `submitted`, `proposal`, `rollback`
and `restored`. Each folder uses the `fleet verify --release` layout.
Only the submitted stage must return a blocked report. Every stage must
cover all assigned jobs without release-wide errors. A changed inventory,
CLI error, timeout or unresolved run cannot stand in for a completed rejection.

Use a trusted process outside the evidence tree. At collection, retain a
`Stage` per label containing the increasing CI ordinal, actual run and build,
assigned jobs and `fingerprint(folder)`. Keep those records and one
`<label>.json` requirements file per stage in trusted CI storage. Never
regenerate the trusted pins from a copy under review. A fingerprint alone
does not authenticate the producer. Preserve empty directories too. Both
recovery adapters now include them in the digest. Replace older file-only
pins at the trusted producer before transport.

```python
from release_sequence import review_sequence

note = review_sequence(evidence, requirements_directory, stage_records,
                       check_project=check_project, cli=installed_cli)
```

Supply your own trusted `check_project(evidence, results)`. Check the
actual reason for the submitted rejection, closed CI attempts, domain
observations and the active files against the restored inputs. Return
exactly `True` only when every stage meets that contract. A blocked report
alone cannot establish the expected cause. The adapter refuses repeated
jobs, repeated runs, incorrect order, a different rollback or restoration
build and changed evidence. It returns Markdown for the reviewer. It never
changes a workspace or deploys a release.

For a submitted test that recorded `fail` and exited zero, retain the vendor
report, request, exit, result and both receipts. The adapter checks that
they describe the same job and observation. The project check must still
confirm the failure against independent traces.

If a submitted launch exited before producing an observation, pass
`submitted_exits={job_id: exit_code}` to `review_sequence` for all such
jobs. Get these values from an independent CI supervisor. Use only known
application exits from 1 through 123. The helper checks each job request,
exit and unverified receipt against the aggregate. It requires absent result
and vendor files for these jobs. Do not list observed failures. Missing
reports alone are insufficient. Keep the project check: confirm the reason
for the exit and reconcile device activity against independent traces.

### Check the active copy as part of recovery

Use `review_workspace` in place of `review_sequence` when CI has an
independent copy of the active files. Supply a dedicated directory with
`inputs.json` and exactly the declared input tree. Keep the active
inventory separate. Pass a trusted JSON file mapping stage names to the
five fields of each `Stage`: `ordinal`, `run_id`, `build_id`, `jobs` (an
array), and `digest`. Create this file at the producer before transport.
Use a dedicated requirements directory with just the five stage JSON
files. This stricter adapter rejects nonempty collector lock files and
undeclared vendor fields. The project callback must check its own files,
including any missing or unexpected trace folders.

```python
from release_sequence import review_workspace

note = review_workspace(
    evidence, requirements_directory, producer_records,
    active_inputs=staged_app, active_inventory=active_inventory,
    check_project=check_project, submitted_exits=supervisor_exits,
    cli=installed_cli,
)
```

The adapter compares the active tree and inventory to the verified
restoration, runs the mandatory project check and checks the active copy
again. It adds the affected units from the submitted checks to the note
when available. If the active copy differs, look for changed or missing
input names and missing approved targets in the same diagnostic. Each
list shows up to eight entries. A mismatch still blocks review even if
the inventory cannot be decoded. Stop on any exception. Keep inputs, records and exports
immutable throughout review. The comparison covers those copies only.
It cannot determine which software is running on a station.

### Prepare a separate rehearsal copy

When the active files differ, keep the original on hold. To prepare a
new local copy, give `prepare_recovery` the three top-level names for the
evidence directory, active inputs directory and active inventory file.
Keep the original immutable, use a private destination parent with no
other writers and supply the same independent CI records as for review.

```python
from release_sequence import prepare_recovery

audit = prepare_recovery(
    original, new_directory, requirements_directory, producer_records,
    evidence="runs", active_inputs="app", active_inventory="approved.json",
    check_project=check_project, submitted_exits=supervisor_exits,
    cli=installed_cli,
)
```

The callback receives the **new** evidence directory and verified stage
results. Check that copy against your trusted project evidence. The adapter
creates an owner-writable private copy even for read-only sources, leaves
source permissions intact, changes only existing active files from
`restored`, performs the workspace review and compares both trees with
the expected file hashes and directory lists. It refuses existing
destinations, links and input membership changes. Use the copy only after
the function returns the file count, changed file hashes and review note.
Keep the audit separately. A leftover directory after interruption is
unverified. File permissions, running software and deployment are outside
the comparison.
