# Fleet qualification invariants

Read with the experimental commands in [the user API](../user-api.md).

## cerulion_cli

- `fleet check` is offline, exempt from telemetry and login. `fleet_check_cli_test` pins model-only v1 and per-unit v2 JSON, human output and exit codes.
- `fleet diff` compares saved local v2 runs offline. `fleet_diff_cli_test` pins changed cases and names, blocked reports (1) and invalid comparisons without reports (2).
- Unverified counts are unknown. Save null, accept historic integers without treating them as evidence, and require an unsigned integer for every other status. A lost reply does not prove no command was sent.
- `fleet prepare` joins protected fixture events to the approved prelaunch plan. Keep raw logs and unapproved fields out of the export. No implicit project approval.
- `fleet seal` is producer-only. Require four independent project-approved CI records, verify closed exports, publish outside both sources without replacement. Never infer approval from the delivery.
- `fleet receive` is read-only. Keep the delivery verdict separate from verified vault selection. Check only immutable public exports, including whole-tree pins, against an independent register. Never follow links or execute evidence. With active paths require the four ordered stages, both build relationships, separate paths and no vault. Check active files against restoration. After full verification compare proposal with rollback using their own CI decisions, even when other runs share those builds.
- `fleet verify` is offline. Keep `--release` mutually exclusive with individual evidence paths and require an external CI record. Bind any separate release inventory with `--inventory`. Keep CI requirements separate from the reviewed archive. `fleet_verify_cli_test` pins redaction, job bindings, default and external reports, and exits 0/1/2.
- Only `fleet diff --recovery` adds a third run. Keep receipt claims distinct from device traces and the recovery verdict distinct from candidate coverage.
- `fleet fingerprint` uses the same declared inputs as collection. It must never execute the supplied argv or create a qualification.
- Keep `fleet collector-id` offline and bound to the exact source sent to Python.
- `fleet test` runs only explicit argv after `--`. Keep the collector embedded and isolated, the checker pinned to the same binary, and ROS import paths available to the test. Bound each process group, checkpoint each receipt before reusing its slot and refuse unresolved attempts. Only explicit `--jobs` can overlap independent units. Serialize each unit and append receipts in inventory order. `fleet_test_cli_test` covers concurrency, deadlines and interruption.
- Default an unset or empty `ROS_LOG_DIR` to each attempt's own `ros-logs` directory. Require explicit log paths outside the snapshot.
- Keep CI IDs and local `--inputs` identities distinct on resume. Stage the final check privately and recheck declared inputs before replacing the aggregate. Pending successes stay unverified in copies. Refuse sibling `.in-progress` markers before and after offline checks.

## cerulion_cli_engine

- `fleet::collector` owns the embedded Python sources, their isolated launcher and the collector digest. Hosts pass the checker executable explicitly. The CLI uses exec to preserve signal handling and exit status.

- `fleet::check` reads only the named snapshots. Match versions exactly. V1 keys on model and firmware, v2 also requires unit. Preserve inventory order and let any bad job block coverage, including a reused job across units.
- `fleet::diff` shares the checker. Verify both saved identities against the collector's canonical JSON. Read only fixed regular snapshot files, never declared paths or commands.
- `fleet::verify` shares the v2 snapshot reader. Strict release mode requires a separate CI record, complete inputs and both inventories. Check both the snapshot and any separate inventory against the independent CI digest. Open only pinned public inputs, fixed job members and session reports without following links. Never expose observed values or execute archive code.
- A recovery must verify the baseline build in a distinct run. Join by expected unit, model and firmware. Never turn an unverified command count into evidence of zero commands.
- An unverified unit can have a completed job awaiting validation. Direct operators to inspect the log and reconcile attempts before deciding on another run.
- Separate-file verification also requires external CI pins. A mapped CI decision array and an inventory reference must agree; never infer the reference from a receipt.
