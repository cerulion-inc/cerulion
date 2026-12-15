# Fleet qualification invariants

Read with the experimental commands in [the user API](../user-api.md).

## cerulion_cli

- `fleet check` is offline, exempt from telemetry and login. `fleet_check_cli_test` pins model-only v1 and per-unit v2 JSON, human output and exit codes.
- Unverified counts are unknown. Save null, accept historic integers without treating them as evidence, and require an unsigned integer for every other status. A lost reply does not prove no command was sent.

## cerulion_cli_engine

- `fleet::check` reads only the named snapshots. Match versions exactly. V1 keys on model and firmware, v2 also requires unit. Preserve inventory order and let any bad job block coverage, including a reused job across units.
- An unverified unit can have a completed job awaiting validation. Direct operators to inspect the log and reconcile attempts before deciding on another run.
