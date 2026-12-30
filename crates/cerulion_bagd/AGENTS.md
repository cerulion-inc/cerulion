# Recorder behavior

- Grade proof by rank and local index. Partial proof never permits replay. Read `run.json` for trace rings, not launch shape. A from-start attach refuses a lapped ring; a mid-run attach starts live. Departure rings have no head gate.
- When a tap fills, stop its drain for the pass without blocking other taps or evicting data. The exception is schema-less deferred taps, which drop and count headerless frames at capacity. Keep loss categories disjoint and count each gap once. `dropped_unwritten` belongs only to dead-writer hand-off.
- Keep enumeration off the drain loop. The scanner watches directory changes; an idle recorder does no directory walks. Count worker loss once per interruption. Coverage records the scan outcome, and `None` means no claim. Use `is_incomplete()` for the final verdict.
- Bind schemas with a non-waiting, existing netd connection. Rehash the doc before naming a channel; mismatch is `Unresolved`. Regrade on late channel registration. Only finalization writes placeholders.
- Exclude `/bagd/status` until reap. For a conflict, disable it with `--status-period-ms 0` on `bagd`. Do not carry `bagd` flags over to `bag record`.
- A cooldown refusal can schedule one stall retry per subject. Apply clears first and keep the verdict time. Continuous stalls must not repeat; exclusions affect raises only.

Run `cargo test -p cerulion_bagd -- --test-threads=1` for the global panic hook. Wait for subscriber count with a deadline instead of sleeping. Assert verdicts and delivered frame sets, not elapsed time. Read [recording internals](../../docs/internals/recording.md) for drain, settle, and coverage.
