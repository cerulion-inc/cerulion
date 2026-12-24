# cerulion_bagd - agent notes

`bagd` drains listener-less data taps and trace rings to one finalized MCAP per run.
Only ignored firehose benches measure high-rate loss.

## Invariants

- Inspect by rank and local index. Partial proof never permits replay.
- Exclude `/bagd/status` until reap; conflict: `--status-period-ms 0`. Display: no I/O.
- Both `room == 0` drain arms wait, never evict. Topic SHM depth sets the loss boundary.
- Drain always copies payloads into the MCAP chunk arena. Taps arm at any
  `subscriber_max_borrowed_samples >= 1`.
- `bagd` closes chunks at the size cap or `CHUNK_TIME_FLOOR_MS`, whichever
  comes first. `cerulion_bag` stays clock-free.
- Per-tap staging is bounded (`RECORDING_TAP_STAGING_MAX_BYTES`); hitting it
  STOPS that tap's drain for the pass (counted in
  `TopicHealth::staging_full_passes`) - never blocks other taps, never evicts.
  One exception: a deferred attach tap that has not yet learned a schema and
  whose staging is full of headerless frames keeps draining, and drops each
  further headerless frame it receives (counted in `frames_lost`), so a valid
  frame queued behind them can still be read and the channel gets its real
  schema. Bounded memory plus the correct schema for valid frames beats
  recording bytes that carry no schema.
- `dropped_unwritten` has exactly ONE producer: the dead-writer hand-off.
  Keep the loss vocabulary disjoint (see the dossier).
- Count gaps once.
- Coverage is factual: `enumerated` records the OUTCOME of scanning, never
  intent; `is_incomplete()` (not `gap_count()`) escalates the terminal line;
  an `Option` coverage field left `None` means NO CLAIM, never failure.
- Resolve via non-waiting netd `query_*_no_respawn` over `connect_existing`.
  Rehash each served doc against the wire before naming a channel.
  Record `Unresolved` on mismatch.
- Code that cannot distinguish `cerulion bag record` from `cerulion bagd`
  names NO flag: their schema-wait/settle flags differ.

## Testing

- `cargo test -p cerulion_bagd -- --test-threads=1`: serial for the global panic hook, not SHM. Each transport is isolated.
- Wait for `topic_subscriber_count`, never sleep. Data-only taps have no backfill.
- Assert verdicts and frame-set relations, not timing. Wait only on conditions with a seconds-scale limit.

## Gotchas

- Topic ENUMERATION stays OFF the drive loop (`discovery_scan::DiscoveryScanner`; the loop
  takes an O(1) snapshot) and is EVENT-driven, never timed: the worker blocks on a kernel
  watch of the iceoryx2 service directory (`service_dir_watch`, inotify/kqueue) and walks
  only on a change, so an idle machine runs ZERO walks. An inline walk starves the drain;
  a cadence burns a core. The recorder detects worker exit or heartbeat loss
  and counts each interruption once in the bag's enumeration failures.
- Live discovery defaults ON only for `--topics-json` and `--run`; OFF for
  `--topic`/`--all`/`--regex` and `BagdConfig::new`. `graph run --record` builds bagd's argv
  itself: retune with `CERULION_RECORD_DISCOVERY=off` / `CERULION_RECORD_DISCOVERY_SETTLE_MS`.
- The settle window is a WALL, not a scan count: creation is held until `DISCOVERY_SETTLE_MIN` passes with nothing new found, AND the worker owes no walk (`walk_pending`: baseline, a change's walk and tail, a broken watch's hand-over); an arm-time find does NOT start it.
- Bag creation is held for max(discovery settle, schema wait) - measure it from
  `BagdSummary::channel_set_closed_after`, never the bag file's appearance (reads short).
- Both record paths run on the default `iox2_` namespace: discovery also taps
  co-tenant topics; the only bounds are `DISCOVERY_MAX_TAPS` + the env switch.
- MULTI-PROCESS trace rings ride `!no_rings`, not `record` (single-process ones ride
  `--record`); either way read `run.json`/`trace_rings`, never infer one from the run shape.
- Mid-run attach uses `open_at_live`; from-start uses `open` on every state ring and refuses lapped rings.
  Departure rings (`rank == u32::MAX`) pass through without a head gate.
- Stall exclusions affect raises only. Keep liveness, frames and recovery.
- Only a cooldown refusal schedules one stall retry per subject on the recorder clock.
  Apply clears first to cancel retries. Keep the monitor's verdict time. Continuous stalls never repeat.
Read docs/internals/recording.md before editing drain pacing, discovery/settle, coverage or binding.
