# CLI engine behavior

- Hold `WorkspaceLock` through check and write. Read acquisition creates nothing and rejects same-thread write re-entry. Reject symlinked state dirs. Only the write entry point updates tracked ignore rules.
- Validate rank ownership before assembly. Flashback verifies proven steps and names an unproven last step. Replay steering uses the feed's skip. Keep absolute recorder I/O paths separate from displayed spelling.
- Refuse network-disabled sessions before lookup or spawn. Keep argv literal. Apply producer scope before ports and release after them. Hold declared ingress demands from before GO; refuse schema, QoS, or writer mismatches.
- Pin observer source, hash, and channel. Busy or unread means unknown. On re-demand recheck identity, and preserve trust and route latches across reconnects.
- Merge account/LAN results only on robot ID and key. Keep account identity distinct from pairing account identity. Finish registration checks before persisting and commit `device-chain.json` last. No browser from refresh or renewal.
- Parse node metadata through `node_metadata::parse_node_metadata`. Do not infer ABI compatibility from the compiler. On Android try triple/profile before profile and refuse viz before connection or spawn.
- Use `syn` spans to edit nodes. Parse Rust integer literals with `LitInt::base10_parse` or `parse_int_literal`. Guard non-finite values, length bounds, and integer widening beyond 2^53.
- Derive distinct fixed-width iceoryx2 prefixes from `Config::global_config().clone()`. Handle interruptions through `child_signals` for foreign child processes; bound consecutive wait errors without sleep-retry.

Run `replay_engine_test`, `graph_profile_iox2_test`, `topic_observer_iox2_test`, `topic_type_iox2_test`, and `account_robot_access_e2e_test` separately with `-- --test-threads=1`. Build `test_node_macro_period_cdylib` and `test_node_macro_data_trigger_cdylib` before replay tests. Use `test_env::env_lock` in lib tests.

Read [CLI internals](../../docs/internals/cli.md), [fleet rules](../../docs/internals/fleet.md), and [Flashback](../../docs/flashback.md) for the affected path. After changing the raw FFI scaffold, regenerate its fixture via `dump_raw_ffi_emit`.
