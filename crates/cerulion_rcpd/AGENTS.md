# RCP daemon behavior

- Apply producer scope to graph, state, journal, and external eyes. Cached private state stays private. Stdio is MCP only; log to stderr.
- Deny undeclared tools before graph dispatch. Expose only declared tools and the permitted built-ins. An operator-only clear policy unlists clear under RCP 1 and refuses startup under RCP 2. Refuse RCP 2 mutating manifest tools before journal admission.
- Keep the hash-chain receipt for admitted calls even after cancellation. Sync intent before publishing reversible or irreversible calls. Recheck the latch before a gated send; cancellation drops gated calls, never e-stop or reads.
- E-stop closes the latch before any await, uses the urgent queue, and never waits on `call_lock`. Serialize latch persistence and queue admission under `latch_io` without awaiting. When engage overtakes clear, leave the latch closed and report `estop_overtaken`. An unreadable latch counts as present. RCP 1 clear writes intent before removing the file; a failed removal leaves the latch closed. RCP 2 creates its file after taking `ReceiptLock` and never deletes it on clear.
- Parse the RCP version once, before opening the manifest, transport, or locks. Advertise the selected version at initialize.
- Confirm a simulated RCP 2 Body against all compiled fixture, URDF, and asset pins. Only daemon launch builds the Body. Do not let evidence verification parse an unrelated Body or treat a dangling default link as missing.
- Run eyes outside the call path. Drop replay asks before intake and receipt answers before publication. Keys go only in authorization headers.

Run `rcp_switch_test` alone with `-- --test-threads=1`; it uses the process-global manager. Other process-spawning tests use unique topics. `eye_graph_test` needs one subscriber installation per binary. See [RCP behavior](../../docs/rcp.md) and the MCP oracles in `tools_test`.
