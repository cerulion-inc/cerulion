# cerulion_rcpd - agent notes

Robot Context Protocol MCP daemon (stdio, bearer-token streamable HTTP) serving
`robot://graph`, `robot://state/{name}` and tools. User ref: docs/rcp.md.

## Invariants
- Remote graph/state, journals and eyes respect producer scope and lease; cached private state stays private. Journal admission survives cancellation; e-stop operations stay independent.
- `CERULION_RCP` read once in `main` into `Rcp` (unset/`1`=`V1`, `2`=`V2`, else 1 stderr line, exit 2 before manifest/transport/lock). `ToolHost` owns it; `initialize` reports `capabilities.experimental["cerulion.rcp"]`.
- Deny by default: callable tools are manifest `tools`, `estop`, and `estop_clear` under `limits.estop_clear: agent`. Other names receipt `denied`, never reach the graph. Built-ins cannot be declared.
- RCP 2 serves one parsed Body via `robot://body` and `describe_robot`; mutating manifest tools are denied before the journal.
- RCP 2 confirms a sim Body only by the compiled fixture digest (a `__pycache__` refuses), URDF pin and each `assets.lock` pin, on parsed and fetched bytes. Bless: `UPDATE_RELEASE_FIXTURES=1 cargo test -p cerulion_rcpd --lib so101_release_list_matches_workspace`.
- Only daemon launch builds the Body; `jev`/`--verify-bag` use `RcpManifest::load_settings` (Body unread, `driver` topics checked). A default Body file is present by `symlink_metadata` (dangling link refuses).
- Every looked-up call receipts in the `cerud` chain; `reversible`/`irreversible` write a synced `intent` before publishing and refuse while e-stopped.
- Latch: `AtomicBool` shared with journal (re-checked before latch-gated send); file `<receipts>.estop` starts daemon latched. Under RCP 2 `ensure_latch_file` creates it after `ReceiptLock::acquire`; `estop_clear` never deletes it.
- `estop` closes the latch before anything that can await, publishes on the urgent queue, never waits on `call_lock`.
- `estop_clear` reads `engages`, takes `call_lock`, then inside `latch_io` (std mutex, no await/log inside) refuses (`estop_overtaken`) if `engages` moved, else writes `intent`, deletes the file (RCP 1 only) and opens the latch; then journals a latch-gated frame so a racing `estop` stays last. `estop` re-closes latch, writes file + `intent`, queues urgent inside `latch_io`. Undeletable file keeps latch closed (`clear_failed`); unreadable file at start counts as present.
- Journal `gate` reads the latch, then drops a latch-gated request whose caller left; estop/read frames always publish.
- `limits.estop_clear: operator` unlists/refuses `estop_clear` (`estop_clear_disabled`, `denied`; `ToolHost::with_estop_clear`, default `agent`); under RCP 2 it refuses to start.
- `limits.irreversible: refuse` fails the load; `allow` (default) adds `destructiveHint: true`, a `(safety class: irreversible)` suffix and `safety_class` in results; receipts carry the tool name.
- In stdio mode stdout carries only MCP; logs go to stderr.
- RCP 2 arm tools: typed driver frames (`driver` refuses `tools`); urgent `hold`/`estop` skip `call_lock`; `estop` keeps `estopped` (remoted). rmcp runs handlers after `notifications/cancelled`: the gate reads `Cancel` (not `estop`) and a clear's `Stops` snapshot at dispatch; clears open on a durable ack only.
- Jev eye (`src/eye/`) runs on `rcp-eye` only under `eyes.jev`; a failed `EyeHost::spawn` leaves the daemon serving. Receipts share the log lock with `estop`. Replay asks drop first, then `EyeCore::intake`/`admit` before receipt/network; answers receipt `eye.jev` before publishing. `Look` has no `Default`/`bool`; the key goes only in `Authorization`.

## Testing

- In-process tests use `init_for_test` SHM roots and unique topics; `binary_smoke_test.rs`/`rcp_switch_test.rs` spawn the binary on the default root; `rcp_switch_test.rs` is `#[serial]` (stand-in graph on the global manager).
- `eye_*_test.rs` use a local stand-in route (no key, no network); `eye_graph_test.rs` installs the log subscriber, so one test per binary.
- `tools_test.rs` plays `tests/oracle/` over MCP; `rcp_switch_test.rs`: `CERULION_RCP`, RCP 2 latch, Body.
