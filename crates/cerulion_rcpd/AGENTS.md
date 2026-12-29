# cerulion_rcpd - agent notes

Robot Context Protocol MCP daemon (stdio, bearer-token streamable HTTP) serving
`robot://graph`, `robot://state/{name}` and tools. User ref: docs/rcp.md.

## Invariants
- Remote graph/state, journals and external eyes respect producer scope; cached private state stays private. Journal admission survives cancellation through the answer; e-stop operations stay independent.
- `CERULION_RCP` read once in `main` into `Rcp` (unset/`1`=`V1`, `2`=`V2`, else 1 stderr line, exit 2 before manifest/transport/lock). `ToolHost` owns it (`RcpServer::with_tools` inherits); `initialize` reports `capabilities.experimental["cerulion.rcp"]`.
- Deny by default: callable tools are manifest `tools`, `estop`, and `estop_clear` under `limits.estop_clear: agent`. Other names receipt `denied`, never reach the graph. Built-ins cannot be declared.
- RCP 2 serves one parsed Body via `robot://body` and `describe_robot`; mutating manifest tools are denied before the journal.
- RCP 2 confirms a sim Body only by the compiled fixture digest (a `__pycache__` refuses), URDF pin and each `assets.lock` pin, on parsed and fetched bytes. Bless: `UPDATE_RELEASE_FIXTURES=1 cargo test -p cerulion_rcpd --lib so101_release_list_matches_workspace`.
- Only daemon launch builds the Body; `jev`/`--verify-bag` use `RcpManifest::load_settings` (RCP 2-only keys unread). A default Body file is present by `symlink_metadata` (dangling link refuses).
- Every call passing lookup receipts in the `cerud` hash chain; `reversible`/`irreversible` writes a synced `intent` before publishing and refuses while e-stopped.
- Latch: `AtomicBool` shared with journal (re-checked before latch-gated send); file `<receipts>.estop` starts daemon latched. Under RCP 2, `ensure_latch_file` creates it after `ReceiptLock::acquire` and `estop_clear` never deletes it.
- `estop` closes the latch before anything that can await, publishes on the urgent queue, never waits on `call_lock`.
- `estop_clear` reads `engages`, takes `call_lock`, then inside `latch_io` (std mutex held across no await/rcpd log, only cerud rotation) refuses (`estop_overtaken`) if `engages` moved, else writes `intent`, deletes the file (RCP 1 only) and opens the latch; then journals a latch-gated frame so a racing `estop` stays last (`estop_overtaken`). `estop` re-closes latch, writes file + `intent`, and queues urgent inside `latch_io` (urgent before normal). Undeletable file keeps latch closed (`clear_failed`); unreadable file at start counts as present.
- Journal `gate` reads the latch, then drops a latch-gated request whose caller dropped its reply (cancelled MCP request); estop and read frames always publish.
- `limits.estop_clear: operator` unlists/refuses `estop_clear` (`estop_clear_disabled`, `denied`; `ToolHost::with_estop_clear`, default `agent`); under RCP 2 it refuses to start.
- `limits.irreversible: refuse` fails the load naming the tool; `allow` (default) serves it with `destructiveHint: true`, a `(safety class: irreversible)` description suffix and `safety_class` in every result. Receipts carry the tool name, not the class.
- In stdio mode stdout carries only MCP; logs go to stderr.
- Jev eye (`src/eye/`) runs on `rcp-eye` only under `eyes.jev`; failed `EyeHost::spawn` leaves daemon serving. Receipts share log lock with `estop`. Replay asks (`eye/source.rs`) drop first, then `EyeCore::intake` and `admit` before receipt/network; answers receipt `eye.jev` before publishing. `Look` has no `Default` or `bool`; key goes only in `Authorization`.

## Testing

- In-process tests use `init_for_test` SHM roots and unique topics; `binary_smoke_test.rs`/`rcp_switch_test.rs` spawn the binary on the default root with unique topics; `rcp_switch_test.rs` is `#[serial]` (stand-in graph on the process-global manager).
- `eye_*_test.rs` use a local stand-in route (no key, no network); `eye_graph_test.rs` installs the log subscriber, so one test per binary.
- `tools_test.rs` plays `tests/oracle/` over MCP; `binary_smoke_test.rs`: manifest switches; `rcp_switch_test.rs`: `CERULION_RCP`, RCP 2 latch, Body.
