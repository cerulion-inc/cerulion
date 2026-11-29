# cerulion_rcpd - agent notes

Robot Context Protocol MCP daemon (stdio, bearer-token streamable HTTP) serving
`robot://graph`, `robot://state/{name}` and manifest tools. User ref: docs/rcp.md.

## Invariants
- Remote graph/state, journals and external eyes respect producer scope; cached private state stays private. Journal admission survives cancellation through the answer; emergency-stop operations remain independent.
- `CERULION_RCP` read once in `main` into `Rcp` (unset/`1`=`V1`, `2`=`V2`, else 1 stderr line, exit 2 before manifest/transport/lock). `ToolHost` owns it (`RcpServer::with_tools` inherits); `initialize` reports `capabilities.experimental["cerulion.rcp"]`.
- Deny by default: callable tools are manifest `tools`, `estop`, and `estop_clear` under `limits.estop_clear: agent`. Other names receipt `denied` and never reach the graph. Built-ins cannot be declared.
- RCP 2 serves one parsed Body through `robot://body` and `describe_robot`; mutating manifest tools are denied before the journal.
- RCP 2 confirms a sim Body only from the compiled release fixture digest and URDF pin, checked against the bytes the daemon parsed. Bless: `UPDATE_RELEASE_FIXTURES=1 cargo test -p cerulion_rcpd --lib so101_release_list_matches_workspace`.
- Every call passing lookup receipts in the `cerud` hash chain; `reversible`/`irreversible` writes a synced `intent` before publishing and refuses while e-stopped.
- Latch: `AtomicBool` shared with journal (re-checked before latch-gated send); file `<receipts>.estop` starts daemon latched. Under RCP 2, `ensure_latch_file` creates it after `ReceiptLock::acquire` and `estop_clear` never deletes it.
- `estop` closes the latch before anything that can await and publishes on the
  journal's urgent queue; it never waits on `call_lock`.
- `estop_clear` reads `engages`, takes `call_lock`, then inside `latch_io` (std mutex held across no await/rcpd log, only cerud rotation) refuses (`estop_overtaken`) if `engages` moved, else writes `intent`, deletes the file (RCP 1 only) and opens the latch; then journals a latch-gated frame so a racing `estop` stays last (`estop_overtaken`). `estop` re-closes latch, writes file + `intent`, and queues urgent inside `latch_io` (urgent before normal). Undeletable file keeps latch closed (`clear_failed`); unreadable file at start counts as present.
- The journal's `gate` reads the latch, then drops a latch-gated request whose
  caller dropped its reply (a cancelled MCP request); estop and read frames
  always publish.
- `limits.estop_clear: operator` unlists/refuses `estop_clear` (`estop_clear_disabled`, `denied`; `ToolHost::with_estop_clear`, default `agent`); under RCP 2 it refuses to start.
- `limits.irreversible: refuse` fails the manifest load naming the tool;
  `allow` (default) serves it with `destructiveHint: true`, a
  `(safety class: irreversible)` description suffix and `safety_class` in
  every call result. Receipt lines carry the tool name, not the class.
- stdout carries only the MCP stream in stdio mode; logs go to stderr.
- Jev eye (`src/eye/`) runs on `rcp-eye` only under `eyes.jev`; failed `EyeHost::spawn` leaves daemon serving. Receipts share log lock with `estop`. Replay asks (`eye/source.rs`) drop first, then `EyeCore::intake` and `admit` before receipt/network; answers receipt `eye.jev` before publishing. `Look` has no `Default` or `bool`; key goes only in `Authorization`.

## Testing

- `cargo test -p cerulion_rcpd`: in-process tests use `init_for_test` SHM roots and unique topics; `binary_smoke_test.rs` and `rcp_switch_test.rs` spawn the binary on the default root with unique per-test/per-process topics, and `rcp_switch_test.rs` is `#[serial]` (its stand-in graph uses the process-global manager).
- `eye_*_test.rs` run against a local stand-in route (no key, no network);
  `eye_graph_test.rs` installs the log subscriber, so one test per binary.
- `tools_test.rs` plays `tests/oracle/` over MCP; `binary_smoke_test.rs` checks manifest switches; `rcp_switch_test.rs` checks `CERULION_RCP` and RCP 2 latch.
