# cerulion_rcpd - agent notes

The Robot Context Protocol daemon: an MCP server (stdio, bearer-token streamable
HTTP) serving `robot://graph`, `robot://state/{name}` and the manifest's tools.
User reference: docs/rcp.md.

## Invariants
- Remote graph/state, journals and external eyes respect producer scope; cached private state stays private. Journal admission survives cancellation through the answer; emergency-stop operations remain independent.
- `CERULION_RCP` read once in `main` into `Rcp` (unset/`1`=`V1`, `2`=`V2`, else 1 stderr line, exit 2 before manifest/transport/lock). `ToolHost` owns it (`RcpServer::with_tools` inherits); `initialize` reports `capabilities.experimental["cerulion.rcp"]`.
- Deny by default: the callable tools are the manifest's `tools`, `estop`, and
  `estop_clear` under `limits.estop_clear: agent`. Any other name is receipted
  `denied` and never reaches the graph. Built-in names cannot be declared.
- RCP 2 serves one parsed Body through `robot://body` and `describe_robot`; mutating manifest tools are denied before the journal.
- Every call that passes lookup is receipted in the `cerud` hash chain; a
  `reversible` or `irreversible` call writes its `intent` receipt (synced)
  before it is published, and is refused while the e-stop latch is closed.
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
- The Jev eye (`src/eye/`) runs on its own `rcp-eye` thread, only under
  `eyes.jev`; a failed `EyeHost::spawn` leaves the daemon serving. Its receipts
  share the receipt log's lock with the e-stop's intent receipt. An ask from a
  replay node (`eye/source.rs`) is dropped first, then the ask bound
  (`EyeCore::intake`) and `admit` run, all before any receipt or network call;
  each answer is receipted `eye.jev` before it is published. `Look` has no
  `Default` or `bool`; the key is sent only in the `Authorization` header.

## Testing

- `cargo test -p cerulion_rcpd`: in-process tests use `init_for_test` SHM roots and unique topics; `binary_smoke_test.rs` and `rcp_switch_test.rs` spawn the binary on the default root with unique per-test/per-process topics, and `rcp_switch_test.rs` is `#[serial]` (its stand-in graph uses the process-global manager).
- `eye_*_test.rs` run against a local stand-in route (no key, no network);
  `eye_graph_test.rs` installs the log subscriber, so one test per binary.
- `tools_test.rs` plays `tests/oracle/` over MCP; `binary_smoke_test.rs` checks manifest switches; `rcp_switch_test.rs` checks `CERULION_RCP` and RCP 2 latch.
