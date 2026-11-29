# cerulion_rcpd - agent notes

Robot Context Protocol MCP daemon (stdio, bearer-token streamable HTTP) serving
`robot://graph`, `robot://state/{name}` and manifest tools. User ref: docs/rcp.md.

## Invariants
- Remote graph/state, journals and external eyes respect producer scope; cached private state stays private. Journal admission survives cancellation through the answer; e-stop stays independent.
- `CERULION_RCP` is read once in `main` into `Rcp` (`V1` unset/`1`, `V2` for `2`; anything else incl. empty refuses with one stderr line, exit 2, before manifest/transport/lock). `ToolHost` owns it and `RcpServer::with_tools` inherits it; no global or second read. RCP 2 refuses `limits.estop_clear: operator` at startup. Start logs `rcp` at `info`; `initialize` advertises `capabilities.experimental["cerulion.rcp"] = {"number": 1 | 2}`.
- Deny by default: callable tools are manifest `tools`, `estop`, and `estop_clear` under `limits.estop_clear: agent`. Other names receipt `denied` and never reach the graph. Built-ins cannot be declared.
- RCP 2 with a Body serves `robot://body` and `describe_robot` from the same parsed document. The tool receipts a read without publishing; mutating manifest calls are denied before the journal.
- Every call passing lookup receipts in the `cerud` hash chain; `reversible`/`irreversible` writes a synced `intent` before publishing and refuses while e-stopped.
- Latch is an `AtomicBool` shared with the journal thread, re-checked right before publishing a latch-gated frame. File is `<receipts>.estop`; finding it starts latched. Under `Rcp::V2`, `ensure_latch_file` creates it after `ReceiptLock::acquire` and before `ToolHost::open`; `estop_clear` opens only the in-memory latch and never deletes the file.
- `estop` closes the latch before any await and queues urgent; never waits on `call_lock`.
- `estop_clear` reads `engages`, takes `call_lock`; inside `latch_io` (std mutex held across no await/rcpd log, only cerud rotation) it refuses (`estop_overtaken`) if `engages` moved, else writes `intent`, deletes `<receipts>.estop` (`Rcp::V1` only) and opens the latch; then journals a latch-gated frame so an earlier `estop` stays last (`estop_overtaken`). `estop` re-closes the latch, writes file + `intent`, and queues urgent inside `latch_io`, ordering engages/clears in log and topic (urgent before normal). Undeletable file keeps latch closed (`clear_failed`); unreadable file at start counts as present.
- Journal `gate` checks the latch, then drops a latch-gated request whose caller dropped its reply (cancelled MCP request); `estop` and read frames always publish.
- `limits.estop_clear: operator` unlists `estop_clear` and refuses it (`estop_clear_disabled`, `denied`). Binary applies `ToolHost::with_estop_clear`; default is `agent`.
- `limits.irreversible: refuse` fails manifest load naming the tool; `allow` (default) adds `destructiveHint: true`, `(safety class: irreversible)` suffix and `safety_class` in results. Receipts record tool name, not class.
- stdout carries only the MCP stream in stdio mode; logs go to stderr.
- Under RCP 2, confirm a simulation only from the compiled release fixture
  digest and its URDF pin. Compare the digest witnesses to the manifest,
  graph and Body sources actually parsed by the daemon.
- The RCP 2 arm tools send typed driver frames through the same journal.
  Moves hold `call_lock`; urgent `hold` and `estop` never do. Judge a move
  against the typed Body before `call_lock`; the journal re-checks the latch
  and the observation age at dispatch. rmcp keeps a handler running after
  `notifications/cancelled`, so `call_mcp` watches the request token: a move
  cancelled before dispatch is dropped unpublished. After dispatch, keep its
  outcome waiter alive through MCP cancellation so timeout can engage the
  stop. A driver clear opens the latch only on a durably
  receipted reply for its generation, with no newer engage.
- RCP 2 `look` reads one shared camera store. Preserve the image bytes and
  metadata, and keep the producer scope that was observed at capture. A
  `driver.cameras` entry the card does not name is a Body difference that
  never blocks motion.
- Jev eye (`src/eye/`) runs on `rcp-eye` only under `eyes.jev`; failed `EyeHost::spawn` leaves daemon serving. Receipts share log lock with `estop`. Replay asks (`eye/source.rs`) drop first, then `EyeCore::intake` and `admit` before receipt/network; answers receipt `eye.jev` before publishing. `Look` has no `Default` or `bool`; key goes only in `Authorization`.

## Testing
- `cargo test -p cerulion_rcpd`: parallel-safe. In-process tests use `init_for_test` SHM roots and unique topics; `binary_smoke_test.rs` and `rcp_switch_test.rs` spawn the binary on the default root with per-test/per-process unique topics.
- `eye_*_test.rs` hit a local stand-in route (no key/network); `eye_graph_test.rs` installs the log subscriber (one test per binary).
- `tools_test.rs` runs `tests/oracle/` vectors over MCP (citing `docs/rcp.md`); `binary_smoke_test.rs` checks manifest switches; `rcp_switch_test.rs` checks `CERULION_RCP`, `initialize` capability and RCP 2 latch.
- Refresh the SO-101 fixture digest from a clean workspace with
  `UPDATE_RELEASE_FIXTURES=1 cargo test -p cerulion_rcpd --lib so101_release_list_matches_workspace`.
  Rerun without that variable to check the compiled list.
