# cerulion_rcpd - agent notes

Robot Context Protocol MCP daemon (stdio, bearer-token streamable HTTP) serving
`robot://graph`, `robot://state/{name}` and tools. User ref: docs/rcp.md.

## Invariants
- Remote graph/state, journals and eyes respect producer scope and lease; cached private state stays private. Journal admission survives cancellation; e-stop operations stay independent.
- `CERULION_RCP` read once in `main` into `Rcp` (unset/`1`=`V1`, `2`=`V2`, else 1 stderr line, exit 2 before manifest/transport/lock). `ToolHost` owns it; `initialize` reports `capabilities.experimental["cerulion.rcp"]`.
- Deny by default: callable tools are manifest `tools`, `estop`, and `estop_clear` (under `limits.estop_clear: agent`); other names receipt `denied`. Built-ins cannot be declared.
- RCP 2 serves one parsed Body via `robot://body` and `describe_robot`; mutating manifest tools are denied before the journal.
- RCP 2 confirms a sim Body only by the compiled fixture digest (`__pycache__` refuses), URDF pin and `assets.lock` pins, on fetched bytes. Bless: `UPDATE_RELEASE_FIXTURES=1 cargo test -p cerulion_rcpd --lib so101_release_list_matches_workspace`.
- Only daemon launch builds the Body; `jev`/`--verify-bag` use `RcpManifest::load_settings` (Body unread, `driver` topics checked). A dangling default Body link counts as present and refuses.
- Every looked-up call receipts in the `cerud` chain; `reversible`/`irreversible` write a synced `intent` before publishing and refuse while e-stopped.
- Latch: `AtomicBool` shared with journal (re-checked before a gated send); `<receipts>.estop` starts it latched. RCP 2 creates the file after `ReceiptLock::acquire` and never deletes it.
- `estop` closes the latch before anything that can await, publishes on the urgent queue, never waits on `call_lock`.
- `estop_clear` reads `engages`, takes `call_lock`; in `latch_io` (std mutex, no await/log) refuses `estop_overtaken` if `engages` moved, else writes `intent`, deletes the file (RCP 1) and opens the latch, then journals a latch-gated frame so a racing `estop` stays last. `estop` re-closes, writes file + `intent`, queues urgent inside `latch_io`. An undeletable file keeps the latch closed (`clear_failed`); an unreadable one counts as present.
- Journal `gate` reads the latch, then drops a latch-gated request whose caller left; estop/read frames always publish.
- `limits.estop_clear: operator` unlists/refuses `estop_clear` (`estop_clear_disabled`; default `agent`); RCP 2 refuses to start with it.
- `limits.irreversible: refuse` fails the load; `allow` adds `destructiveHint`, a `(safety class: irreversible)` suffix and `safety_class` in results.
- On stdio, stdout carries only MCP; logs go to stderr.
- RCP 2 arm tools: typed driver frames (`driver` refuses `tools`); moves hold `call_lock` after the Body check; urgent `hold`/`estop` skip it; `estop` keeps `estopped`. At dispatch the journal re-checks latch, observation age, `Cancel` (not `estop`; rmcp runs cancelled handlers) and `Stops` (a clear's engages, a move's hold fence). A move's waiter outlives its request; `end_session` stops one unanswered at stdio end. Clears open on a durable ack.
- Arm tip poses use the URDF root and measured joints along the entire chain; a group selects which joints may move. A planned tip move uses the same joint limits, move lane and receipts as a joint command. Gripper actions use that lane too. Only distinct settled observations after a completed grasp can report holding.
- Active grips belong to the grasping MCP session and caller. Report fresh measured closure relative to the settled reading, using the post-command reading for an opening jaw. A driver stop, daemon e-stop, session end, loss of obstruction or another published gripper action invalidates the baseline.
- A tip plan must fit the position within 5 mm, the observed or explicit approach within 5 degrees, and the roll from the observed to the planned hand within 10 degrees. Seed each straight waypoint from its predecessor; hold one fence from admission through the last driver command. Other seeds are for endpoint diagnostics only. Report the same twist used for admission.
- Normalize an explicit finite nonzero approach at input. Both a plan and an unreachable diagnostic report that unit direction in `tip.target.approach`.
- A refused tip goal may suggest a nearby position from the same observation, including when the caller omitted the approach. Check candidates with the normal solver and joint admission, off the MCP executor; only a separate caller request can move the arm.
- Time each straight segment from fresh measured joints at the requested tip speed, capped by the slowest URDF joint.
- Driver `state` reports the daemon's `estopped` flag and manifest `estop_clear_policy` alongside the driver's `stop`.
- When the driver reports an open stop and the daemon is latched, a clear sends and receipts a synchronization stop first. It keeps the original engage fence, requires an acknowledged generation and fresh state, and still checks cancellation before publishing the clear.
- RCP 2 `look` reads one camera store (bytes, metadata, capture scope). No camera blocks motion or start (a failed subscribe retries); a pass drains `DRAIN_BATCH` each.
- A registered depth topic requires a calibrated card camera on a link of the Body's unique URDF tree. Pixel indices address centres. `locate` is a receipted read: check the captured and current depth scope and, for an actuated chain, fresh visible joint readings and measured chain speeds. Decode off the MCP executor; never consult simulation truth.
- Jev eye (`src/eye/`) runs on `rcp-eye` under `eyes.jev`; a failed spawn leaves the daemon serving. Replay asks drop first, then `EyeCore::intake`/`admit` before receipt/network; answers receipt `eye.jev` before publishing. The key goes only in `Authorization`.

## Testing

- In-process tests use `init_for_test` SHM roots and unique topics; `binary_smoke_test.rs`/`rcp_switch_test.rs` spawn the binary on the default root; `rcp_switch_test.rs` is `#[serial]` (stand-in graph on the global manager).
- `eye_*_test.rs` use a local stand-in route (no key, no network); `eye_graph_test.rs` installs the log subscriber, so one test per binary.
- `tools_test.rs` plays `tests/oracle/` over MCP; `rcp_switch_test.rs`: `CERULION_RCP`, RCP 2 latch, Body.
- With the pinned SO-101 assets, run `cargo test -p cerulion_rcpd --lib so101_ -- --ignored`. The lift and sideways vectors bound direction changes to 0.1 degree. The small moves bound wrist travel to 0.15 rad per waypoint (0.25 rad near the wrist flex limit) and tip roll to 0.5 degree.
- The straight-down plate test bounds the suggested offset against a known gripper site 4 cm inward and 2 cm lower. The retry must also meet the ordinary position and approach tolerances.
- For high carries, test both an omitted direction from a downward grasp and explicit down from an inclined lift. A gripper site 8 cm inward and 8 cm lower bounds the retry distance; the retry must meet the jaw roll limit as well.
