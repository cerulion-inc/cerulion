# cerulion_rcpd

MCP over stdio (stdout MCP, stderr logs) or bearer-token HTTP. Guide: docs/rcp.md.

## Invariants

- Remote graph/state, journals and eyes honor producer scope and lease; private cache stays private. Admission survives cancellation; e-stop stays independent.
- `main` reads `CERULION_RCP` once into `Rcp`: unset/`1` = V1, `2` = V2; else one stderr line and exit 2 before manifest/transport/lock. `ToolHost` owns it; `initialize` reports `capabilities.experimental["cerulion.rcp"]`.
- Expose only manifest tools plus `estop` and (`agent`) `estop_clear`; unknown names receipt `denied`. `limits.estop_clear: operator` hides/refuses clear (`estop_clear_disabled`) and V2 refuses startup. Default: `agent`.
- Only V2 launch parses one Body (`robot://body`/`describe_robot`); dangling default link refuses. `jev`/`--verify-bag` use `RcpManifest::load_settings` (skip Body). Sim confirmation checks compiled digest, URDF and `assets.lock` pins against fetched bytes; `__pycache__` refuses.
- Looked-up calls receipt to `cerud`. Reversible/irreversible: sync `intent` before send, refuse while latched. `limits.irreversible: refuse` fails load; `allow` adds `destructiveHint`, `(safety class: irreversible)` suffix and `safety_class` result.
- Journal shares e-stop `AtomicBool`. `<receipts>.estop` present (even unreadable) starts latched. V2 creates it after `ReceiptLock::acquire`, never deletes it.
- Stop closes before await, skips `call_lock`; in `latch_io` re-closes, writes file + `intent`, queues urgent. Clear reads `engages` before `call_lock`; in `latch_io` (std mutex, no await/log), a new engage refuses `estop_overtaken`; else write `intent`, delete file (V1; `clear_failed` stays latched), open latch. Gate clear so a racing stop stays last.
- Journal rechecks latch then drops gated requests whose caller left; stop/reads always publish. V2 uses typed frames; `driver` excludes `tools`; manifest mutations refuse before journal. Moves lock after Body check; urgent hold/stop skip lock; stop keeps `estopped`. Dispatch checks age, `Cancel` (except stop), `Stops` (clear engages, move hold fence). Moves outlive caller; timeout or shutdown stops unanswered moves. V2 clear waits for lagging stop state; opens on durable ack.
- Driver `state` shows daemon `estopped` and `estop_clear_policy` beside `stop`. Latched daemon/open driver: clear receipts a sync stop first, keeps engage fence, requires acked generation/fresh state and rechecks cancel before clear.
- V2 `look`: one store for bytes, metadata and scope. Cameras never block start/moves; retry subscribe; drain `DRAIN_BATCH` per camera per pass.
- Follow [depth, grip, Jev and test rules](../../docs/internals/rcp-daemon.md).
- Tip poses use URDF root and measured chain joints; group selects movable joints. Tip plans share limits, lane and receipts with joint moves. Gripper actions use that lane; holding needs distinct settled observations after completed grasp.
- Coupled grippers keep card order and shared speed units; weakest velocity limit caps targets; missing finger feedback leaves readings unconfirmed. URDF mimic followers need a direct leader in the same coupled gripper with matching endpoints and scaled speeds.
- Tip path: within 5 mm, 5 deg approach and 10 deg roll from observed hand; seed each waypoint from predecessor (other seeds diagnostic); report admission twist. Time segments from fresh joints (even still axes) under one fence.
- Normalize finite nonzero explicit approach at input; report it in `tip.target.approach`. Refused tip goals may suggest nearby positions from the same observation off the MCP executor; only a new caller moves the arm.
- Card map keys are strings; fixed joint axes do not affect tip poses.

## Testing

- `cargo test -p cerulion_rcpd`; run `rcp_switch_test` alone (`-- --test-threads=1`).
- Bless digests: `UPDATE_RELEASE_FIXTURES=1 cargo test -p cerulion_rcpd --lib so101_release_list_matches_workspace` or `libero_pro_release_list_matches_workspace`.
