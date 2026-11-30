# cerulion_rcpd

MCP over stdio (stdout MCP, stderr logs) or bearer-token HTTP. User guide: docs/rcp.md.

## Invariants

- Remote graph/state, journals and eyes honor producer scope and lease; private cache stays private. Admission survives cancellation; e-stop stays independent.
- `main` reads `CERULION_RCP` once into `Rcp`: unset/`1` = V1, `2` = V2; else one stderr line and exit 2 before manifest/transport/lock. `ToolHost` owns it; `initialize` reports `capabilities.experimental["cerulion.rcp"]`.
- Only manifest tools plus `estop` and (`agent`) `estop_clear`; no built-in declarations. Unknown names receipt `denied`. `limits.estop_clear: operator` hides/refuses clear (`estop_clear_disabled`), and V2 refuses startup. Default: `agent`.
- Only V2 daemon launch parses one Body for `robot://body`/`describe_robot`; dangling default link refuses. `jev`/`--verify-bag` use `RcpManifest::load_settings` (check `driver` topics, skip Body). Sim confirmation checks compiled fixture digest, URDF and `assets.lock` pins against fetched bytes; `__pycache__` refuses.
- Looked-up calls receipt to `cerud`. Reversible/irreversible: sync `intent` before send, refuse while latched. `limits.irreversible: refuse` fails load; `allow` adds `destructiveHint`, `(safety class: irreversible)` suffix and `safety_class` result.
- The journal shares the e-stop `AtomicBool`. `<receipts>.estop` present (even unreadable) starts latched. V2 creates it after `ReceiptLock::acquire`, never deletes it.
- Stop closes before await, skips `call_lock`; in `latch_io` re-closes, writes file + `intent`, queues urgent. Clear reads `engages` before `call_lock`; in `latch_io` (std mutex; no await/log), a new engage refuses `estop_overtaken`; else write `intent`, delete file (V1; `clear_failed` stays latched), open latch. Gate the clear frame so a racing stop stays last.
- Journal rechecks latch then drops gated requests whose caller left; stop/reads always publish. V2 uses typed frames; `driver` excludes `tools` and manifest mutations refuse before journal. Moves lock after Body check; urgent hold/stop skip lock; stop keeps `estopped`. Dispatch checks age, `Cancel` (except stop; rmcp runs cancelled handlers), `Stops` (clear engages, move hold fence). Moves outlive the request; timeout or stdio/HTTP shutdown stops unanswered moves. V2 clear waits for lagging stop state; opens on durable ack.
- Driver `state` shows daemon `estopped` and `estop_clear_policy` beside `stop`. Latched daemon/open driver: clear sends and receipts a sync stop first, keeps engage fence, requires acked generation/fresh state and rechecks cancellation before clear.
- V2 `look`: one store for bytes, metadata and capture scope. Cameras never block start/moves; retry failed subscribe; drain `DRAIN_BATCH` per camera per pass.
- Follow [the depth, grip, Jev and test rules](../../docs/internals/rcp-daemon.md).
- Tip poses use the URDF root and measured joints along the whole chain; group selects movable joints. Tip plans share joint limits, lane and receipts with joint moves. Gripper actions use that lane; holding needs distinct settled observations after a completed grasp.
- Coupled grippers preserve card group order and require matching speed units. The weakest velocity limit caps all targets; missing feedback from any finger leaves the reading unconfirmed. URDF mimic followers are allowed only with a direct leader in the same coupled gripper and matching endpoints.
- Tip path: within 5 mm, 5 deg of interpolated approach and 10 deg roll from observed hand. Seed each straight waypoint from its predecessor; other seeds are for diagnostics. Report the admission twist.
- Time straight segments from fresh joints, budgeting even still axes. Keep one fence until the last command.
- Normalize finite nonzero explicit approach at input; plan and unreachable diagnostic report it in `tip.target.approach`.
- Refused tip goals (including omitted approach) may suggest nearby positions from the same observation. Use normal solver/admission off the MCP executor; only a new caller request can move the arm.
- Card map keys are strings. A fixed joint's axis does not affect a tip pose.

## Testing

- `cargo test -p cerulion_rcpd`; run `rcp_switch_test` alone with `-- --test-threads=1`.
- Bless a changed digest with `UPDATE_RELEASE_FIXTURES=1 cargo test -p cerulion_rcpd --lib so101_release_list_matches_workspace` or `libero_pro_release_list_matches_workspace`.
