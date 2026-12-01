# Robot Context Protocol daemon internals

## Jev eye

The eye at `crates/cerulion_rcpd/src/eye/` runs on `rcp-eye` under `eyes.jev`.
If the eye fails to spawn, the daemon still serves. Drop replay asks first,
then run `EyeCore::intake` and `admit` before any receipt or network call.
Receipt each answer as `eye.jev` before publishing it. Send the key only in
the `Authorization` header.

## Camera depth

Register depth only for a calibrated card camera on a link of the Body's unique
URDF tree. Pixel indices address centres.

`locate` is a receipted read. Check the captured and current depth scope. For
an actuated chain, match the image header's source stamp to a fresh, visible
joint observation and check the chain speeds in that observation. Transport
timestamps do not identify the source exposure. Decode off the MCP executor;
never consult simulation truth.

## Grip reports

An active grip belongs to the grasping MCP session and caller. Report fresh
measured closure relative to the settled reading. A release uses feedback at
or after its completion sequence, newer than the preceding observation. Use
the same directional slip rule when a measured release falls short of open.
A driver stop, daemon e-stop, session end, loss of obstruction or another
published target for the jaw invalidates the baseline.

## Body discovery

`discovery:` is opt-in (RCP 2 with `driver`). Without it, the tool list and Body
loading stay unchanged. `src/discovery/` consumes only caller-supplied
observations, with no wall clock, hash-order map, transport or MCP types.
Discovery never confirms a Body or writes a manifest, card or URDF file. Draft
URDFs carry no `<limit>` tags so reload leaves `limits.complete: false`. A
Body-less driver exposes raw `state` and discovery tools while refusing motion
with `body_unconfirmed`.

Configured probe cages cannot exceed `ProbeUnit::hard_ceiling` (`rad` and
`metre` ceilings are separate), and manifest load refuses any higher value. Any
effort, bounds, overspeed or stale breach engages `estop`, sends no further
move and quarantines the joint.

## Tests

- In-process tests use isolated `init_for_test` shared memory and unique topics.
  `binary_smoke_test.rs` and `rcp_switch_test.rs` spawn on the default root.
  Run the switch binary alone because its stand-in graph uses the global
  transport manager. It pins `CERULION_RCP`, the RCP 2 latch and the Body.
- `tools_test.rs` plays `tests/oracle/` over MCP.
- `discovery_test.rs` covers manifest refusals, passive and probe reports,
  breach-to-estop handling and bit-identical reports from identical runs.
- `eye_*_test.rs` uses a local stand-in with no key or network access.
  `eye_graph_test.rs` installs a log subscriber; keep one test in that binary.

### SO-101 solver

When the target direction matches the observed one, fit the whole observed
orientation. For a requested turn, fit twist after aligning the directions.
Rank either result by roll measured directly from the observed hand.

With the pinned assets, run `cargo test -p cerulion_rcpd --lib so101_ -- --ignored`.

- Lift and sideways vectors bound direction changes to 0.1 degree.
- Small moves bound wrist travel to 0.15 rad per waypoint (0.25 rad near the
  wrist flex limit) and tip roll to 0.5 degree.
- For the straight-down plate, bound the suggested offset by a known gripper
  site 4 cm inward and 2 cm lower. The retry must meet ordinary position and
  approach tolerances.
- For high carries, test omitted approach from a downward grasp and explicit
  down from an inclined lift. A gripper site 8 cm inward and 8 cm lower bounds
  retry distance; the retry must also meet the jaw roll limit.
