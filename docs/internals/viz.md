# Viz internals: `crates/cerulion_viz/*`

Contributor dossier for the visualization tree: the render library, the desk
visualization daemon (`cerulion-vizd`), and the TF codec. Companion to
`crates/cerulion_viz/AGENTS.md`.

## 1. Tree and build boundary

| Crate | Path | What it is |
|---|---|---|
| `cerulion_viz` | `crates/cerulion_viz/lib/cerulion_viz` | Generic rerun render/sink library: frame decode → archetype dispatch → rerun log calls, tap manager, layout compiler, H.264 video path, OpenH264 fetcher |
| `cerulion_vizd` | `crates/cerulion_viz/bin/cerulion_vizd` | The desk visualization daemon: control server, tap/drain loop, hosted rerun gRPC proxy, layout application |
| `go2_tf` | `crates/cerulion_viz/lib/go2_tf` | Pure `TFMessage` codec (std + thiserror; no transport, no rerun) |

All three are workspace members and deliberately NOT default-members: the rerun
SDK tree enters a build only via `-p cerulion_viz` / `-p cerulion_vizd` /
`--workspace`. `default_member_build_is_rerun_free` in
`crates/cerulion_hygiene/tests/dependency_rules_test.rs` fails if a plain `cargo build`
pulls rerun; keep new dependencies on the viz side of that line, and put tests that
need the viz stack in `crates/cerulion_viz/lib/cerulion_viz/tests/`.

### The robot/desk boundary: visualization never runs on the robot

Architecture: visualization is desk-side end to end. No viz
node is ever staged into a generated robot graph: `cerulion ros2 attach`
generates a graph declaring the `dds_bridge` node and NOTHING else, and the
removed `--no-viz` flag fails loudly as an unknown argument rather than
surviving as a no-op. The robot ships raw frames; the desk demands a topic,
`cerulion-netd` re-injects it into desk-local SHM, and `cerulion-vizd` decodes
and renders on the user's machine (`cerulion viz --robot <name>`). Pinned by
`generated_graph_stages_no_visualization_node_on_the_robot`
(`crates/cerulion_cli_engine/src/ros_cmd.rs`) and
`ros_attach_rejects_the_removed_no_viz_flag` (`crates/cerulion_cli/src/cli.rs`).

There is no robot-side visualization sink node, and one must not be added.
Recording does not need one: recording is `cerulion_bagd` draining data-only
taps into `cerulion_bag`'s MCAP, and a node declaring only inputs cannot
contribute a single frame to a bag. A robot-side sink would be a second,
redundant conversion path; it costs robot CPU and drags the rerun SDK tree into
the robot's build, the exact boundary the leanness rule above exists to hold.

## 2. vizd daemon contracts

### Control protocol

- JSON requests over a Unix-domain control socket; strictly one reply per
  request, in order. A half-read stream cannot be resynchronized, so the client
  side (`cerulion_cli_engine::viz_client`) poisons a connection whose round
  trip failed.
- **No control handler may wait or poll.** vizd answers the closed-world
  question ("what exists right now?") in ONE round trip; waiting for discovery
  to settle is the CLI's job, driven by the retry hints below. Structurally
  guarded by `tests/convergence_adoption_test.rs`, which walks the whole `src/`
  DIRECTORY (never a hand-maintained file list) so a handler moved to a new
  file stays in scope.
- Wire evolution is additive (absent field = older daemon, never assumed):
  `ErrorResponse.retry: Option<RetryHint>` marks an error a client may re-ask
  once discovery settles (absent = terminal), and `DiscoverResponse.discovery`
  distinguishes a settled gather from a still-discovering one (absent =
  unknown, never treated as settled).
- `sample {topic, n}` returns the newest `n <= 20` frames of an ATTACHED topic
  (`src/sample.rs`). It is a read of a ring the poll thread feeds from the drain
  it already does; it never opens a tap, a subscriber or a netd demand, and a
  topic with no tap is refused, not attached. The ring is armed by the first
  `sample` (so that reply is empty by construction: frames from before the ask are
  never kept), fed only while armed, and swept five seconds after the last ask. Hard
  bounds, all constants in `sample.rs`: 20 rows per ring, no body over 16 KiB (a
  larger frame keeps `seq`/`ts_ns`/`size` only), 8 rings, and caps on decode depth,
  node count, array length and string length. The decode runs on the controller
  thread against a snapshot taken under the state lock, never under it. A new verb
  does not bump the protocol version: capability is negotiated by verb.
- Catalog-change events: a controller subscribes; each connection owns a
  capacity-one push slot with a lossless merge, drained immediately before each
  `CONN_READ_TIMEOUT`-paced blocking control read. Push latency budget =
  coalesce window + one read timeout; an event-driven rework that waits only
  on the socket would stall pushes forever on an idle client. Connection close
  IS the unsubscribe (RAII on every handler exit path).

### Explicit model control

`load_model` accepts `{id, urdf_path, topic, model_id, motor_joints}`. The path
must be absolute; handlers read no files. The exact topic must already be attached
on a unique route. Known schemas must be `unitree_go/LowState`; an unresolved
silent topic may be admitted, with actual frames checked by the worker. Model IDs
are 1..128 ASCII letters/digits/underscores/hyphens without leading `__`; joints
are 1..12 distinct nonempty names, in measured motor-array order.

`load_model` and `model_status {id}` return `{id, ok:true, model}`. `model` is null
before the first request; otherwise it contains `operation_id`, `phase`, `root`,
`route_key`, nullable `error`, and nullable `binding`. Phases are `queued`,
`loading`, `prepared`, `installing`, `installed`, `failed`, and `cancelled`.
Binding fields are `route_key`, `statics_submitted`, `joint_frames_submitted`,
`rejected_frames`, and nullable `last_error`. Admission is not installation;
installation and counters describe SDK submission, never GPU or hardware acceptance.

The attachment lock spans immediate worker admission/cancellation. Detach and
compose rollback cancel only the exact model-owned route before removal; unrelated
taps and network demands remain releasable even when the worker is gone. Late results
are discarded by operation ID. Cancellation during a read does not interrupt the
filesystem: another load remains busy until that read finishes. Once installation
starts, detach/replacement/unloading are unsupported. This also applies to failed
installation that may have submitted partial statics: restart `cerulion-vizd`
and discard the partial recording from Studio and any external recording endpoint.
Viewer reconnect does not reset the worker, and restarting the daemon cannot erase
retained viewer rows. Another topic cannot alias an active model's route through
attach or compose. A Failed preflight releases this reservation; Failed SDK
installation retains it. The daemon holds its attachment lock while consulting
worker cancellation eligibility, so a new load cannot replace that decision.

Keep the attachment lock through the nonblocking drained-frame handoff, so
route reuse cannot place stale frames after a later model installation. Layout
and monitoring remain outside that lock because they reacquire daemon state.

Successful installation bumps the worker's layout generation. Auto layouts and
layout reset add a separate Spatial3D pane rooted at `/models/<id>`, keeping sensor
views and their world transforms separate. Explicit layouts are preserved. This
initial surface supports the automatic pane; a model-only custom `set_blueprint`
is rejected by the topic-only grounding guard. Alignment with the world/map
is unsupported.

### Attach seams and the demand plane

- Three attach seams: **remote** (`attach {topic, robot}`: demands the
  topic's shared mirror from `cerulion-netd`; N desk consumers share one
  mirror), **local** (`attach {topic}`: taps desk SHM directly), and
  **compose** (layout composition attaches its own inputs).
- Taps and netd demands are DAEMON-GLOBAL: they survive control-connection
  close and die only on explicit `detach`, compose rollback, or daemon
  shutdown. The only per-connection state released on close is the event
  subscription. Tap lifetime is daemon-scoped, not connection-scoped: clients
  rely on a tap surviving the connection that created it, so it must not be
  changed to netd-style per-connection release-on-close.
- `detach` releases the netd demand (refcounted daemon-side; the last release
  retires the mirror) and frees the tap.

### Wake discipline

- All three attach seams open a wake listener (`WakeMode::Listener`) on the
  topic's event service; local topics are NOT excluded. The
  structural arm requires `Listener` at all three seams and `Timer` at none;
  the drain loop blocks on the wake with the poll interval as its timeout.
- A wake is a SIGNAL, never a count: drain before waiting; the timeout keeps
  the loop a strict superset of polling; pace on whether the last wait actually
  blocked; never block on an empty source slice (an event with no deliverable
  frame returns instantly and an unpaced loop becomes a busy-spin).
- Policy oracles live in `daemon.rs::wake_policy_oracle`; the e2e is
  `wake_drain_e2e_test.rs` (remote AND local production publisher shapes, with
  the `WakeMode` decision taken by production code, never the test).

### Attribution

- All four topic surfaces (`discover`, `list`, `status`, and the `attach`
  reply) read ONE map: `Ctx::attribution_snapshot` = the stored or refreshed
  mirror-provenance snapshot ∪ each held tap's own recorded `origin_robot`,
  the mirror snapshot winning. The fold must not be hand-inlined into one
  surface: two copies can diverge, and a diverging copy makes a remote-attached
  topic double-list under a phantom local section beside its own robot row.
- The per-tap `origin_robot` record (not the name-keyed provenance tombstone,
  which is routing memory only) is what stops a desk producer that later
  reuses a detached remote topic's NAME from being attributed to the
  historical robot.
- Only `discover` and the local `attach` reply refresh the snapshot, on a miss
  (never filled, invalidated, or older than `PROVENANCE_CACHE_TTL`). `list` and
  `status` serve the last stored snapshot at any age and never gather, so a slow
  mirror registry cannot hold their reply. A client that polls only `status`
  (a diagnostics view, for example) sees a locally attached mirror's attribution
  only as fresh as the last `discover` or local `attach` from any client; a
  remote-attached topic's robot is its own authoritative record and always
  current.
- Attribution after `attach` is NOT synchronous: a missed gather is served
  stale until the next refreshing read after the TTL. Tests poll `discover`
  then `list` to a deadline; reading `list` once right after `attach` is a
  known flake shape.
- A `detach` or remote `attach` drops its own topic from the cached snapshot
  and moves its generation. A gather that started before the mutation and
  stores after it is refused, so later reads cannot get the old robot back
  from it (the request that ran it still answers from its own gather); one
  that stored before it loses that topic with the invalidation.
- `runs` lists ONE row per `run_id`. A desk whose own netd announces sees each
  local graph twice: from the registry gather (`robot` absent) and echoed back
  over the LAN under its own hostname; `runs.rs::fold_runs` keeps the first row
  it sees (local arm first, then robots in reply order) and drops later rows
  naming the same id. Dedup is over ROWS only: `sources` still carries one
  status per answering source, and two robots running the same graph mint two
  ids and stay two rows; never fold on graph name.

### Render proof and layout reflow

- The dump-companion pane (inspectable field dump beside a rendered view) is
  gated on `RenderProof { rendered_without_dumping, degraded }`, recorded PER
  INPUT (never per schema) at exactly two sites (`render_classified` and
  `anyvalues_fallback`), so a new render arm inherits the signal with no extra
  wiring. Both flags are STICKY: one degradation brings the pane back for good
  (the safe direction: a stale "rendered" claim would hide data; a stale
  "degraded" only shows an extra pane).
- Converted kinds (companion dropped while provably rendering): Image,
  OccupancyGrid, Boxes3D, Path3D, PoseArray3D, MarkerArray, VideoStream.
  Always-on companions: Skeleton, AnyValues, TextLog, ScalarsWithText.
- The drain loop re-derives the layout signal each pass and RE-APPLIES the
  layout when it changes (observable via the `poll_layout_signal_reflows`
  counter). A NEW layout-affecting signal must join that comparison or it
  silently never reflows. `layout_metadata` must report the LIVE set so
  `status` and attach `view_kinds` always match the installed blueprint. A
  steady stream of identical frames must NOT reflow; the ceiling is an inline
  assertion inside `vizd_e2e_test.rs`'s
  `a_rendering_topic_loses_its_dump_pane_and_regains_it_on_degradation_e2e`
  (across a window of proven drain passes, the reflow counter must not move).

Layout resets derive their plan and response metadata under the same layout lock
that orders blueprint submission and the mode change. An installation-triggered
reflow cannot be overwritten by a reset derived before the model existed. The
origin-grounding hint and the reconnect snapshot read one entity set, attached
render entities plus the installed model root, so the auto model pane never
reports itself as ungrounded.

### Asynchronous model preparation

`VizControl::load_model(path, config, exact_route)` admits one operation with a
single `try_send` to a capacity-one loader lane. File reads, strict validation and
asset freezing run on its dedicated thread. Shared binding checks reject invalid
namespaces, static-only models and incomplete mappings before installation.
The prepared-model handoff uses one `try_send` to the render worker; a full queue
fails observably. Only that worker submits SDK rows, using its current recording.

`model_status()` retains the operation phases Queued, Loading, Prepared,
Installing and Installed, or terminal Failed/Cancelled. Installed means statics
submitted and the exact route bound, not GPU or delivery acknowledgement. Status
includes the model root and a mirror of the binding counters, seeded at
installation and refreshed on each health probe (at most once per probe
interval, also while the render queue stays busy) and on sync barriers, never
per batch: it lags live submission by at most one probe interval. A barrier
acks only after that refresh, so a returned `sync()` reads a current mirror. A returned
installation error is logged once with its route, operation id and cause; a
preparation failure or preflight rejection logs a retryable warning with the
operation id, route and cause. Idle reconnect probes resume
pending static rows; installation increments the layout signal. No spatial
binding is inferred.

The caller verifies attachment identity and holds its attachment lock across
load/cancel. `cancel_model_load(exact_route)` and the Installing claim serialize
under one short mutex. Cancellation after Installing is refused, so detach must
wait for visualization shutdown; unloading and replacement are unsupported.
Cancelled filesystem work may finish but cannot install; its slot remains busy
until it returns. Disabled recordings or invalid binding fail before Installing
and permit retry. Installation errors or panics may leave partial SDK rows and
require a fresh worker and recording store; discard partial viewer data.
Reconnecting alone does not reset this recovery guard.

Shutdown marks active operations Failed without waiting on filesystem reads.
Closing an independently obtained control closes only that handle; its `Arc`
clones share closure, while other controls remain usable. Status is still readable.
The worker lifetime closes the shared loader. Preparation and installation panics
become Failed, and an escaping worker panic closes observable progress. An
installation panic is logged loud-once with its route and operation id, like a
render panic. No mutex spans disk reads or SDK calls; a control handle takes its
own sender mutex before the loader mutex, never in reverse. Daemon handlers expose
this through the model control protocol described above; the CLI has no
model-import verb yet.

### Schema hash recipes (2.1.0 and 2.2.0)

`cerulion-vizd` decodes messages from publishers using either schema hash recipe 4 (Cerulion 2.2.0 and later) or recipe 3 (Cerulion 2.1.0 and earlier), trying recipe 4 first and falling back to recipe 3 only on `UnknownSchemaHash`. The rest of Cerulion (pub/sub, netd, CLI, replay) stays strict on recipe 4. Because recipe 3 does not fold variable-size nested types into the outer wire hash, the viewer applies these rules and carries these known gaps:

- Mirror attached without a robot: an `attach` with no `robot` to a topic that the mirror registry currently lists as a netd mirror checks the origin robot's definitions as a remote attach does, and refuses on a definition mismatch, missing definitions for a custom type, or a conflict. This includes the case where the robot's catalog hash is missing, zero or matches neither recipe. If the registry cannot be read or does not answer completely, or the origin robot's catalog or definitions cannot be read, the attach succeeds but frames that decode only through recipe 3 are dropped for that tap, in rendering and in `sample`, while recipe 4 frames are shown. The dropped frames still count in that topic's `status` row (frame count, rate, missed frames and liveness), so a topic that keeps publishing them is never reported `no_data`. The registry is read fresh on each such attach, so a provenance entry left by an earlier mirror does not refuse a local topic that reuses the name.
- Same computer: custom types from 2.1.0 publishers are shown (with a once-per-topic warning), and can show wrong values if the publisher was built with a different nested definition, because local shared memory carries no per-publisher definition service.
- Remote robot that does not serve definitions: built-in types are shown and custom types are refused. A built-in type counts as changed on this computer only when a workspace `.msg` store file or a definition served by a robot differs from it after parsing; an unchanged copy (comments and spacing aside) does not stop it from being shown. A robot that changed a built-in type and does not serve its definition can still show wrong values.
- Remote robot that serves definitions: the viewer compares the robot's full definition closure (including nested types) against its own before demanding or decoding a recipe-3 topic, and refuses the attach before any netd demand if any definition differs.
- Two different definitions seen: once the viewer has seen two different definitions for a type (or a type nested inside it), 2.1.0 topics using them stop showing until the viewer restarts. After any walker replacement, already-resolved topics are re-checked on their next frame (with no extra per-frame work while the walker is unchanged). If a topic's frame no longer resolves, its resolved schema and archetype are cleared, `status` and `list` report `undecodable` (`reason: "schema_version_skew"`), and the default layout (`LayoutMode::Auto`) re-derives without that topic's pane while an explicit layout is left untouched. Re-attaching or first-attaching a remote topic whose catalog hash matches a conflicted recipe-3 hash is refused before any netd demand.

### Hosting: instant-only and never-block

- vizd hosts the rerun gRPC message proxy. Live viz is INSTANT-ONLY: a
  (re)connecting viewer receives the scene skeleton (statics + blueprint) and
  ZERO temporal replay: no catch-up burst at any producer bandwidth
  (`live_only_history_test.rs` is the hard gate).
- The drain/sink path NEVER blocks on a slow or wedged viewer: a temporal
  frame arriving at an over-budget live queue is dropped and counted, while
  the scene skeleton always takes the reliable path. Pinned by
  `never_block_grpc_tcp_test.rs` (the real gRPC backpressure shape),
  `live_backlog_test.rs` (byte-occupancy hard gate), and
  `drop_latch_log_test.rs` (the drop-latch log discipline).
- Ahead of that queue sits the viz worker's own bounded batch queue
  (`worker.rs`, `VIZ_QUEUE_CAP`). A batch is ONE drain pass, and passes are
  wake-driven (~1 kHz with 500 Hz taps attached), so the depth is sized against
  the wake rate, and a worker that wakes behind APPENDS every queued batch to
  the one in hand, in arrival order, before rendering (`absorb_backlog`; counted
  as `absorbed_batches`, surfaced in the `status` response's `worker` block
  beside `dropped_batches`). Each pass's segments stay their own, never folded
  into the previous pass's even for the same input: `process_batch` stages
  newest-wins per segment for a coalescing kind, so folding two queued
  PointCloud2 passes would render one sweep and advance `SWEEP_ACCUM_RING`
  once where two passes advanced it twice, thinning the accumulated cloud
  exactly when the worker is behind. Inputs are never regrouped across a batch
  boundary either: a `/tf` batch queued between two camera batches still renders
  between them, so the later camera frames resolve against the mount it
  announced, and one pass absorbs at most a queue depth of batches, so
  sustained input cannot hold the worker in the merge instead of rendering.
  The depth bounds a count, not bytes: with one ~1 MiB sweep per pass a wedged
  viewer retains about 128 MiB of queued payload before the drop (see the
  `VIZ_QUEUE_CAP` doc).
  Only a worker genuinely stuck in `rec.log` reaches the drop. This matters
  because a dropped batch cannot be coalesced away for H.264: a missing access
  unit breaks the reference chain until the next IDR and the camera pane blanks
  for a whole GOP.
- A decoded H.264 picture is logged at ITS OWN stamp with the frame ITS access
  unit resolved to, never the current unit's: openh264 may hold a picture for
  one call, so the picture that comes out of a decode belongs to an earlier
  unit whose mount may differ. The frame rides INTO the decoder with
  the unit (`VideoDecoders::decode_unit`) and comes back on the picture in
  FEED order (`PendingUnit`, alongside the stamp), never looked up by stamp,
  which is not a key: cameras repeat and regress stamps. Only a unit that
  carries a coded slice takes a place in that queue; a parameter-set-only
  unit (SPS/PPS shipped in their own message) is owed no picture, and an entry
  for it would shift every later picture onto its predecessor's stamp and
  frame. Pinned by
  `a_delayed_picture_keeps_its_own_units_frame_across_repeated_and_regressing_stamps`,
  `a_picture_held_across_a_long_refusal_run_keeps_its_units_frame` and
  `a_parameter_set_only_unit_takes_no_place_in_the_feed_order_queue`. At the
  sink, the rendition child (`<entity>/viz-video/WxH`) gets its OWN
  `CoordinateFrame` row: a child's implicit frame chains to its path parent,
  so a row only at the topic entity would leave the picture at the world
  origin. Pinned in `coordinate_frame_test.rs` by
  `a_decoded_picture_poses_the_video_child_in_its_units_frame` (decoded on
  this desk), `with_no_decoder_the_video_child_is_still_posed_in_its_units_frame`
  (the viewer-decodes fallback) and
  `an_unplaceable_camera_frame_leaves_the_video_child_unposed` (no fabricated
  pose).
- The rerun gRPC client does NOT auto-reconnect after a server bounce; the viz
  worker owns reconnect orchestration (`reconnect_test.rs`).

## 3. rerun integration facts

### The `re_grpc_server` sparse fork

Instant-only + bounded-live hosting need two `ServerOptions` capabilities stock
rerun cannot express (a zero memory limit drops statics too, blank scene; any
non-zero budget retains a tail of high-rate temporal frames): a
drop-temporal-history mode and a live-queue byte budget with drop-not-await
semantics. Both live in a SINGLE-CRATE sparse fork of `re_grpc_server` pinned
in the root `[patch.crates-io]` (branch `upstream` = the crates.io tarball
verbatim, tagged; `main` = upstream + the patches; the version string stays in
lockstep with the rest of the `re_*` graph).

- Upgrading rerun is an upstream-import + merge in the fork repo, then a `rev`
  bump in the root manifest, never a bare version edit here. The fork repo's
  README and patch doc carry the procedure.
- The exit condition (recorded beside the pin and in `deny.toml`): drop the
  fork only when upstream ships BOTH capabilities and runs the `spawn_with_recv`
  forwarder's send off its runtime workers; the two capabilities bound two
  different buffers on the same path, and either alone is not enough.
- The fork also carries one test-only change: the forwarder behind
  `spawn_with_recv` runs on a blocking-pool thread, since its push into the
  receiver it hands back is a thread-blocking send: once an undrained receiver's
  128 MiB channel had filled, that send parked a runtime worker; vizd hosts
  through `serve_from_channel` and is unaffected.
- Landmine: the added `ServerOptions` fields are safe only because rerun's
  `clap`/`run`/`web_viewer` features (which construct `ServerOptions` with
  explicit-field literals) are not compiled in our sdk+server build. Re-check
  on ANY change to the `rerun` feature set.

### SDK behaviors (rerun 0.34)

- `log_static` is display-idempotent but storage-APPEND: every call adds a
  chunk viewer-side. A sink that re-broadcasts statics must dedup
  producer-side (compare payload bytes; re-log only on change) or viewer
  memory grows without bound. Corollary: never design a periodic statics
  re-send; Transform3D/Pinhole are full-history archetypes in the viewer.
- `MemorySinkStorage::num_msgs()` counts LogMsg CHUNKS, and the micro-batcher
  compacts rows logged to the SAME entity within one flush window into one
  chunk; exact-count oracles need distinct entities per logical row or
  `flush_blocking()` boundaries between batches.
- API paths that differ from older examples: `connect_grpc` (renamed from
  `connect_tcp`); `rerun::sink::MemorySinkStorage` (not re-exported at root);
  `set_timestamp_nanos_since_epoch`; `RecordingStreamBuilder::memory()`
  returns `(stream, storage)`; `flush_blocking() -> Result` must be handled
  under `-D warnings`.
- rerun's own floor (1.93, through its `fixed` dependency) sits under the repo
  default of 1.95; every crate whose dep graph (dev-deps included) reaches rerun
  declares `rust-version`, so an MSRV break
  surfaces as a clean toolchain message instead of a confusing compile error.
- Process-global scene setup (ViewCoordinates + Pinhole) uses an
  AtomicBool-swap exactly-once guard, not `std::sync::Once`; a `Once` cannot
  be reset by a test seam, which breaks same-process multi-graph tests.
- Viewer-absent buffering is unbounded ABOVE the bounded write channel: the
  SDK-side batcher accumulates while disconnected (RAM grows; ticks never
  block). The fork's live budget bounds the HOSTED path only; the SDK batcher
  is a separate buffer.
- Safari cannot run the rerun web viewer (gRPC-web fetch-streaming fails);
  native viewer or Chrome are the working paths.

### Frames and transforms

`Skeleton::validate_urdf(xml, config)` is the strict preflight for explicit model
import. It rejects disconnected/cyclic trees, ambiguous link/entity names,
invalid measured-motor bindings, and geometry the current renderer would silently
discard. Supported joints are fixed, revolute, and continuous; a link may have no
visual or one mesh visual. Explicit materials, primitives, multiple visuals, and
mimic joints remain unsupported. Limits are 4096 links, depth 256, 4096-byte entity
paths, and 12 motor bindings. Every movable joint must have exactly one binding;
fixed-only models may omit bindings. Entity roots use slash-separated ASCII letters,
digits, underscores, and hyphens. They must not start with Rerun's reserved `__`
prefix; nested segments such as `world/tf-tree/__nested` are allowed. A root under
`world/` must live below the reserved `world/tf-tree` frame root and outside the live
`/tf` tree at `world/tf-tree/odom`: topics log at `world/<topic>` and frames at
`world/tf-tree/odom/**`, so a skeleton rooted there would share a `Transform3D`
entity with a live stream. An `<origin>`, `<axis>`
or `<mesh>` attribute the loader does not read (a misspelled `rpy`, a quaternion) is
rejected rather than loaded as identity. This check reads no assets and installs
nothing; mesh loading, production binding, and resolved-transform acceptance remain
separate. `Skeleton::load` and the `from_urdf_str` constructors stay tolerant, and
`accepted_models_load_with_the_same_entities_and_complete_bindings` pins that an
accepted model loads with exactly the entities the preflight reserved.

`Skeleton::try_load(path, config)` runs structural preflight and freezes original GLB, OBJ,
STL or DAE mesh files before returning. Relative references resolve from the
canonical URDF target's directory, including when the URDF is a symlink. Package
references resolve from matching ancestor/sibling package directories; missing
packages are errors. No converted sibling is substituted. Reads are bounded to
16 MiB of XML and 256 MiB of unique mesh bytes; repeated references share bytes.
The declared mesh extension selects the format, while its canonical path identifies
the file. Conflicting format aliases for one file are rejected. File errors return
`UrdfError` without exposing a partial model. Run loading off control-handler
threads; subsequent logging reuses the frozen bytes.

The file loader can verify the one inline URDF RGBA `<material>` a visual may
carry against the used embedded DAE diffuse effects of its mesh. The name must
match an effect ID, all four finite color components must match exactly, and that
effect must be the mesh's only used one: a mesh with several used effects cannot
carry a URDF material, whichever link names it. Visuals without a declaration
retain embedded appearance. The proof follows scene geometry, triangle groups,
material bindings and effect references in the same frozen bytes that are logged.
Every user of a shared asset is checked. Bytes are never rewritten. Missing or
unused names, changed colors, textures and material references fail. A mesh that
also carries a primitive group the proof does not follow (lines, strips, fans,
polygons or a polylist) fails, because that group could render an unproven effect.

This path requires COLLADA 1.4.1, metre units (an absent `meter` attribute is the
COLLADA default of 1) and identity material-symbol-to-ID bindings to match the
native decoder. Other formats cannot verify URDF colors. A verification failure
is an `InvalidModel` error naming the asset it checked; `Resource` errors are
reserved for reads that fail or exceed an import bound.
Limits are 4096 nodes per DAE scene and 65536 XML nodes per DAE document (including text and comments). Parsing enforces the
whole-document limit before building the material ID index. Before parsing, raw
delimiter counts are limited to 131072 `<` bytes and 262144 `=` bytes, including
text and comments, to bound the parser's initial capacity estimates. Require one visual
scene and one top-level `scene/instance_visual_scene` selecting it; ambiguous or
unresolved selections fail. Multiple scene definitions are rejected because the
native decoder renders all definitions instead of honoring the selection.
Embedded reflectivity and refraction metadata do not establish matching shading.

Loading does not install a model into vizd or verify GPU decoding. OBJ material
libraries are ignored by the renderer; DAE support covers triangles and diffuse
materials without textures. This loader does not resolve resources inside mesh
formats. Visible geometry and appearance require separate verification.

- `CoordinateFrame:frame` relocates only that entity's own visualizer DATA;
  `Transform3D:parent_frame` is the component the transform resolver actually
  walks for frame-chain re-parenting. They are distinct component identifiers,
  so tests for anything rendered or resolved downstream must assert the
  RESOLVED composition or exact component values. A chunk-presence assertion
  passes whether or not the transform resolved, so it pins nothing. See
  `coordinate_frame_test.rs`.
- A `Transform3D` logged at an entity poses that entity's OWN geometry: log
  the pose as one `from_translation_rotation` call (logging the archetype
  fully resets the transform relationship), keep geometry in marker-local
  coordinates, and write no hand-rolled quaternion math.

### Clear semantics and MarkerArray

- A rerun `Clear` is a timestamped log event under latest-at semantics:
  "before/after" is in TIME, and same-timestamp clear-vs-add resolution is
  unspecified by rerun's docs. The sink removes the case by construction:
  subtract the frame's re-adds from the clear set, and clear only at leaf
  marker entities. Pinned by `marker_array_test`'s
  `a_deleteall_clears_every_live_entity_but_not_what_the_same_frame_re_adds`.
  Clears are also ineffective under visible-time-range queries (a rerun
  property, not fixable sink-side).
- A `MarkerArray` is a stateful mutation stream: markers persist until
  DELETE/DELETEALL, and incremental one-marker updates are a documented rviz
  idiom. Therefore auto-clearing absent markers is WRONG; frame coalescing
  must stay OFF for this kind (a coalesced-away frame may carry the only
  DELETE, a permanent ghost); and per-input `marker_live` state resets on
  viewer reconnect (pinned by
  `a_reconnect_resets_the_live_marker_set_so_a_later_deleteall_clears_nothing`).
- Markers render partially by design: a MarkerArray is a bag of independent
  objects, so the sink renders what decodes and reports the rest, unlike the
  all-or-nothing rule for a single message's fields.

### Voxel map (live map delta stream)

A `sensor_msgs/PointCloud2` whose fields are exactly `vx_<N>mm`, `vy_<N>mm`,
`vz_<N>mm` (`int16` at 0/2/4, one `N` from 1 to 1000), `hits` (`uint8` at 6)
and `op` (`uint8` at 7), with `point_step` 8, is a VOXEL-DELTA stream, not a
cloud: `ArchetypeKind::VoxelMap` (wire name `VoxelMap`). The Go2 demo's map
node, which lives outside this repository, sends one; the desk builds the
whole 3D world from it, so only voxel indices cross the robot link.

- **Classification** (`voxel_map::voxel_layout_of`, over
  `voxel_map::voxel_delta_layout`) is a CONTENT rung ahead of the H.264 rung
  and the name table, so it outranks `PointCloud2 -> Points3D`. It reads the
  declared descriptors from either `fields` framing (the walker's decoded
  canonical elements, or the packed records), never the point_step inference.
  Evaluated per frame outside the memo, like the video rung; one producer's
  layout is fixed, so a topic cannot flip kinds. The daemon reports the kind
  wherever it reports one (`attach`, `status`, `list`; pinned by
  `vizd_e2e_test.rs`'s `a_voxel_delta_topic_reports_the_voxel_map_archetype_e2e`).
  A REMOTE attach has no frame to peek at, so its reply carries the name
  table's seed (`Points3D` for any `PointCloud2`) flagged as a seed
  (`TopicStat::archetype_from_name`); the poll thread resolves the first
  decodable frame anyway and replaces the seed with the sink's verdict, so
  `status` / `list` and the default layout move to `VoxelMap` on the first
  frame (`a_name_seeded_resolution_is_replaced_by_the_first_frames_content_verdict`).
- **Ops** (`voxel_map` module docs have the table): `SET`, `CLEAR`, `TILE` (empty a
  32 x 32-column tile; its `SET`s follow), `RESET` (new epoch), `ROBOT` (trail),
  `FLOOR` (epoch + floor layer; an epoch the state does not hold is a lost
  `RESET` and is healed as one), `END_TILE`. Every op is idempotent. NOT
  coalesced (`coalesces_exact_set_oracle`,
  `voxel_map_is_not_coalesced_so_a_clear_in_a_batch_survives`): a dropped
  frame may carry the only `CLEAR`.
- **State** (`VoxelMapState`, per input in `SinkState`): the visible set by tile,
  epoch, floor layer, trail, and which entities the viewer holds. `apply` is
  pure and returns the log calls (`LogAction`); render cadence gates read WIRE
  stamps only (cubes at most every 450 ms, surfaces every 950 ms: the producer
  ticks at 500 ms and the slack absorbs its jitter), so two replays of a recording
  make identical calls (`two_replays_of_the_same_frames_give_identical_log_calls`).
- **Drawing**, all `log_static` under the topic entity `E`:
  `E/viz-cubes/t_<tx+32768>_<ty+32768>` (`VoxelGridMap`, tile origin in
  `translation`, indices relative to it, height ramp in the Cerulion design
  system colours), `E/viz-walls/t_*` (`Mesh3D`: cells of 2 x 2 voxel columns
  with at least 3 voxels 0.10 to 1.80 m above the floor, extruded from the floor
  top to the highest voxel up to 2.5 m, flat outward normals so the viewer
  lights them), `E/viz-edges/t_*` (`LineStrips3D` top outlines of walls at least
  1 m tall) and `E/viz-trail` (a point per 10 cm, the newest 5 000). A new
  epoch (and the first frame of a fresh state) is one recursive static `Clear`
  at EACH of the four children, never at `E`: the daemon places topics by path,
  so a topic attached under the map's path (`/go2/map/plan` under `/go2/map`)
  renders at a descendant of `E`, and a `Clear` there would wipe it on every
  reset (`a_map_reset_never_clears_a_topic_nested_under_the_map`). An emptied
  entity gets a flat static `Clear`. A static write replaces the older static
  chunk in the viewer's store, so memory follows the map size, not the run time.
- **Frames**: each drawn entity gets a STATIC `CoordinateFrame` from the
  message's `frame_id` (resolved like any data topic), logged once per entity and
  again after a `Clear` (a `Clear` shadows it too). A pose-bound model in the same
  frame and the map therefore cannot separate.
- **Reconnect**: `SinkState::clear_rebroadcast_dedup` re-arms every map, so the
  next frame redraws every tile, the trail and their frames on the fresh server
  (`a_reconnect_through_the_sink_redraws_every_tile_and_the_trail`).
- **Detach**: the stream is never coalesced because a dropped frame may carry
  the only `CLEAR`, and a detach drops every frame until the next attach, so
  the map state cannot outlive its tap. `TapManager::detach` records the route
  key; the drain loop takes the list in the same lock scope as the drain
  (`TapManager::take_detached`) and hands it to the worker in front of that
  pass's frames (`VizLogWorker::try_enqueue_tick`, one message, so the order is
  the message's shape, not timing); the worker drops the input's map
  (`SinkState::input_detached`) before it renders. A re-attach starts from
  `Default`, whose first frame clears the four children and redraws what the
  producer holds (`a_detached_input_starts_from_a_fresh_map_when_re_attached`,
  `a_detached_input_is_forgotten_before_the_frames_beside_it`). A full queue
  hands the keys back and the loop offers them again next pass, so a wedged
  viewer delays a forget but never loses one. Marker state is kept on detach:
  the viewer still holds those markers and the live set is what a later
  `DELETEALL` names.
- **Text representation**: `Representation::Text` suppresses the map's drawing,
  not its tracking. The stream is deltas whose `CLEAR`s are never re-sent, so
  the sink still applies every frame to the set (`VoxelMapState::apply_hidden`,
  nothing logged) and the first frame after the return to a visual plan clears
  the four children and draws every tile and the trail again, since the viewer
  still showed the map as it was when the visual half was suppressed
  (`a_text_representation_keeps_tracking_the_map_and_the_return_redraws_it`).
- **Not drawn by rerun 0.34**: glow (line colour alpha is unused by the line
  renderer; only the view's line grid honours alpha), so the look is bright,
  thin lines on the dark stage.

### URDF numeric geometry

`skeleton.rs` rejects explicit joint/visual origin, axis, and mesh-scale vectors
unless they contain exactly three finite numbers that remain finite as `f32` at
the rendering boundary. Every `<visual>` is validated, including the ones the
selection rule then ignores (primitive geometry, an empty mesh `filename`, a
visual after the first mesh), so strictness is a property of the document and
not of which visual renders. `UrdfError::InvalidVector` identifies the XML
element, attribute, source line, and rejected value. Defaults apply only to
absent attributes: identity origins, unit mesh scale, and X for a motion axis.
Fixed joints ignore their axis, and a configured motor joint that is not
`revolute`/`continuous` is left unbound with a parse-time `warn!` naming the
joint and its kind. This validation does not provide a production model-import
path.

### Explicit measured-model binding

`SinkState::install_bound_model(recording, route_key, skeleton)` accepts a
`Skeleton::try_load` result with 1..12 measured bindings covering every movable
joint. Static-only models remain loadable but cannot use this measured-joint seam.
The caller resolves the exact attached route; blank keys reject and valid keys
are not normalized. Models must use `models/<id>` roots, separate from `world`
topic and TF paths. A second model is rejected.

Validation and disabled-recording failures permit retry. Initial SDK submission
failure or unwind leaves no active model and makes the sink reject reinstallation
and further static submission. Recovery requires a fresh sink and recording store;
discard partial viewer data. Reconnect or rearm does not clear this guard.

Only fixed joints receive static transforms. Movable joints receive complete
origin-plus-rotation transforms with finite measured angles. Static transforms on
movable entities would shadow these measurements. Only the selected route's
`unitree_go/LowState` motor bank animates the model; every required angle must be
present before submission. The selected LowState bypasses pre-walk plot admission
and coalescing while other schemas retain normal gates. No cloud or odometry
binding is inferred.

The render worker coalesces articulation independently of telemetry: one fixed-size
latest valid motor bank survives across batches until its presentation deadline.
Submissions are separated by at least 16,666,667 ns on the worker's monotonic clock.
This bounds joint SDK work to at most 60 submissions per second; it does not promise
a display rate or bound all rendering costs. Source timestamps are unchanged.
Invalid samples remain counted and cannot replace a valid pending pose. Plot
admission and mutation-stream delivery retain their normal rules. The worker wakes
for pending pose deadlines even when input is quiet; other messages cannot starve
them. Direct `dispatch_frame` calls remain immediate. Pending temporal state is
consumed before SDK submission and discarded on reconnect or render panic. A pose
lost inside its SDK call by a render panic counts as a rejection; a pose discarded
on reconnect is not counted. A statics retry that fails while a pose is written
rejects the pose and stays a static error, so a later static success clears it.

Statics submit once per model/recording until explicitly rearmed on reconnect.
The render worker submits pending model statics after a successful reconnect
and retries them on subsequent probes, even when no joint frames arrive.
`submit_bound_model_statics(current_recording)` restores fixed transforms and
frozen assets even without sensor frames. Its cursor resumes after accepted rows
without repeating a successful prefix. Completed submission is a no-op until rearm.
Valid selected frames also resume pending statics. Calls use the current recording
stream and reject different or disabled stores. Status exposes submitted frames,
rejections and the last error; SDK submission is neither an atomic viewer
transaction nor evidence of GPU rendering. The daemon exposes this through
the asynchronous model control protocol.

### Entity paths

- House rule: sanitize-then-plain-string. Entity strings are a contract with
  downstream controllers, and rerun's `&str → EntityPath` conversion runs
  `parse_forgiving` (escapes and reinterprets), so paths are sanitized on our
  side and logged as plain strings, never trusted to rerun's parser.
- The stable sanitizer appends a 4-hex FNV suffix whenever sanitization
  changed the string, so distinct raw namespaces cannot collide. Marker ids
  are CONSTRUCTED (`id_7`, `id_n3`), never sanitized; a sanitized `-3` would
  collide with `3`. A leading `__` is neutralized (rerun's reserved
  namespace). Pinned by `entity_path_collision_test.rs`.

### Instance caps

- `MAX_ELEMENT_INSTANCES` (archetype.rs) caps decoded-array instances logged
  into ONE archetype; its measurement harness is `element_cap_bench.rs`
  (`#[ignore]`d measurement arms).
- `MAX_MARKER_INSTANCES` is a PER-ENTITY cap that deliberately does NOT reuse
  `MAX_ELEMENT_INSTANCES`: N markers are N entities × ~2 log calls each, an
  axis the element-cap measurement does not cover. The vertex budget skips
  WHOLE markers, never truncates mid-geometry.
- Upstream traps: do not call rerun `Mesh3D::sanity_check()`; its no-indices
  branch rejects valid meshes (an upstream modulus typo). rerun 0.34 has no
  3D-anchored text archetype (TEXT_VIEW_FACING degrades to a zero-radius
  labelled point); most 3D shape archetypes expose only `from_*` constructors;
  without the glam feature, build everything from `[f32; N]` arrays.

### Decoded arrays and opaque-by-design encodings

- The render ladder consumes the frame walker's decoded canonical element
  arrays: a `Path` draws as a `LineStrips3D` polyline plus `Points3D`
  waypoints, a `PoseArray`/`GridCells` as `Points3D`, a `Detection3DArray` as
  N-instance `Boxes3D`, instead of a text dump.
- Two bespoke encodings are pinned OPAQUE by design and are NOT canonical
  element framing: the tf-source transforms blob and PointCloud2's packed
  point-fields. The walker's strict validation fails both to
  `NestedArrayOpaque` (the loud text fallback, never a guessed decode), and
  their consumers read the raw `*_bytes()` accessors directly. Any future
  encoding unification must treat these as a third convention, not a bug.

### OpenH264 runtime fetch (`openh264_fetch.rs`)

- Legal shape (do not "optimize this away"): Cisco's AVC patent grant covers
  only binaries CISCO distributes. Bundling the codec blob into an installer
  would make this project the distributor and void the grant, so the decoder
  is fetched at runtime from Cisco's CDN, never vendored (the same reason
  Firefox fetches its OpenH264 plugin at first run).
- The CDN serves bzip2-compressed blobs only; an uncompressed request is
  refused.
- TWO digest checks, not one: the loader (`OpenH264API::from_blob_path`) only
  asks "is this SOME Cisco release", so a wrong-architecture blob passes it.
  The fetcher pins per-platform sha256 digests (`CISCO_BLOB_SHA256`, taken
  from `openh264-sys2`'s own hash list, the exact set the loader enforces)
  and verifies BEFORE the cache write; a mismatch writes nothing at all.
- Knobs: cache under `~/.cerulion/openh264/`; `CERULION_OPENH264_BLOB` points
  at an existing copy (skips the fetch); `CERULION_OPENH264_FETCH=off` is the
  kill switch.
- CI runs the fetcher suite hermetically: the test build's feature selection
  turns the fetch off, so nothing opens a socket; the live CDN round trip is
  `#[ignore]`d and run by hand.

## 4. CI lanes

The viz-tests job in `.github/workflows/ci.yml` runs the whole viz tree on
Linux, split across a `viz` lane and a `vizd` lane. The macOS coverage runs the
same steps as `test-macos` shard 1. macOS coverage is load-bearing, not
symmetry: vizd is the desk daemon (macOS is its primary deployment), flakes in
this area have been macOS-only, and the Unix-socket / `#![cfg(unix)]` paths
differ per platform.

Default-cover rule: every step names a PACKAGE, never a test file, so a test
file added tomorrow runs automatically, the property that makes the job a
gate rather than a hand-maintained list that goes stale.

### The two lanes: parallel vs serial

Cargo runs test BINARIES sequentially, so cross-binary hazards (the iceoryx2
SHM singleton, the process-global rerun stream, tracing capture) are handled by
cargo itself. The remaining hazard is WITHIN one binary, and the two packages
differ there. Each package's lane below follows from the global state its own
test files touch:

- `cargo test -p cerulion_viz` runs PARALLEL, deliberately: it is the
  STRONGER gate, because it exercises the isolation the files claim in their
  own headers. Every real-iceoryx2 file uses an isolated per-test SHM root
  (`TransportManager::init_for_test`), and every process-global toucher
  confines itself by one of FIVE mechanisms. A new test that fits none of them
  belongs in the serial lane instead:
  1. a single-`#[test]` binary: the only two callers of `stream::set_stream`
     (which installs the PROCESS-GLOBAL rerun stream) and the TCP-port binder;
  2. a file-local mutex: `coordinate_frame_test`'s rerun lock,
     `sink_dispatch_test`'s skeleton-statics lock;
  3. the global is unreachable from the tests that RUN:
     `element_cap_bench`'s `#[global_allocator]` counter is armed only by its
     `#[ignore]`d arms;
  4. the sibling test touches no globals;
  5. the crate-level `#[cfg(test)]` lock, the lib unit-test binary's
     mechanism: every test that can reach the blueprint statics takes
     `test_support::blueprint_statics_guard()` as its FIRST statement (first
     statement ⇒ dropped last ⇒ still held while a worker's `Drop` joins its
     spawned thread).
- `cargo test -p cerulion_vizd -- --test-threads=1` runs SERIAL for three
  reasons: (a) `vizd_e2e_test.rs` is intra-binary parallel-unsafe without a
  blueprint mutex most of its tests must remember to take, a discipline a new
  test can silently omit; (b)
  `host_test.rs` mutates process env (`CERULION_RERUN_URL`), visible to every
  thread; (c) `live_backlog_test.rs` streams megabytes through a real
  proxy and its byte-occupancy oracle cannot share the process.
- `cargo test -p go2_tf`: pure codec, no globals, parallel.
- Extra steps: the OpenH264 fetcher suite (hermetic; the wiring pin runs in
  its own binary because it asserts a process-global consultation counter
  starts at zero), and a serial re-run of `video_decode_test` (two arms drive
  the process-global decoder-cache generation, and the decode arms share a
  rerun stream).

The job keeps its own cargo cache namespace: it builds under a different
profile than the other jobs, and its rerun-linking test binaries stay out of
the archive every other job pays to restore.

The dependency rules in `crates/cerulion_hygiene/tests/dependency_rules_test.rs` enforce
the build boundary from §1, with controls that fail loudly if a rule stops probing.

### Assertion discipline (each rule bought by a real flake in these suites)

- Time only the operation under test; never let a latency window contain
  tracing-capture setup, a schema-corpus parse, or a handshake.
- Rate/Hz: assert an absolute CEILING plus a ratio against the rate the
  publisher ACTUALLY achieved, never a band around a nominal. A band really
  asserts runner health (load only pushes measured rates DOWN); ceiling+ratio
  is stricter and load-immune, and it catches the decimation bug a band admits.
- Never assert a wall bound in units of a poll interval: macOS CI executes at
  background QoS, where timer coalescing charges slack PER WAKEUP. Bound a
  CONDITION in whole seconds instead; reproduce locally with `taskpolicy -b`.
- Exact-value frame oracles use per-frame lockstep (at most one frame in
  flight), never publish-N-then-drain; a queue's shape across an arbitrary
  drive/drain interleaving is not a property to depend on. Fix a flaky oracle
  by strengthening the stimulus, never by loosening the assertion.
- Cached surfaces (attribution, provenance) are polled to a deadline, never
  read once. An attribution poll includes a `discover`: `list` and `status`
  never refresh the snapshot.
- Time-driven verdicts in `vizd_e2e_test.rs` are reached through the daemon's
  `test-helpers` clock seams, never a sleep: `skew_monitor_clock_for_test`
  crosses a monitor row's settle window, `age_tap_observation_for_test` ages a
  quiet tap to just short of its streaming window, and
  `age_provenance_snapshot_for_test` ages the provenance snapshot past its TTL.
  The settle skew is a hand-written amount (an amount read from the shipped
  constant grows with it and lets a raised window pass), pinned at compile time
  to the shipped settle window. The tap age is a hand-written amount short of the
  streaming window; a raised streaming window only makes those arms wait longer,
  so the window itself is pinned at compile time at its shipped 5 s, as is the
  TTL at 3 s. The stopped-publisher arm stays on the real clock: it is the
  end-to-end catch for a live tap read idle on time watched rather than time
  since its last frame.

## 5. Test map

### `crates/cerulion_viz/lib/cerulion_viz` (lane: parallel)

| Test file | What it pins | Serial? | Prereqs |
|---|---|---|---|
| `archetype_inference_test.rs` | `log_pose`'s spatial ladder drawing the point rung, transport-free (the shape-inference render arms live in `sink_dispatch_test.rs`; the map is in this file's module doc) | no | none |
| `archetype_memory_test.rs` | walker → archetype builder → rerun memory-sink ingest | no | none |
| `decode_us_test.rs` | render-log decode timing reports THIS frame, never a stale or foreign one | no | none |
| `config_test.rs` | `VizConfig` parametrization oracles | no | none |
| `coordinate_frame_test.rs` | posing by coordinate FRAME: resolved composition, not chunk presence | file-local lock | none |
| `drop_latch_log_test.rs` | never-block drop-latch log discipline over a real blocking sink | no | none |
| `dump_companion_test.rs` | dump companion refused on live `RenderProof`, per archetype; returns on degradation | no | none |
| `element_cap_bench.rs` | the measurement behind `MAX_ELEMENT_INSTANCES` | `#[ignore]`d, by hand | none |
| `entity_path_collision_test.rs` | entity path is a function of topic identity; sanitizer collision rules | no | none |
| `layout_compose_liveness_test.rs` | compose compiler prefers LIVE topics (hand oracles) | no | none |
| `layout_compose_test.rs` | deterministic layout compiler | no | none |
| `layout_default_test.rs` | dynamic consolidated default layout + wall-clock default timeline | no | none |
| `layout_mapping_test.rs` | deterministic layout mapping | no | none |
| `marker_array_test.rs` | MarkerArray kinds + DELETE/DELETEALL clear semantics (incl. `*` arms) | no | none |
| `never_block_grpc_tcp_test.rs` | THE never-block pin over the real gRPC backpressure shape | single-test binary | none |
| `openh264_fetch_wiring_test.rs` | the decode path really consults the fetcher when a decoder is missing | own binary (global counter) | none |
| `openh264_live_fetch_test.rs` | the live fetch against Cisco's CDN | `#[ignore]`d, network, by hand | none |
| `reconnect_test.rs` | worker live-reconnect orchestration (the rerun client does not auto-reconnect) | no | none |
| `sink_dispatch_test.rs` | `dispatch_frame`: walk-by-hash → archetype table → memory sink | file-local lock | none |
| `tap_manager_test.rs` | `TapManager` attach/detach + drain→dispatch over real iceoryx2; wake-listener arms | no (per-test SHM roots) | none |
| `tf_drain_all_test.rs` | `/tf` accumulate-all drain; a latest-only read would drop sibling transforms | single-test binary | none |
| `tf_memory_test.rs` | TFMessage → rerun mapping, transport-free | no | none |
| `tf_source_e2e_test.rs` | producer → tf-sink → rerun memory sink over a real graph + iceoryx2 | single-test binary | none |
| `topic_view_identity_test.rs` | a per-topic view is titled by its topic and shows only that topic's data | no | none |
| `unknown_hash_diagnostic_test.rs` | the unknown-schema-hash diagnostic at the production render site | no | none |
| `video_decode_test.rs` | desk-side H.264 decode + latest-frame presentation | CI re-runs it serial | none |
| `video_h264_test.rs` | H.264 classification, SPS-keyed rendition demux, keyframe gate, VideoStream arm | no | none |
| `video_layout_test.rs` | an interleaved H.264 topic gets ONE spatial2d view (its default rendition) in both layout producers | no | none |
| `voxel_map_test.rs` | voxel-delta classifier and sink rung, the seven ops, lost-RESET healing, deterministic replay, the static entity tree and its child-scoped `Clear`s, a nested topic surviving a reset, the sink's tiles and frames, the reconnect re-arm through the sink, detach forgetting the map (sink and worker), trailing bytes counted and warned once, wall mesh counts and normals, colour ramp, trail, the no-coalesce rule, PNG `CompressedImage` as `EncodedImage` | no | none |

Roughly half the lane's tests live in the lib's own `#[cfg(test)]` modules
(the same modules that DEFINE the crate's process-globals) and confine
themselves via mechanism 5 above.

### `crates/cerulion_viz/bin/cerulion_vizd` (lane: serial, `--test-threads=1`)

| Test file | What it pins | Serial? | Prereqs |
|---|---|---|---|
| `catalog_events_e2e_test.rs` | event-driven sidebar: subscribe → upstream catalog change → unprompted push, over the real control socket | lane | none |
| `live_backlog_test.rs` | HARD GATE: the hosted proxy's live path never buffers image-class frames behind a slow viewer | lane | none |
| `cli_args_test.rs` | real-binary argv handling (`CARGO_BIN_EXE`) | lane | none |
| `convergence_adoption_test.rs` | STRUCTURAL: no control handler waits/polls (whole-`src/` walk); seam-adoption guards invisible to hermetic e2e | lane | none |
| `host_test.rs` | the daemon's rerun-endpoint hosting; mutates process env | lane | none |
| `live_only_history_test.rs` | HARD GATE: a fresh viewer gets the scene skeleton, zero temporal replay | lane | none |
| `sample_e2e_test.rs` | the `sample` verb end to end: decode oracles, ring armed by the first ask and gone after five seconds, `n` clamp, no attach side effect, oversize and undecodable rows, the 8-topic cap, additive compatibility | lane | none |
| `poll_period_test.rs` | the drain loop's period: observable, then paced | lane | none |
| `vizd_e2e_test.rs` | end-to-end daemon acceptance: attach/list/status/detach, attribution, `*` reflow arms | lane | none |
| `wake_drain_e2e_test.rs` | the drain loop blocks on the tap's wake listener (remote AND local production shapes) | lane | none |

New tests in `vizd_e2e_test.rs` that can touch blueprint statics must take the
file's blueprint-statics guard as their first statement; the serial lane hides
an omission until someone runs the binary parallel locally, so copy an existing
test's opening lines.

### `crates/cerulion_viz/lib/go2_tf`

In-module unit tests only (`src/lib.rs`): pure `TFMessage` codec, no transport,
no rerun, no globals.
