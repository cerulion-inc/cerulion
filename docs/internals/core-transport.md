# cerulion_core internals: transport, liveness, latches, gateway, network

Present-tense contracts for `cerulion_core`'s transport plane. Read this before modifying
anything under `src/transport/`, `src/wire.rs`, `src/wake.rs`, or the network/gateway
code. Companion: `core-scheduler-graph.md` (execution side), `core-testing.md` (full test
map). Code on `main` beats this document; when they disagree, fix the document.

## Host-owned node leases

`transport/plugin_lease.rs` provisions fixed lease rows before execution. Tokens
use process-wide lease generations that wrap and skip zero; context identities
remain nonwrapping. Each active row checks its generation, owner and direction
before a token can change a port or consume a frame. A row is claimed before
loan or receive, so budget refusal has no transport effect. Native sample owners
stay in the host and are returned exactly once.

`graph/node_host_abi.rs` validates cached schema layout facts before lending the
native mapping address. Accepted publish and receive calls borrow wire bytes in
place. Adaptive variable outputs may explicitly submit a node-owned spill payload
for a synchronous host copy. Submission retains the original loan on every result
until the writer is destroyed and `SPILL_RELEASE` returns its storage. A normal
finish consumes its admitted lease; malformed frames never publish or consume a sequence.
After any spill submission, only `SPILL_RELEASE` may terminate the lease. Malformed
submissions and releases without an attempt count one invariant failure; teardown
reclaims each leaked owner once. `INVALID_STATE` admission refusal preserves leases.
Read leases exclude snapshot, head mutation and restore of their port. Native
replay suppression returns output storage before writer validation or discard
accounting, preserving the existing sequence and replay-discard signal behavior.

Raw accumulation uses `AccumulatorSet`'s existing gather, order, loss, event and
state machinery. A fire offers one repeatable batch; indexed immutable frame
leases retain it until release. Per-port capture omits the outer input count and
restore preflights the entire canonical record before applying native restore.
Unwired declarations still bind: plain reads are empty, accumulation reports zero
frames, and an output loan refuses with its declaration name. Unbound output
bindings carry zero capacity; no native port or lease is created for them.
`node_host_abi_test` asserts downstream wire bytes, discard/sequence behavior,
spill lifetime, repeat views, state refusal and allocation-detector controls.

## Transport model

- ONE LONG-LIVED iceoryx2 node per process, owned by the `TransportManager`
  singleton (`get_or_init()`). Tests get isolation via per-test SHM roots
  (`init_for_test` / `build_for_test` / `generate_isolated_config()`), not via a second
  node.
- The opt-in `local-transport` feature selects
  `iceoryx2::service::local_threadsafe::Service` and `TransportKind::InProcess`;
  without it, the runtime keeps `ipc_threadsafe::Service` and
  `TransportKind::CrossProcess`. Local transport is for threads in one process:
  explicit cross-process initialization, detached pre-creation for other
  processes, non-empty process groups, and cdylibs with a different transport
  kind are refused. Cross-process cdylibs export `CERULION_ABI_VERSION`
  unchanged; in-process cdylibs encode their transport id above bit 16, so a
  host can refuse a transport mismatch during the ABI check.
- ONE EXCEPTION, and it is transient rather than long-lived: every dead-node sweep
  mints its own node. iceoryx2 carries `try_cleanup_dead_nodes` on `&Node`, and the
  cleaner deliberately does not hold the transport, so
  `transport/mod.rs::cleanup_dead_nodes` builds a node from a config with the
  implicit reaps disabled (`disable_auto_dead_node_cleanup`), which is what makes
  the explicit call the only reaper, and drops it when the sweep returns. The sweep
  runs every `LIVELINESS_CLEANUP_PERIOD_MS`, 2,000 ms in
  `graph/runtime.rs`, so a running graph mints one transient node every two
  seconds. A second LONG-LIVED node stays forbidden.
- `AnyPublisher` / `AnySubscriber` (`src/graph/node.rs`) are single-variant enums
  (`Ipc(...)`), not type aliases. The one-arm match is the dispatch seam a second
  transport backend plugs into with zero call-site churn, and the dispatch has to keep
  three properties while growing through it: no `dyn Trait` vtable, no heap allocation
  for the dispatch itself, and no `Arc<dyn Trait>` carried across a cdylib boundary,
  where a vtable pointer minted in one linkage unit is not safe to use in another.
- **One consumer read path**: every read goes through the iceoryx2 queue receive in
  `src/transport/subscriber.rs`. A single path is what keeps drop_oldest
  accounting-once, `sample(N)` decimation, cross-step held borrows, Err-replay,
  zero-alloc, and polled==live each proven once and maintained once, and it is what
  keeps a frame's shared-memory lifetime governed in one place. A bypass or raw-handle
  consumer read over the queue plane is not accepted: a second read path doubles those
  invariants and re-opens the use-after-reclaim class. The queue receive is also what
  buys the always-on observability plane (taps, `topic echo/hz`, recorder), so it is not
  overhead to optimize away in isolation. The lever for lower intra-process latency is
  chain-fused synchronous execution (see `core-scheduler-graph.md`).
- There is NO network path below `AnyPublisher`. Publishers do not perform network
  fan-out: a graph process does no post-send network work (stated at the send site in
  `transport/publisher.rs`), and a publisher carries no network config of its own. The
  SEPARATE gateway process owns the whole network plane, tapping produced topics for
  egress via listener-less data-only subscribers (see §Gateway and network plane).
- Macro-generated node entries (`<Name>Entry`, wrapping the user struct + a context,
  the `NodeEntry` implementors that hold these ports): `new()` constructs via
  `<Struct>::default()`, so it REQUIRES the node struct to implement `Default`; the
  macro injects `#[derive(Default)]` when the user has not derived it, so the bound
  surfaces as a derive error on any FIELD type lacking `Default`; `with_state(inner)`
  constructs with caller-supplied initial state (the seam for pre-seeded node state in
  tests and hosts).

## Wire format and framing

- 40-byte little-endian `WireHeader` (`schema_hash`, `total_size`, offset-table
  offset/count, `sequence`, `timestamp_ns`, `step_tag`), wire header version 2
  (`wire::WIRE_HEADER_VERSION`). Every boundary a frame crosses states that
  version: the iceoryx2 data service attribute `cerulion.wire_header_version`
  (defined on every service this build creates; an opener refuses another stated
  version and accepts, with a once-per-topic warning, a service stating none),
  the zenoh key namespace `cerulion_w2` plus the demand GET payload
  (`refused:wire-header` on a mismatch), the catalog's `wire_header_version`, the
  `cerulion-netd` banner, the iroh ALPN `cerulion/wire/2` and the bag schema
  descriptor (version 2). Every check is ONE-DIRECTIONAL: it runs in the newer
  process, and an older process reads no version, so it is not refused when it
  opens a service, demands a topic or reads a bag this build made. The supported
  configuration is one Cerulion release per machine (and one across machines that
  exchange frames). A bag recorded with version 1 descriptors has its user frames
  upgraded on read (`wire::upgrade_v1_frame_into`): per message on the message
  streams; on the frame walks, into ONE copy per reader, reserved at its exact
  size on the first walk and held for the reader's lifetime (refused above
  `LEGACY_UPGRADE_CAP_BYTES`, 2 GiB, naming `cerulion bag migrate`), because a
  walk's spans borrow from the reader; `BagReader::user_frames_as_recorded`
  walks the recorded bytes and builds nothing (`bag info` uses it). A frame with
  bytes after its declared `total_size` is upgraded with those bytes kept after
  it; one shorter than the header, or declaring a size past its end or below the
  header, is served unchanged and counted (`bag migrate` refuses such a bag). The canonical schema-hash recipe lives in
  exactly ONE place: `MessageSchema::schema_hash` (`src/codegen/schema.rs`). Never
  re-implement it. `MessageSchema::schema_hash_recipe3` is the previous recipe, the hash a
  recording made before recipe 4 carries; it shares the same body. The recipe identifier is the `HASH_RECIPE` constant
  (`src/trace/bag.rs`); an artifact with an absent recipe field means the original
  recipe.
- A data service created with a history floor (`TopicServiceConfig::create_history_floor`,
  set by every `rmw_cerulion` endpoint) also carries the attribute `cerulion.history_floor`.
  Its history is room for the deepest publisher that may open, not a request: a publisher
  port on it retains only its own history (`retain_own_history`, through the fork's
  `PortFactoryPublisher::history_size`; `cerulion_core`'s build script sets the cfg
  `iceoryx2_publisher_history` when the iceoryx2 it builds against reports that method;
  under an iceoryx2 without it, the released 0.10.0 or an earlier fork revision, every port
  retains the whole floor and the publisher warns once per topic). A subscriber port
  that asks for no particular history (a graph input, a Python subscriber, `topic echo` and
  `hz`) takes none from it; on any other service it takes the service history, capped at
  its buffer. An rmw subscription asks for its own: 0 when VOLATILE, its depth when
  TRANSIENT_LOCAL. The attribute marks the whole service, so on a topic an rmw endpoint
  created, a native publisher's declared history does not reach native subscribers either.
  Data-only taps (`bag record`, the viz daemon) do not read the attribute and take the
  service history either way.
- `create_keep_last_subscriber` checks the opened service's safe overflow
  setting before attaching the subscriber. The creator's setting determines
  whether a full queue replaces its oldest sample. The reader's local config
  may differ. Other subscriber constructors keep the service's queue policy.
- A data publisher whose own history request is above 0 is created with the iceoryx2 port
  name `cerulion.retains` (`transport::RETAINING_PUBLISHER_NAME`, set in `finish_publisher`,
  the one place every data publisher is built); a publisher that asks for none keeps the
  default empty name. The name lives in the service's dynamic config, so
  `TransportManager::topic_publisher_retain_marks` reads one flag per live publisher from
  any process, and the publisher's drop (or iceoryx2's dead-node cleanup, for a crashed
  process) removes it. It exists because the service history cannot say which publisher
  retains: it is the most any publisher on the topic may retain. `rmw_cerulion` resolves a
  BEST_AVAILABLE subscription from these flags. A publisher from a build without the
  name reads as one that retains nothing.
- Writer cursor contract (for anyone writing an independent frame reader): the
  variable-payload write cursor starts at `wire_fixed_size + 8·N` and only advances
  forward; a re-written variable field is appended at the tail, leaving interior dead
  bytes. `OffsetEntry.offset` is measured from `payload[0]` (immediately after the
  header), NOT from the start of the variable-data section.
- Alignment padding is initialized: primitive-array writers zero the bytes between the
  previous cursor and the aligned cursor before committing it, on the typed loan, slice
  set, first push and successful `fill_from` paths, and only after the capacity check
  (and any overflow spill) has succeeded; a failed or panicking producer commits no gap.
  Recycled slot bytes therefore never enter a published payload through an alignment
  gap, and byte-exact comparison sees a stable value there. Producers must still
  initialize every element they loan. Recordings made before this rule can carry
  nonzero gap bytes and may differ under byte-exact verification once their nodes are
  rebuilt; decoded field values are unchanged.
- Canonical element framing (arrays of nested messages, `string[]`): a self-describing
  encoding inside the offset table's variable payload: recursively-fixed elements ride
  back-to-back at the padded stride (no count); variable elements ride
  `u32 count` + per-element `u32 len` + headerless sub-frame; `string[]` rides
  `u32 count` + per-element `u32 len` + UTF-8. Both production ingress bridges (the DDS
  attach path's `CdrCodec::decode` and the rmw introspection bridge) build element bodies
  through the ONE shared `codegen::element_codec`; cross-validated by
  `crates/rmw_cerulion/tests/canonical_element_body_test.rs` (rmw encodes, the independent
  walker decodes, against hand-built byte oracles).
- `FrameWalker` decodes element framing with total, strict validation: non-canonical
  bytes degrade to `NestedArrayOpaque` (a loud text fallback), never a guessed element
  list. Its hostile-count budget (`count > remaining / 4` refuses) is output-equivalent;
  what it buys is WORK, so its pin (`frame_walker_count_budget_test`) uses an ALLOCATION
  oracle, not the verdict. Framing changes with an unchanged schema hash need a PAIRED
  producer/consumer rollout: nothing on the wire signals the framing vintage, and a hash
  skew (unlike a framing skew) is silent; no fallback renders.
- The codegen'd producer API for `Nested[]` / `string[]` fields is bytes-only
  (`<f>_bytes` / `loan_` / `set_` / `fill_from_` variants). Typed push accessors
  (`push_<field>(&T)`) are not supported.

## Publisher contracts

- **Commit-time sequence**: the wire `sequence` `fetch_add` lives in `OutputProxy::Drop`'s
  send paths; a discarded loan burns no sequence, so published streams are gap-free
  (pinned in `output_proxy_test`). Gap-free-at-commit holds on BOTH production publisher
  paths: `OutputProxy::Drop` AND the raw-frame ingress route (the DDS-attach bridge's
  `RawIngressRoute`), which owns its own commit counter; the rate estimate's
  sequence-delta numerator is valid only because both paths are gap-free. `publish_raw`
  itself writes the caller's header VERBATIM, so a caller-stamped sequence (the
  gateway/netd mirror re-injectors, the rmw serialized path) carries whatever the caller
  supplied; the rate estimate's floor fallback exists for exactly that case. General
  rule: any counter consumed at resource-ACQUISITION time leaks through every abort
  exit; consume at commit. The symptom of getting this wrong is phantom loss:
  sequence-gap detectors fire at the abort rate while completed-work counters match
  recorded artifacts exactly.
- **Self-drain**: the notifier delivers to EVERY listener on a topic's event service,
  including the publisher's own (each `CerulionPublisher` owns one for
  `SubscriberConnected`). `loan_proxy` and `publish_raw` both call
  `check_subscriber_events()`, which is GATED on the topic's live listener count: a
  change in that count arms a bounded run of drains, a drain that sees a transition
  disarms it, and a steady topic pays one relaxed load per publish. Under iceoryx2
  0.9.1 the drain was unconditional because an undrained listener filled its own
  AF_UNIX socket, after which every notify failed and was logged once per publish (a
  disk-filling flood on a many-topic robot); 0.10 removed that failure mode, and the
  remaining job of the call is late-joiner history. Oracle for a notify that does not
  reach every listener: `CerulionPublisher::notify_undelivered_count()`
  (log-level-independent); off-thread via `NodeHandle::notify_undelivered_count(output)`.
  Pinned by `notify_shortfall_iox2_test`, whose apparatus arm kills a consumer process
  to prove the condition is still reachable.
- **Notify elision**: the per-publish notify is skipped while the topic's live listener
  count equals the count the runtime has proven it owns; over- or under-count both fail
  safe to never-elide. A foreign listener attaching resumes notifies within one publish
  (the per-publish recheck is the self-heal); a bounded heartbeat notify is the
  wedge-proof backstop; kill switch `CERULION_NOTIFY_ELISION=off`.
  `CerulionPublisher::unannounced_publish` is the DEBT bit: set by an elided publish or
  an off-gate `publish_raw`, cleared by any real notify (a notify announces everything
  committed before it). The live-loop boundary resweep (`resweep_notify_elision`) fires
  only when debt is outstanding AND a foreign listener is present, and firing SPENDS the
  debt; the `live_n <= expected_n` early return deliberately does not consume it (that
  state IS the late-attach shape). After touching elision or the resweep, run
  `cargo test -p cerulion_core --test notify_elision_resweep_iox2_test --test
  notify_elision_iox2_test -- --test-threads=1`.
- **Connected count**: a sender that waits for a subscriber count and then sends once
  must wait on the count its OWN publisher sends by, not on the topic's. The data
  service counts a subscriber when it claims its slot and raises the change counter a
  moment later; the publisher's connection update, which every send runs first, acts
  on the counter. In between the topic-wide count is nonzero and a send reaches nobody
  (`Ok(0)` recipients, the frame lost). The fork's
  `Publisher::number_of_connected_subscribers` runs that update and counts the
  publisher's own connections; `build.rs` turns the fork's
  `DEP_ICEORYX2_CONNECTED_SUBSCRIBERS` into `cfg(iceoryx2_connected_subscribers)`, and
  `CerulionPublisher::connected_subscribers` reads it. `ServiceClient::server_available`
  / `server_count` and `IngressInjector::subscriber_count` read it, and keep the
  topic-wide count against an iceoryx2 without it. The count is per publisher, and a
  subscriber with a full queue is still counted. A read runs the update a send runs, so a
  publisher with history delivers it to a new subscriber during the read; the
  `SentHistory` wake still follows from `check_subscriber_events`. A connection that
  cannot be established is not retried by a later read while the subscribers stay as
  they are. The publishers use iceoryx2's default `Warn` degradation, under which
  iceoryx2 logs the warning and the count leaves that subscriber out, so a waiting
  caller polls on and a wait ends at its own deadline; the `Err` arm of
  `connected_subscribers` (read as no subscriber, after one warning) is reached only by
  a publisher built with `DegradeAndFail`. `TransportManager::topic_subscriber_count`
  stays the "is anything subscribed on this host" read. Oracle:
  `connected_subscribers_iox2_test` (fresh-publisher shape under a lowest-priority
  subscriber thread, history wake, availability).
- **Late-joiner history** is iceoryx2-native (`update_connections` / `pump_history` on
  the transport); there is no Cerulion-side heap history buffer. Subscriber
  `buffer_size` must be >= the requested history.
- **Incomplete-output discard** (`OutputProxy` dropped with unwritten declared fields):
  loud first-of-regime `error!`, sustained repeats downgraded to `debug!`, recovery
  `info!` only when something was suppressed (`OutputDiscardLatch`). The unconditional
  `total_discards` / `CerulionPublisher::output_discard_count()` counter never resets on
  recovery and is readable off-thread via `NodeHandle::output_discard_count(output)`.
  Native and stable nodes share the exact `OutputProxy` log messages and that same
  per-output latch: missing variable writes and nested flush failures retain their
  distinct messages, including schema, nested error detail and suppressed count.
  Stable nested detail is copied from an output-port diagnostic before its terminal
  discard; staging emits no log and changes no discard counter. The terminal logs
  once and clears its own detail. Admission refusals retain both lease and detail.
  A complete normal or adaptive-spill publish reports the native recovery line.

## Provisioning

- Every `shm_open` and `shm_unlink` call in `cerulion_core` goes through
  `posix_shm`: libc re-exports on Linux and macOS, file-backed objects on Android.
- Android event-trigger datagram sockets use the abstract Unix-domain namespace;
  SELinux governs access rather than filesystem permissions.
- iceoryx2 pool formula (`service/static_config/publish_subscribe.rs`):
  `samples_per_segment = max_subscribers × (buffer + borrowed) + retained history + loaned`,
  where the retained history is the service's history, or with the workspace's fork the
  publisher's own (`PortFactoryPublisher::history_size`).
  Slots are refcount-shared across connections; the `× max_subscribers` term is a
  worst-case wait-free bound.
- Declared `#[input(depth = N)]` buffers are behaviorally REAL (a 16-buffer retains 16
  frames); the topic ceiling is topology-derived. An opener requiring more than the
  ceiling is rejected by iceoryx2 itself, wrapped with an actionable message
  (`topic_buffer_sizing_test`).
- Graph-owned topics provision `max_publishers = 1` (single-writer); a rogue second
  publisher fails at port creation naming the contract. Degraded opens (pre-existing
  service with looser caps) warn exactly once per (topic, kind). Cross-graph same-topic
  publishing is refused by the active-publisher pre-check even when a pre-existing
  service's port caps cannot enforce it (`cross_graph_collision_iox2_test`).
- `max_subscribers` provisioning is exact: in-graph consumers + trigger-drain terms +
  `INTROSPECTION_SUBSCRIBER_HEADROOM` spare tooling slots (the headroom includes the
  standing liveness observer's slot; changing either number requires revisiting the
  other). Event-service listener/notifier caps derive from the LIVE data service's
  subscriber + publisher terms.
- Wake-listener budget: a graph-owned topic's EVENT listener slots are its DATA
  subscriber slots + 1, so any tap that can exist can always hold its wake listener:
  the data cap binds first; the wake listener is never the binding refusal.
- Holding multi-sample bursts needs `subscriber_max_borrowed_samples >= 3`, so owned
  topics CREATE their services at the borrow floor (two-phase open-then-create in
  `open_topic_services`). The floor is CREATE-side only, never an owner open
  requirement; a foreign shallow-borrow service is rejected loudly at build with the
  borrow-floor hint (`non_trigger_hold_iox2_test`).

## Taps and introspection

- **A latest-value input has no listener**: an input that declares no trigger is read on
  its own node's fire by the step's snapshot and is woken by nothing, so it is built without
  an event listener and the port that would sit in every publisher's notifier send loop for
  it does not exist. A `block` input keeps its listener, which is the safe direction. The
  elision bookkeeping moves with it: the gate compares a topic's expected in-process listener
  total against the live count for EQUALITY, so an input built without a listener is counted
  into neither, and counting one that was never created would hold the live count below the
  expected one for the life of the process and the topic would never elide again.
  `wait_for_message` on such a subscriber returns a named refusal rather than a silent zero
  or a block on a thing that can never fire; that entry serves subscribers a TOOL builds for
  itself, the `cerulion topic` observer being its caller in this tree, and is not how a node
  reads a declared input. Pinned by `latest_value_input_has_no_listener_test`, which reads
  the PORT SET rather than a publisher's failed-notify count, because 0.10 removed that
  observable at the source.
- `TransportManager::create_subscriber_open_only`: structurally cannot create services
  (data `.open()` gates first; a missing topic errors leaving ZERO services; no phantom
  event services). `topic echo`/`hz`/`info` route through it.
- `DataOnlySubscriber` (`create_data_only_subscriber`): opens ONLY the data service (no
  listener, no notifier) and is un-attachable to a WaitSet BY TYPE (durable
  compile_fail doctest in `subscriber.rs`). Capture taps (recorder, gateway egress,
  liveness) are data-only so a producer's `number_of_listeners()` never grows and zero
  failed notifies is structural. Taps have NO history: frames published before
  tap-attach are gone (drop-to-live is correct for remote viewing; tests must
  attach-then-publish). Per-tap errors are per-topic NON-FATAL: forward the partial
  drain, drop the tap, re-attach fresh.
- `DataOnlySubscriber::has_samples()` MUST stay non-consuming: the gateway's
  one-budget-per-pass egress drain closes its liveness baseline on this emptiness query
  against a queue it is still forwarding from. A readiness probe must not consume a
  frame: a consuming probe answers the same boolean while moving the data plane, so
  which frames a pass forwards, and when, would depend on whether anything asked.
  Pinned by `data_only_tap_iox2_test`.
- `src/wake.rs`: `WakeSource` (listener-only handle on `{topic}/event`, minted only by
  `TransportManager::create_wake_listener`) + `WakeSet` (block on N sources, fired
  indices ascending), a thin face over the WaitSet reactor. Wake-loop discipline: a
  wake is a SIGNAL, never a count: drain BEFORE waiting; the timeout keeps the loop a
  strict superset of polling; pace on `last_wait_blocked()`; an EMPTY source slice does
  not block. A wait that returns instantly with no deliverable frame must be paced
  before the loop goes round again: a topic whose event service is rung faster than it
  publishes returns every wait at once, and an unpaced loop then spins without bound.
  Pinned by `wake_set_iox2_test`.

## Flood-suppression latches

- `transport/failure_regime_latch.rs` is the repo's ONE shared suppression machine:
  `FailureRegimeLatch` + level-agnostic
  `RegimeDecision::{Loud, Suppressed, StillFailing}` (sites disagree on whether the loud
  arm is `warn!` or `error!`). Contract: loud first-of-regime; `debug!` repeats carrying
  the running suppressed count; a LOUD re-announcement at each DECADE of the running
  total; recovery `info!` once per regime iff something was suppressed; an UNCONDITIONAL
  `total_failures` never reset by recovery. Pure: callers map decisions onto `tracing`.
- The decade ladder is clock-free (a clock would make emission sequence wall-dependent,
  against replay determinism) and log10-bounded (a week of kHz failures ≈ nine lines).
  It exists because rmw-side counters sit behind the standardized rmw C ABI; no
  accessor can exist there, so the log is a ROS user's only window. A re-announced
  failure is not counted as suppressed; recovery reports exactly what was missed; a
  recovery never buys a still-broken peer a fresh quota.
- A diagnostic latch never wedges the path it observes and never silently resets its
  regime on a poisoned mutex (`lock_regime_latch` arm).
- `transport/drain_clip_latch.rs` (`DrainClipLatch`) builds on `FailureRegimeLatch` for a
  `block` input's drains that remove more frames than its credit word has queued. An outside
  writer's clipped drains interleave with the counted producer's clean ones, so a regime
  closes after a run of consecutive clean drains: 1 for the input's first regime, so its
  first clean drain closes it, and every close doubles the run the next regime needs, up to
  `CLOSE_AFTER_MAX` (65_536). An interleaved writer whose frames are `G < 65_536` clean
  drains apart opens at most `floor(log2(G)) + 2` regimes, and the first clip after 65_536
  clean drains in a row is loud again however many regimes closed before. Pinned by its unit
  vectors, a seeded fault for the cap under `oracle-mutants`, and
  `credit_block_iox2_test::an_interleaved_outside_writer_does_not_repeat_the_loud_line_per_frame`.
- The two demand wire header latch tables (`KeyedLatches` in `transport/network.rs`) are
  bounded in key COUNT (`KEYED_LATCHES_CAP`, 256) and key part LENGTH
  (`LATCH_KEY_PART_MAX_LEN`, 256 bytes, the ack peer set's limit). A key the table will not
  store reports through its shared overflow latch and is counted
  (`wire_header_refusal_latch_overlong_count` on the producer,
  `wire_header_refused_ack_latch_overlong_count` on the demander, surfaced on
  `GatewayRuntime` as `demand_*`).
- The demander's harvested producer identity set (`DemandGetState.identities` in
  `transport/network.rs`) is bounded in COUNT (`HARVESTED_IDENTITIES_CAP`, 256) and byte
  LENGTH (`HARVESTED_IDENTITY_MAX_LEN`, 256 bytes, the ack peer set's limit), and reclaims
  entries absent for `HARVESTED_IDENTITY_STALE_PASSES` (3) consecutive complete harvests
  so departed or withdrawn producers cannot permanently block replacement streams while
  partial harvests do not prematurely evict healthy producers. Incomplete or timed-out
  announce harvests (`query_announce_entries_with_completeness`) never advance the
  staleness counter or evict entries, and successful demand-GET grants (`ACK_ENABLED` in
  `record_ack`) refresh an already-harvested producer's liveness so working streams are
  never evicted. Self-identity filtering runs first; an identity already in the set is
  idempotent at the cap. Any refused identity is counted
  (`harvested_identity_overflow_count` and `harvested_identity_overlong_count` on
  `DemandGetState` and `GatewayRuntime`) and reported through a shared `FailureRegimeLatch`
  (`harvested_identity_overflow_latch`).
- Three older latches predate the shared machine, each serving one site:
  `graph/drain_latch.rs` (pre-step drain warnings), `transport/output_discard_latch.rs`
  (incomplete-output discards) and `transport/notify_delivery_latch.rs` (notify-delivery
  shortfalls). They stay as they are. A new failure regime builds on
  `FailureRegimeLatch` rather than migrating one of the three or hand-writing a fourth.
- `transport/frame_drop_latch.rs` is the reporting layer for per-frame take-path drops,
  split into two independently-latched conditions: schema-hash mismatch (definition
  disagreement) and short envelope (framing disagreement), each on its own latch so
  neither regime swallows the other's loud head. `FrameDropSite` chooses the noun AND
  the structured field key: `topic=` for messages, `service=` for services; operators
  grep by key. Every consumer of the shared machine logs the total as
  `total_failures=` (one grep answers "how bad has this got"); WHICH condition is
  carried by message text + `kind=`.
- `transport/notify_delivery_latch.rs` adds `ListenerCountTiming`: the caller DECLARES
  when it read the listener count. Read BEFORE the notify → believed immediately (an
  attaching listener cannot inflate it). Read AFTER → must persist across two classified
  notifies before warning/counting (an attaching listener in the notify→read window
  fabricates a shortfall on a healthy graph); the armed suspicion forces the next
  classification. The seam takes a `NotifyListenerCount` enum, never `Option<usize>`:
  the timing is carried by the variant, never inferred from whether a count is present.
  The
  cost, stated in the module docs: on a quiescent unarmed producer the counter reads 0
  until the next publish; 0 means "nothing CONFIRMED", not "nothing seen".
- Test discipline for all latch pins: every predicate asserting a suppression line's
  presence or count matches the LEVEL TOKEN as well as the message; a text-only filter
  passes a variant where the suppressed arm emits at the loud level.

## Data-flow liveness (`transport/liveness.rs`)

- Why it exists: a DDS-attach bridge registers one publisher per discovered topic at
  build time, so publisher counts read the same for a streaming and a dead route;
  liveness must be measured from observed frames, not port counts. The headline test
  asserts both facts in one body (`topic_liveness_iox2_test`).
- `TopicLivenessObserver` holds long-lived, budget-bounded, listener-less
  `DataOnlySubscriber` taps feeding a shared `LivenessTable`; the gateway's catalog verb
  stamps `TopicLiveness { last_frame_age_ms, observed_for_ms, frames_observed }`,
  classified by the pure `LivenessState::{Streaming, Idle, NoData, Unknown}`. Taps must
  be long-lived: a tap attached at serve time drains zero already-published samples (the
  late-joiner pump rides the event service, which a data-only tap never opens); retained
  history reaches a fresh tap only when the publisher's next send (or another
  subscriber's connect) runs `update_connections()`. Kill switch:
  `CERULION_TOPIC_LIVENESS=off` (exact match, `LIVENESS_ENV`) disables the observer
  entirely; absent/empty observes silently; ANY other value leaves observation ON with a
  loud warn; a typo never silently disables (or silently keeps) the observer.
- **Dating rule (stamp advancement)**: publisher clock vs publisher clock, never the
  observer's. Each record keeps `max_stamp_ns`; a batch dates the topic only when its
  newest stamp EXCEEDS that maximum. The FIRST batch after any attach is a BASELINE
  (banked into `frames_observed`, never dated; it could be a retained-history flush);
  the baseline stays OPEN until a drain observes an empty queue
  (`DrainObservation::queue_emptied`, OBSERVED via `has_samples()`, never inferred from
  `drained < budget`, which is unreachable at budget 1). Ages are observer-clock
  arithmetic; the shipping deployment has publisher and observer on unrelated clocks.
- **Epoch reset**: `max_stamp_ns` is not monotone; a stamp regression is evidence of a
  new clock epoch (restarted worker whose virtual clock restarts at zero). The reset
  fires on `regressed && !baseline_open && (quiet_long_enough || sustained)`. The
  silence gate is `now − last_nonempty_drain >= REGRESSION_RESET_MIN_GAP_NS` (twice the
  sweep interval; zero-frame drains do not re-anchor it). `sustained` requires ALL of:
  every drain in the window saw exactly ONE publisher; at least
  `SUSTAINED_REGRESSION_MIN_EMPTIED_DRAINS` emptied drains; span >=
  `SUSTAINED_REGRESSION_MIN_SPAN_NS` (const-asserted strictly greater than the silence
  gate, so it can never pre-empt it); ascending stamps. Both guards exist because a
  re-flush chunk and a restarted run are stamp-for-stamp indistinguishable: adopting a
  re-flush prefix lowers the bar and a later chunk of the same backlog would date a dead
  route. A lull-free single-writer restart heals in ~1 s + one advancement on BOTH
  planes (pins: `a_lull_free_restart_dates_again_within_the_confirmation_window`,
  `gateway_iox2_test::a_lull_free_restart_resets_the_epoch_on_the_demand_plane`).
  Epoch reset does not cover `multi_publisher_topics` topics, or a topic whose drainer
  is saturated at restart time.
- Degradation: UNKNOWN (`None`) is never conflated with dead; a report requires a
  currently-active observation (un-attachable tap, past-budget, disabled observer, LOST
  tap all serve `None`, never a frozen verdict). `frames_observed > 0` forbids `NoData`
  (a produced topic is at worst `Idle`). Budget policy: incumbents are never preempted;
  slots ARE recycled (a hand-off or drain failure frees one for the canonically-first
  tapless topic).
- **Rate estimate** (`TopicLiveness::rate_estimate:
  Option<TopicRateEstimate { millihertz, is_floor }>`, additive on the wire; absent
  decodes to `None`, never a fabricated 0 Hz): the numerator is the publisher's commit
  SEQUENCE delta (frames drained are clipped by the shallow tap; a frames basis pins
  every fast topic at the derived `RATE_FLOOR_BASIS_CEILING_MHZ`); the denominator is
  the OBSERVER's clock (a count belongs to no clock domain; publisher stamps cannot
  serve; a worker's gating clock is logical, not wall). A stalled-sequence window
  (`publish_raw` writes the caller's header verbatim) falls back to counting frames and
  sets `is_floor`; render as `>= N Hz`, never a measurement. Any drain seeing other
  than exactly one publisher (`writers_seen`, UNKNOWN included) closes the window on the
  floor basis; the trust bit re-arms per window. Windows: minimum span
  `RATE_ESTIMATE_MIN_WINDOW_NS`, capped by `RATE_ESTIMATE_MAX_AGE_NS`; a
  silence-spanning window is DISCARDED (never a diluted average); a rate is served only
  while the topic classifies `Streaming`; a stopped stream drops its rate rather than
  decaying one. Window guards: a baseline burst (possible retained-history flush) and an
  epoch reset only RE-ANCHOR the window (they contribute nothing), so a dead route's
  flushed backlog never renders as a live stream; a sequence regression beyond
  `RATE_SEQ_RESET_TOLERANCE` discards its window (a restart or counter wrap), while
  in-tolerance backward jitter is absorbed by a saturating delta. Accepted cost: topics
  with period between the serve horizon and twice it read `Streaming` most of their
  period while carrying no rate. The desk side speaks the same field: vizd's own tap
  (`TopicStat::liveness`) carries its wire-sequence rate (`desk_rate_estimate`, never a
  floor) on `discover`/`list`/`status` rows alike, so a tapped LOCAL topic reports the
  number `status.hz` measures rather than UNKNOWN; untapped local topics stay UNKNOWN.
- Cost contract: zero publisher-hot-path cost; exactly ONE gateway subscriber port per
  topic: a demanded topic's liveness rides the EGRESS tap (`set_externally_observed` +
  `note_frames`), and `drive_once` releases the observer's tap BEFORE the egress attach
  so egress can never be starved. A dead egress tap ends
  the observation riding it (UNKNOWN, not frozen). Observer taps open at
  `LIVENESS_TAP_BUFFER_SIZE`, not the topic ceiling, so `frames_observed` is a true
  lower bound while ages stay exact.

## Gateway and network plane

- The dynamic egress registration service reserves at least one iceoryx2
  node slot for each writer and reader port when it is created. A process
  registers any number of topics through one control publisher. Upgraded
  readers and writers can join a service created by an older process if it
  has room. The service keeps its original node limit until its last holder
  releases it and a new service is created.

- A graph build starts NOTHING network. The graph process is network-free; the gateway
  is a SEPARATE process driven from the pure `compute_gateway_plan` → `GatewayRuntime`.
  Plan derivation: explicit `network:` block ⇒ allow-list egress + topic announce
  tokens when LAN access is open + resolved ingress table; permissive ⇒ allow-all
  egress, with produced-topic announce tokens declared only when LAN access is open; an ingress
  topic nobody consumes refuses loudly naming the topic + fix
  (`network_graph_wiring_test`).
- `GatewayRuntime` owns one graph's network plane: announces produced topics when
  LAN access is open, hears
  remote DEMAND tokens, forwards demanded topics' SHM frames to zenoh via listener-less
  taps (egress), re-injects declared ingress topics into local SHM. The zenoh payload is
  the Cerulion wire frame VERBATIM (no envelope); ONE network task serves all topics.
- Egress puts run OFF the drive loop (`transport/egress_send.rs`): the drive pass drains
  each tap into that topic's bounded `EgressLane`, and the lane's own sender thread makes
  the zenoh put. Reliable puts use `CongestionControl::Block` (zenoh's `Drop` default
  discards at the sender and still returns `Ok`); best-effort puts use `Drop` (zenoh
  treats every best-effort message as droppable anyway). A full reliable lane REFUSES the
  new frame (counted, `FailureRegimeLatch`-logged naming the topic); a full best-effort
  lane drops its oldest. The bound is the entry's declared `send_queue`, else the tap's
  depth. Counters: `queued + in_flight + forwarded + dropped + refused + failed +
  discarded` covers every frame offered. `forwarded` counts puts that returned `Ok`; two
  losses stay invisible because zenoh 1.10.1 returns `Ok` for both: a best-effort frame
  discarded inside the transmit queue, and a `Block` put that waited out
  `wait_before_close` (zenoh then also closes the link to that peer). `LossReport`
  logs every 10 s per topic whose losses rose (WARN for refused/failed, INFO for
  best-effort drops alone), and the gateway logs totals on drop;
  netd's `status` carries `EgressStats` for its own gateway only (a `network:`-block run
  uses the per-run child, which reports by log).
- The sender holds the egress-pass guard (shared) across each put and re-checks the flag
  under it, so `set_lan_access(Paired)` still returns only after every put that saw the
  flag ON. Cost: a close during a stalled `Block` put waits for that put (up to
  `wait_before_close`), and because std's `RwLock` queues new readers behind a waiting
  writer, the drive pass and the other senders wait with it. No frame is sent wrongly in
  that window (every flag is already OFF). Topics to the SAME peer share zenoh's
  per-priority transmit queue (`stage_in` mutex held while a `Block` push waits), so a
  congested link slows every topic on it; lanes keep the wait off the drive loop and off
  other links.
- Ingress validates `total_size` + `schema_hash` on every received frame BEFORE
  re-injecting; a mismatch is counted (`ingress_stats`), never delivered. Re-injection
  is byte-identical including header `sequence`/`timestamp_ns`.
- The egress/ingress loop is STRUCTURALLY impossible, not policed: a normal publisher is
  network-free and registers no flag; only the gateway registers a flag, only for an
  announced egress topic; an ingress publisher never taps out. Ingress+egress on one
  topic is refused loudly; ingress on a topic owned by a live single-writer producer is
  refused (the slot is taken).
- `register_ingress_topic` / `unregister_ingress_topic`: the session is lazy (first
  register opens it and starts the liveliness watch); the watch is latched-idempotent
  (refcounts never stack); teardown releases the mirror's local data service (freeing
  the single-writer slot), removes the topic from the `self_ingress` exclusion set, and
  the full register→unregister→register cycle succeeds. Unregistering a never-registered
  topic and double-unregister each error loudly.
- Mirror provenance (`transport/mirror_registry`): re-injectors register
  `(canonical topic, origin robot)`; the fold (`MirrorStreamRow`,
  `partition_local_topics`, `attribute_local_topic`, `merge_attribution`) lives here,
  in core, not the CLI, because multiple consumers need the same fold. Interactive
  surfaces use the unchecked windowed gather (transient staleness self-heals); any
  DURABLE artifact must use `gather_mirror_provenance_checked` →
  `MirrorGather { records, completeness }`; an empty windowed-listen answer is NOT
  evidence of absence. A writer with an empty record map still sends a bare PRESENCE
  frame so it can be heard; older readers count it malformed and ignore it (intended).
- Network source identity (`transport/mirror_origin`) is independent of that
  best-effort robot attribution. Current network injectors register a verified
  event-service marker before exposing data, and retain its notifier until after
  their publisher drops. Full topic attributes verify name-hash collisions;
  malformed reserved markers fail closed. CLI local source selection and listing
  use this marker even when attribution failed. Raw local DDS/bag injection
  and the low-level `NetworkManager::register_ingress` compatibility API remain
  unmarked; all network ingress bridges (`register_ingress_topic`,
  `register_run_ingress_topic`, `create_remote_ingress_injector`) carry the
  marker before exposing data and retain it until after publisher teardown so
  another serving plane on the machine cannot re-export an imported topic as a
  local producer. `register_run_ingress_topic` additionally carries a companion
  run-ingress marker (`/__cerulion/run_ingress/`, dropped before the publisher
  so a replacement publisher cannot attach while the marker is present) so local CLI observers (`is_run_ingress`) can
  attach a read-only subscriber in either scope without taking a
  `LocalObservationLease` or asking `cerulion-netd` to open a second writer.
  Refusals are role-specific: `MirrorIdentity` for a
  re-injector, `LocalObservationLease` for a local observer (the lease loser or
  listener-quota arm), `MalformedMirrorMarker` for a reserved marker another
  process left unreadable (names the service and the `cerulion clean` remedy). Older
  unmarked producers without attribution require upgrade/restart before local
  source selection can distinguish them.
- Explicit local observations hold a marker listener lease until after their
  data subscriber drops. Remote constructors register their notifier before data
  creation. Both roles fence (`SeqCst`) after registration and before counting
  the opposite role; an occupied opposite role refuses construction and drops
  only the newly owned port. This is cold admission, with no frame-path polling.
  The pinned healthy event containers register owner cells before returning and
  count them after the fence; listener/notifier release and dead-node recovery
  use `ReleaseMode::Default`, never the registry's `LockIfLastIndex` fast path.
  Concurrent local/remote creation may both refuse; there is no timing retry.
  Origin notifier capacity remains 64. `max_listeners` is deliberately omitted,
  preserving configured creation capacity (native default 16) and existing
  open compatibility without a requested minimum; quota failure is explicit.
  Listeners alone do not classify a topic REMOTE. Automatic local reads acquire
  no lease. The lease and private CLI wrapper add no publisher/subscriber FFI
  fields, wire changes, or data delivery work.
- A policy marker (`transport/egress_scope`) or mirror marker whose last holder
  is dropping it reads as `IsMarkedForDestruction` until iceoryx2 removes its
  files. Every caller of the open-only checks
  (`TransportManager::remote_topic_allowed`, `is_network_mirror`,
  `network_mirror_topics`, `retain_local_topic_scope`) names a `TeardownWait`.
  `Bounded`, for a request on its own thread or task (remoted act verbs, its
  wire-plane demand and schema reads, CLI commands), opens the marker again
  within `transport/marker_teardown`'s budget, 20 opens 25 ms apart, counted
  rather than timed, and refuses naming that budget only when the state
  outlasts it. `Never`, for a check on the process's zenoh session callback
  (the demand authorizer, catalog and schema GETs, the permissive demand
  probe), a listing filter (remoted's catalog and peek, rcpd's graph feed) or a
  loop that serves other work (raw port creation on a node's executor thread,
  rcpd's journal refresh), opens once and refuses at once naming the teardown, so a marker whose holder died
  mid-removal never stalls unrelated traffic. The open-or-create paths keep
  iceoryx2's own wait for that state, which ends with the node's creation
  window; a refusal at its end names the window. Every other open error
  refuses as before. Oracle tests: the `marker_teardown`, `egress_scope` and
  `mirror_origin` unit tests, which inject the teardown through the open seam
  and pin one open for `Never`.
- Rmw graph registry (`transport/rmw_graph_registry.rs`, `/__cerulion/rmw_graph`, the
  gather doorbell `/__cerulion/rmw_graph/event`, and the change-notification event service
  `/__cerulion/rmw_graph/change`): a process that lists its rmw endpoints holds
  one `RmwGraphWriter` (`TransportManager::open_rmw_graph_writer`). It is a handle that
  keeps the manager alive, not a manager field, so the pinned manager layout does not
  move. `add`/`remove` count endpoints per `(topic, type_name)`; the publisher opens on
  the first call, and a failed open keeps the counts and runs again on the next call.
  The writer id is the publisher id, and a gather drops a frame whose writer id is not
  its sender's publisher id. A change sends the snapshot (one generation, one or more
  parts); the pump sends again on a doorbell ring or every 500 ms. On `add`, `remove`,
  `retire`, or non-empty `Drop`, the writer notifies `/__cerulion/rmw_graph/change` after
  committing the snapshot (skipping when `total_listeners <= local_watchers`, tracked
  out-of-line by node id so `TransportManager`'s layout stays fixed). Periodic republishes
  and gather doorbell rings never notify the change service. `TransportManager::watch_rmw_graph_changes`
  starts an `RmwGraphChangeWatcher` that blocks in `poll(2)` alongside a local shutdown
  doorbell and kernel process-exit monitoring (`pidfd_open` on Linux, `kqueue`
  `EVFILT_PROC` `NOTE_EXIT` on macOS) so remote endpoint transitions and abrupt writer
  exits wake listeners with zero idle CPU and coalesced bursts. One send carries at
  most `send_budget(listed publishers)` parts (an even share of half a reader queue, so
  a queue holds two sends of every writer) from a cursor that moves on by every part
  sent, so a snapshot larger than the 128-frame queue still lands whole within
  `parts.div_ceil(budget)` sends. A test that counts the sends one ring causes holds the
  interval sends with `hold_timed_sends_for_test` (`test-helpers`), because an interval
  send that ends just before a ring is answered adds a second send to the count.
  `gather_rmw_graph(own_writer, window)` waits only for
  the listed publishers whose owner node is not `Dead` when the gather starts, minus
  `own_writer` (`required_writers`); it reads the node list once and never reaps, and
  reads the publisher list on each pass, so a writer that leaves the list mid-gather
  stops being required. No required writer: `Settled` at once, no ring. A gather rings at
  most once per drain pass (`next_pass`): again as soon as a pass brings a frame of a writer
  that is not whole yet, with 1 ms between passes, else once every 20 ms; so a snapshot of many sends is
  paced by the writer's answers, not by 20 ms per send. `RmwGraphGatherWindow` ends a
  gather that has not settled after `idle` with no progress or at `limit` in all
  (`time_left`); `fixed(d)` sets both to `d`. Static config and frame v1 are
  fixed for the two service names; a change takes new names. The consumer is
  `rmw_cerulion`: one writer per process
  (`Runtime::graph_registry`, none in a replay) and one gather per
  `rmw_get_topic_names_and_types` (`docs/internals/rmw.md`).
  An RMW publisher holds an event service named `/__cerulion/rmw_publisher/v1/<port id>`
  with the data port ID in hexadecimal. The static attributes carry the topic, type,
  node name, namespace and QoS. Readers inspect `{topic}/data` via `Service::details` and
  list marker services via `Service::list` without opening `{topic}/data` or taking a
  node slot, matching each marker's live owner node against `{topic}/data`'s live nodes.
  Lookup failures propagate as errors rather than silent partial results; absence of
  `{topic}/data` is an empty result. Destroy drops the marker even if an outstanding loan
  keeps the data port alive. Neither topic frames nor native ports alone identify ROS
  publishers.
- Run registry (`transport/run_registry.rs`, `/__cerulion/runs`): exactly one record per
  run for its whole life: no register/unregister, only `set_state` (`Live` → `Ending`).
  `Ending` is a LAST WORD, not a durable state: a fresh-subscriber poll structurally
  misses it; consumers read it with the long-lived `RunWatcher`, never a one-shot
  gather.
- Hosted runs (`transport/hosted_runs.rs`): an embedded host has no registry record and
  no run directory, so it serves its run from memory.
  `NetworkManager::hosted_runs().host(run_id, run)` lists a `HostedRun` (its entry and
  its `live` flag) and returns a `#[must_use]` `HostedRunGuard`; dropping the guard
  withdraws it. Hosting the same `run_id` again replaces the run, and the old guard then
  withdraws nothing. The served state comes from `live` at serve time: `Live` while set,
  `Ending` once the host clears it, until the guard drops. The entry is checked again through `RunEntry::new`
  and is always served under `run_id`; one that fails the checks is named in
  `undescribable` with its reason, which demotes a `settled` verdict. The `runs` verb
  keeps its order (access gate, registry gather, run directories) and folds the hosted
  entries into the same reply through the one `run_id` dedup (the later start survives;
  on a tie, the gathered entry). A refused GET never reads the slot; a failed gather
  still serves the hosted runs, with `not_established`. Only a declared query surface
  serves them (`NetworkManager::has_query_surface`): a deny-all, ingress-only gateway
  declares none, so a run hosted there gets no reply.
- Cross-machine data-plane diagnosis: `crates/cerulion_core/tests/cross_machine_data_plane_harness.rs` is the
  standing two-machine A/B harness (env-driven robot/desk roles; ignored, never run in
  CI; run per its module docs on a live machine pair). It models the shipping asymmetric
  link (the robot LISTENS, the desk DIALS) and MEASURES whether frames cross. Reading:
  BOTH counters climbing (the robot-local `forwarded` and the desk-side `sub_received`)
  means the data plane is healthy end to end; desk `sub_received == 0` while the
  robot-LOCAL `forwarded` climbs localizes the break to the wire/route (or the
  re-inject), NOT the producer or the SHM tap.
- zenoh operational facts the plane is designed around: liveliness subscribers see only
  post-subscription declarations unless `.history(true)` is set (without it a restarted
  gateway under an already-declared demand never egresses, silently); link formation is
  order-sensitive: connect AFTER the listener accepts (tests gate on a bounded TCP
  probe first); liveliness tokens carry no payload and liveliness GETs deliver no
  attachments; metadata is KEY-ENCODED and the key space is the version boundary. The
  zenoh version pin is security-motivated: before any bump, check `zenoh-transport`'s
  `lz4_flex` requirement against the RUSTSEC-2026-0041 patched ranges (the requirement
  is `zenoh = "1"`, so bumps are lockfile-only).

## iceoryx2 0.10.0 platform facts (source-verified; pinned `=0.10.0` exactly)

- An event is a shared-memory counting bitset plus a one-byte AF_UNIX SOCK_DGRAM
  doorbell. The event id and its repeat count live in the bitset; the datagram carries
  no id and exists only to wake a blocked waiter. Every wake is still a kernel crossing
  and there is still no SHM word to monitor-wait on (hence Cerulion's own doorbell, see
  the scheduler dossier).
- A notify whose doorbell buffer is FULL is swallowed, not refused, and a notify into a
  listener that already holds an unconsumed wake skips the send entirely. So an
  undrained listener costs a producer LESS than a drained one, and it can never
  degrade into a per-publish failure. Under 0.9.1 the id rode in the datagram and an
  undrained listener filled its socket, after which every notify failed and was logged
  once per publish; several drains in this tree existed only for that and are gone.
- A listener walks one bitset entry per id in the service's `event_id_max_value` space
  on EVERY wait, whatever is pending. The library default is 255; every Cerulion event
  service is created with the highest id the transport mints (6), which is what makes a
  poll that finds nothing cheap. A creation site that omits it restores the wide walk
  for every later opener of that service, so `event_id_ceiling_iox2_test` walks the
  source for one.
- The wait API is `Listener::{try,timed,blocking}_wait(callback)`: one call empties the
  queue, the callback fires once per DISTINCT id carrying a repeat `count`, and the
  return value is the number of activations delivered. Counting callback invocations is
  NOT counting notifies; read `count`.
- The stale resources of a dead port now include its on-disk port tag, so a publisher
  destroyed while a loaned sample was leaked no longer strands its node directory.
- There is NO native receiver-side drop counter; eviction is silent in the sender's
  overflow queue. Drop accounting is inferred from wire-sequence gaps (Cerulion stamps
  `sequence` per publisher). Subscriber queues are per-(publisher,subscriber)
  connections (independent capacity/eviction, strict per-connection FIFO); eviction is
  an unreliable oracle for over-publish assertions; use a shared mirror instead.
- Liveliness is POLL-ONLY (`number_of_publishers()`); a crashed publisher's port lingers
  until dead-node cleanup. Auto dead-node cleanup is DISABLED on every config a
  `TransportManager` node is built from: the liveness probe's same-process fast path
  keys on a per-LINKAGE-UNIT id, so a dlopen'd cdylib's own iceoryx2 copy can judge the
  LIVE host dead (POSIX record locks never conflict within one PID) and reap its
  services. Crash recovery is one explicit `try_cleanup_dead_nodes` sweep at
  host-singleton init; the runtime liveliness sweep uses the explicit API
  (`dead_node_cleanup_config_test`). Any service lifecycle op from cdylib-resident code
  is a reap hazard unless the flags are off; only a real dlopen'd run can catch it.
  On macOS and FreeBSD, removing a dead node's `/tmp/<name>.shm_state` files BEFORE the
  node is reaped is silent under 0.10: the sweep reports success and takes the registry
  entry off, while the segments stay in the kernel under a name nothing can reconstruct
  (0.9.1 propagated the failure and left the entry behind, which was at least visible).
  The reclaimer's order, object unlinked first and the file second, is what keeps that
  from happening (`reclaim_ordering_test`). 0.10 also asks macOS to set permissions on a
  shared-memory object, which it refuses with EINVAL (`Unable to update permission
  rw-------`); the line is noise rather than a failure, since creation carries on past it.
- `AllocationStrategy::Static` pools are LAZY demand-paged tmpfs: resident RAM = pages
  written, not pool size; oversizing is latency-free; oversize generously. NOT free on
  Windows (eager commit) or under `mlockall` / `RLIMIT_AS`. Shmem-THP inflates residency
  up to 512×, hence the `MADV_NOHUGEPAGE` create-hook.
  `shm_guard_madvise_iox2_test` checks that the hook really applies: it creates an
  oversized iceoryx2 publisher (firing `shm_guard::advise_shm_pools_no_hugepage`), then
  reads `/proc/self/smaps` and asserts every shared `iox2_` pool mapping carries the
  `nh` VmFlag. It needs a real `/proc/self/smaps`, so it is Linux-only and `#[ignore]`d;
  run it by hand on a Linux host.
  Built against the iceoryx2 fork that advises each shared memory block as it is
  mapped (`DEP_ICEORYX2_SHM_ADVICE_AT_MAPPING`), the fork applies
  `MADV_NOHUGEPAGE` and `MADV_DONTFORK` inside `create_mapping`, before the
  block's creator can write to it, and
  `shm_guard::advise_shm_pools_no_hugepage`, which the three create hooks
  (`finish_publisher`, `finish_subscriber`, `create_data_only_subscriber`)
  call, returns before the `/proc/self/maps` scan on Linux and Android. A
  block a subscriber maps later, on its first `receive`, is advised as it is
  mapped; with the scan it waited for the next port creation. The fork records each `MADV_DONTFORK` outcome, and
  `sweep_birth_exclusions_at_arm` adds those outcomes, failures included, to
  the birth ledger. Built against the released iceoryx2, the scan stays.
  macOS keeps the scan either way. `PowerOfTwo` breaks the zero-alloc gates and has a
  hard realloc-lifetime wall.
- macOS select() path: any fd NUMBER >= 1024 entering a WaitSet aborts the process (the
  fd number, not the count). Host-attached fds are guarded; iceoryx2's internal fds are
  not; keep macOS many-topic recordings modest until the upstream kqueue fix.
- The global management segment's name carries the iceoryx2 version:
  `<prefix><id>_node.0_10_0.global_mgmt`. Two iceoryx2 versions on one machine therefore
  keep SEPARATE node registries and cannot see each other's services at all, with no
  error on either side. The discriminator is the PATCH level, so a future 0.10.1 fleet
  would partition from a 0.10.0 one the same way. The practical rule is that every
  Cerulion process and every node library on a machine must be built against the same
  `cerulion_core`, which `CERULION_ABI_VERSION` now refuses at load. The mapping lives
  outside the usual SHM root (`/tmp/`, whatever `root_path` says) and is reclaimed by
  the `.shm_state` walk, which is keyed on the config PREFIX and is unaffected by the
  version in the middle of the name (`isolated_root_evidence_test`). Crashed runs also
  leave stale `*.event` sockets under `/tmp/iceoryx2/` (not `/dev/shm`); sweep both
  locations.
- On macOS and FreeBSD a state file on that segment that names absent shared memory, or
  an empty one (a process stopped between writing the file and creating the segment),
  made the released `open_or_create` retry open ("does not exist") and create ("already
  exists") forever, so every node creation in the namespace spun at full CPU. The
  workspace builds against a fork revision that bounds the retry by the builder timeout:
  node creation now fails after the config's `creation_timeout` (1 s by default) with
  `UnableToGenerateUniqueNodeId`. Every `TransportManager` constructor returns that as
  `TransportError::NodeCreation`, whose message names `cerulion clean`; the singleton
  stays unset, so a later call tries again. The fork does not remove the stale file.
  `cerulion clean` removes it when no node is registered in the namespace and the file
  is provably unused: its named creator is gone, or, for an empty file, it is older
  than `EMPTY_STATE_FILE_MIN_AGE` (24 h), so a fresh empty file blocks the namespace
  until then (`dangling_shm_state_iox2_test`).
- Binding a listener's datagram socket moves the PROCESS umask, and 0.10 leaks it. iceoryx2's
  `UnixDatagramSocket::bind` sets a process global umask of `!permission` for the bind and
  restores it on scope exit; concurrent binds each save what the other installed, so the
  restore writes back a value that was never the original and the process keeps it. At 0.10's
  `SOCKET_PERMISSIONS` of `OWNER_READ_WRITE` the leaked mask is `0o7177` (the setuid, setgid
  and sticky bits ride along in the complement), which clears the owner SEARCH bit: a
  directory any thread creates afterwards comes out `0o600` and every later stat of a path
  inside it fails with EACCES. Every listener creation reaches this path, so it is not a
  test hazard alone. 0.9.1 has the same handling and the same leak, silent only because its
  permission is `OWNER_ALL`, whose complement leaves the search bit alone. The workspace
  builds against a forked `iceoryx2-bb-posix` that sets the permission with chmod after the
  bind (`[patch.crates-io]` in the root manifest). That patch reaches THIS workspace only:
  anyone depending on a published `cerulion_core` resolves the unpatched upstream until the
  fix merges there. The fix is upstream as eclipse-iceoryx/iceoryx2 pull request 2041 against
  issue 2040; the patch section leaves the root manifest with the first iceoryx2 release that
  carries it.
- `generate_isolated_config()` mints a unique prefix baked into both service paths and
  the node-monitoring registry; a subprocess child must deserialize and reuse the
  parent's exact `Config`. `ipc_threadsafe::Service` is what makes ports `Send`
  (mutex-protected, small per-op tax).

## Key enforcing tests (transport plane; full map in `core-testing.md`)

| Test file | Pins |
|---|---|
| `output_proxy_test.rs` | proxy/view round-trips; commit-time sequence; discard-count observability |
| `notify_shortfall_iox2_test.rs` | undelivered-notify accounting; a killed consumer as the apparatus; latch lifecycle |
| `notify_elision_iox2_test.rs` + `notify_elision_resweep_iox2_test.rs` | elision self-heal gate; boundary resweep debt semantics |
| `data_only_tap_iox2_test.rs` | listener-less tap; non-consuming `has_samples()` |
| `topic_liveness_iox2_test.rs` | dating rule, baselines, epoch reset, rate estimate (observer plane) |
| `gateway_iox2_test.rs` | gateway egress/demand, liveness-over-egress, slot hand-off ordering |
| `gateway_egress_congestion_iox2_test.rs` | stalled link: reliable loses nothing, full queue refuses loudly, best effort drops, default bound, demand-end and LAN-close discards, a stalled link does not stall another link |
| `topic_buffer_sizing_test.rs` | depth-is-real; subscriber/event-cap provisioning; single-writer |
| `failure_regime_latch_test.rs` | shared latch decisions, decade ladder, frame-drop reporting layer |
| `network_ingress_test.rs` / `network_ingress_e2e_test.rs` | byte-identical re-inject; loop exclusion; cross-session hop |
| `iceoryx2_version_lockstep_test.rs` | exact-pin + single-version workspace resolution |
| `connected_subscribers_iox2_test.rs` | a sender that waits on its publisher's connected count and sends once loses no frame (fresh publisher, service-call and topic-pub shapes); history wake after a count read; server availability |

### Raw node ingress services

Host contexts provision 128 raw publisher rows at construction. The host can set a different fixed budget with `with_raw_publisher_budget` before registration. Raw rows are never reused during the context lifetime; destroy drops the native publisher after its leases return and retains topic storage until context teardown. Each raw publisher provisions its own fixed sample arena, with disjoint token indices and the context's configured ordinary lease budget. Exhausted raw or sample budgets return FAILED before transport effects. Raw creation uses the context-carried transport manager, never a second session.

Raw and injected-clock callbacks are callable from any thread, independently of the node-call gate. Raw operations synchronize on a short per-publisher mutex; clock reads use the same injected Clock object directly. Retained ordinary or raw leases do not prevent a fire. Each retains its mapping, row and port exclusion until its own release; loan budgets and all other admission guards remain active. Runtime drain, refill and sync helpers exclude only their named borrowed input; publisher history and immutable stamp reads do not mutate input mappings. Unscoped mutable native access conservatively excludes all borrowed inputs. Ordinary port, state and sync callbacks require the admitted node-call thread; outside or concurrent calls return INVALID_STATE, count a violation, and preserve all borrowed leases. BUSY means only destruction while leases remain outstanding. The host serializes NodeApi, StateApi and ExternalApi entries on each node handle.

`create_raw_publisher` accepts native ConfigDefault (0) and Discard (1); reserved Block (2) and unknown tags are refused. `loan_output` on a raw handle takes the schema hash, fixed size/count zero, frame alignment, and exact complete frame size as minimum capacity. Its slot has a 40-byte initialized header prefix; the caller initializes the complete frame. `finish_raw_output` consumes the lease, validates header/schema/length and offset bounds, preserves original wire stamps, and returns actual recipient count. Every writable recipient output is zero on refusal. Raw sends share native raw publish trace, promise and structural notify effects. `register_raw_egress` uses the existing dynamic registration channel; a refusal preserves the local publisher. Native and plugin raw creation retain an existing local-only exclusion before opening the port, keep it until every loan and the port are retired, and skip private egress registration.

Host lease tests: `cargo test -p cerulion_core --test node_host_abi_test -- --test-threads=1`, parallel-safe on isolated SHM roots, without fixture prerequisites. Pure host filters are `graph::node_host_abi::tests` and `transport::plugin_lease::tests`; adapter oracles use `graph::node_plugin_abi`. The loader brackets each foreign entry with `begin_node_call()` and `end_node_call()`, calls `begin_fire()` once before tick, releases the context mutex across foreign execution, and returns all helper/accessor borrows before removing a context. Raw accumulator hooks share the typed gather/drop/event/state path.
