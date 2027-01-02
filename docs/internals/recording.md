# Recording internals: bag format, recorder daemon, run binding

Contributor dossier for `cerulion_bag` (the MCAP format crate) and
`cerulion_bagd` (the recorder daemon), plus the run-directory and
recorder-attach seams they share with `cerulion_core` and the CLI. Everything
here is a present-tense contract; the enforcing test is named beside each one.
User-facing recording docs live in `docs/bag.md`.

## 1. Artifacts

- A recording bag is a **standard MCAP file** (`.mcap`) written by
  `cerulion_bag`'s hand-rolled writer. `graph run --record`, `bagd`, and
  `cerulion bag play` (with or without `--resim`) all read/write this format. The
  only JSONL artifact in the system is the separate legacy publish trace
  (`cerulion trace inspect`).
- Bags carry attachments under the reserved `__cerulion/` prefix:
  `recorder.json` (host identity: arch/os/version, used by replay's
  cross-host advisory, plus the contract keys `trace_format`, `coordination`,
  `node_external`, each native node's driver flag from its loaded
  metadata, and `node_inputs`, each native node's inputs with the
  backpressure and depth the run's topology reads them with
  (`replay_engine::node_input_queues`), and `env_names_left_out`, the count of names `env.json` left out
  for not being valid UTF-8), `record_health.json` (per-topic drain health;
  Flashback captures carry `capture_recorder_health.json` with cumulative
  recorder-lifetime counts snapshotted at capture close, matching `--record`
  accounting rather than only frames retained inside the rolling window),
  `record_coverage.json` (what was and was not recorded, and why), plus
  `graph.yaml` and `env.json` for replay.
- The bag's `env.json` attachment and the run directory's `env.json` are
  rendered by one pure function, `graph_cmd::render_env_json`, over
  `std::env::vars_os()`. The function logs nothing: `graph_run`, which owns
  the run, warns once from the run directory's render, and the bag's render
  of the same environment under the same mode warns nothing. A name that is not valid UTF-8 is left out, and under `allowlist` and
  `all` a value that is not valid UTF-8 is stored as
  `{"fnv64": "<hex>", "redacted": true, "utf8": false}`, hashed over its raw
  bytes; `replay_engine::compare_env_against` reads `fnv64` from any object,
  so it compares that entry by bytes.
- The bag's `graph.yaml` attachment is the **effective in-memory graph config
  the run executed**, rendered by `graph_cmd::render_effective_graph_yaml`,
  never a copy of the on-disk graph file. The same renderer writes the run
  directory's `graph.yaml`, so the two agree by construction: change one seam,
  check both. `prepare_recording_inputs` is the one seam both record paths
  (graph-run recording and standalone recording) share.

## 2. MCAP writer determinism rules (`cerulion_bag`)

The format crate is a byte-determinism contract plus a torn-tail crash model.

| Rule | Mechanism | Enforcing test |
|---|---|---|
| Zero wall-clock reads in the crate | Every timestamp comes from the caller; time-based policy injects its clock from the caller | `bag_determinism_test` (byte-identity); the crate imports no clock API |
| Same input twice ⇒ byte-identical files | Channel ids assigned by **sorted topic name**, schema ids by sorted schema identity, never registration order | `bag_determinism_test` |
| Chunk boundaries belong to the caller | `flush_chunk` closes a chunk; the writer self-closes only at the size threshold `DEFAULT_CHUNK_MAX_BYTES`, never on a clock it cannot have | `bag_determinism_test`, `bag_roundtrip_test` |
| Payloads are COPIED into the chunk arena | `write_message` copies immediately; the caller's buffer carries no lifetime obligation after return | `bag_roundtrip_test` |
| Torn tail is readable | A truncated bag (crash before finalize) recovers every complete chunk; a corrupted chunk body is detected, never silently returned | `bag_crash_recovery_test` |
| Reserved prefix | `__cerulion/` topics (scheduler trace, nondeterminism markers) are writer-internal; user topics under the prefix are rejected | `bag_validation_test` |
| Schema identity travels | Every schema entry carries `hash_recipe` (u32) = `HASH_RECIPE` in `cerulion_core::trace::bag`; an absent recipe in old artifacts means the original recipe. A recipe-3 recording (`PREVIOUS_HASH_RECIPE`) is read through `BagReader::install_hash_remap`, a table `cerulion_cli_engine::bag_hash_remap` builds from definitions whose recipe-3 hash is the recorded one; `bag play` patches bytes 0 to 8 of a frame copy instead | `bag_schema_catalog_test`, `bag_roundtrip_test` |
| Disk writes are `writev(2)` batches | IOV_MAX batching, partial-write resumption, EINTR retry, hard error on no progress | `bag_writer_syscall_test` |

The recorder copies the payload rather than borrowing it. A pointer-stashing
"zero-copy" write path would force the recorder to hold shared-memory borrows
until the disk write completes, and a topic created by a foreign publisher is
provisioned at a stock borrow budget that cannot afford that. Copying releases
the frame's owner at record time, which is what lets **one** write path serve
every producer regardless of provisioning; there is no `min_borrow` budget and
no inline write mode. The copy is confined to the recorder: the publish hot path
is unaffected, since a producer still writes directly into its loaned
shared-memory slot and the recorder reads a tap. Chunk-scoped writing
exists as a convenience (`write_chunk` / `ChunkScope`) with no lifetime
contract; its drop guard is pure error containment.

Each registered channel is immutable. With discovery on, the recorder can
add a channel to an open file. Its first batch carries the descriptor, so
`BagWriter::register_topic` runs before the first message even after queue
backpressure. A tap registers only after a frame with a valid header names its
schema. A tap that never sees one receives a placeholder at finalization. Each
file opens with its nonempty schema catalog, including on rotation. A late
registration that changes the catalog appends a full copy before its first
message, so a killed recorder still leaves the definition. The reader
merges copies in file order, and a version 1 copy only ever adds. A binding the
new catalog drops is taken back by a separate version 2 copy that holds nothing
but its `withdrawn` list, so a reader that knows only version 1 skips that copy
and keeps every definition. The withdrawal is written first, so a recorder
killed between the two never leaves a stale binding. Earlier definitions take
precedence. At registration, recheck every channel against the merged
catalog without changing its wire identity, including channels queued for
the writer. If a definition disagrees with a wire hash, omit the
hash binding so readers cannot infer decodability from the name alone. Keep
the channel descriptor. A workspace override supplies its own layout for
catalog bindings. A native channel keeps verbatim workspace text only
when its definition and reached dependencies reproduce the native hash.
For ROS messages, replay also requires the viewer's schema set
to reproduce the hash, including nested types. A package-less YAML name
does not replace a packaged ROS dependency with the same spelling.
Workspace YAML needs its original document and binding;
opaque YAML can keep only an unambiguous original binding.

Independent-oracle rule: round-trip and crash tests re-read every bag with the
upstream `mcap` crate, never only our own reader; the format claim is
"standard MCAP", so the oracle must be external.

## 3. Recorder drain and staging (`cerulion_bagd`)

- Taps are **listener-less `DataOnlySubscriber`s**; they add no event-service
  load to the producer and are structurally un-attachable to a wait set.
  Continuous recording, including recording with Flashback, sets
  `history_request(0)`. Window-only taps may receive retained frames when
  the publisher updates connections. Neither mode guarantees earlier frames.
  Tests rendezvous on `topic_subscriber_count` rather than a sleep.
- **bagd never evicts.** Both `room == 0` arms of the tap drain WAIT. The
  recording loss boundary is the topic's own provisioned SHM queue depth; no
  recorder-side policy discards a frame it has seen.
- **One write mode.** Payloads are copied into the MCAP chunk arena at drain
  (section 2), so the writer thread is affordable at any
  `subscriber_max_borrowed_samples >= 1`; the tap arming floor is 1.
- **Chunk timing lives in bagd.** A chunk closes at the size cap or at
  `CHUNK_TIME_FLOOR_MS`, whichever comes first. The time limit still applies
  when no more tap frames or ring records arrive. The format crate reads no clock.
- **Per-tap staging bound.** `RECORDING_TAP_STAGING_MAX_BYTES` caps what one
  tap may stage per pass; hitting it stops that tap's drain for the pass
  (never blocking other taps, never evicting) and increments
  `TopicHealth::staging_full_passes`.
- **Drive-loop pacing is backlog-aware** (drain harder when behind), pinned by
  the sustained-rate no-loss arm in `tests/e2e_test.rs`.
- **Writer-thread teardown is deterministic on every exit path**: the writer
  queue is drained and the thread joined at recorder drop, so a crash-path
  exit still bounds teardown.

## 4. Discovery and settle contracts

- **Enumeration runs OFF the drive loop, and must stay there.** `list_topics()`
  walks the iceoryx2 service directory at a cost that scales with the number of
  live services, so it cannot run inline on the recorder's drive loop: a pass
  spent walking the directory is a pass that drains no tap, and a fast topic
  overflows its own SHM queue inside that window with `staging_full_passes` and
  `dropped_unwritten` both at zero, because the writer is not the constraint. No
  drain-side change reaches that loss: the frames die in a window where the drain
  does not run at all. `discovery_scan::DiscoveryScanner` owns the walk on its
  own thread and publishes an immutable snapshot the drive loop takes in O(1)
  (`next_scan`). What the recorder DECIDES from that snapshot lives in
  `apply_discovery` → `plan_with_mirror_check`; `next_scan` TAKES the snapshot, so one
  enumeration yields exactly one applied scan. Never put a directory walk back
  on that loop.
- **Enumeration is driven by EVENTS, not a cadence.** iceoryx2 0.10 exposes no
  discovery event in its core API (its optional discovery service is a tracker
  that itself calls `Service::list`), but a service's static config is a FILE under
  `global.root_path` + `global.service.directory`, and `Service::list` is a walk
  of exactly that directory - so a producer registering is a file appearing, and
  the kernel reports it. `service_dir_watch` is that watch (`inotify` on Linux,
  `kqueue` on macOS, hand-written over `libc` because one flag from one
  directory does not justify a watcher engine). The worker blocks on it and
  walks only when something changed, so a settled machine runs **zero**
  enumerations rather than four a second forever. A burst is coalesced
  (`EVENT_COALESCE_WINDOW`), `SCAN_RATE_FLOOR` bounds a chatty directory, and a
  fixed tail of `CONFIRM_WALKS` confirmation walks spaced `EVENT_CONFIRM_DELAY`
  apart closes the gap between a static-config file appearing and its
  permissions being finalized, which is when `Service::list` starts reporting
  it. The watch is armed BEFORE the worker's baseline walk, so a producer that
  registers during that walk queues an event rather than falling between the
  two. The worker still wakes ten times a second
  to check its stop flag and stamp a heartbeat; those wakes do no work.
- **A background scanner can fail where an inline call could not, so every
  degradation is loud.** Three tiers, each with its own report: the watch
  cannot be ARMED, or BREAKS mid-run, and the worker falls back to walking on
  `DISCOVERY_RESCAN_INTERVAL` with one `warn!` (`DiscoveryScanner::wake_source`
  reads `Poll` from then on, for a caller that owns the scanner; the recorder
  does not store the engine in its summary or manifest); or the thread cannot be
  SPAWNED and the scanner degrades to the inline walk on the drive loop
  (correct, just costly) with one `warn!`. A worker that spawned and then
  stopped is caught by the HEARTBEAT, never by scan silence - an event-driven
  worker is legitimately silent on a settled machine, so classifying that as a
  stall would warn on every healthy recording. The heartbeat verdict is
  classified by `classify_scanner_silence` and reported once per regime through
  `ScanSilenceLatch`. An exited worker is detected without waiting for the
  heartbeat timeout. Each interruption increments `enumeration_failures` in
  the saved coverage manifest. Nothing here may be silent: a scanner that has stopped
  working lets the recorder settle on a tap set that is already stale and report
  it as complete, which is the outcome the settle contract exists to prevent.
- **Defaults.** Live topic discovery is ON for `--topics-json` (the argv shape
  `graph run --record` generates) and for `bag record --run` and `--all`; OFF
  for `--topic`, `--regex`, and `BagdConfig::new`. Rationale: a derived tap set (inferred from
  the graph, or declared by a run) admits topics it does not name, so live
  discovery may add them, and `--all` asks for them; an explicitly enumerated
  set is fixed, and stays exactly what the operator listed. `--regex` stays
  fixed because discovery takes exclusions but no inclusion pattern.
- **Levers.** `graph run --record` builds bagd's argv itself, so the bagd
  flags (`--no-live-discovery`, `--discovery-settle-ms`) are unreachable from
  that path; the env switches `CERULION_RECORD_DISCOVERY=off` and
  `CERULION_RECORD_DISCOVERY_SETTLE_MS` reach every path.
- **Settle window.** Bag creation is held until `DISCOVERY_SETTLE_MIN` has
  passed with NOTHING NEW DISCOVERED, measured from the later of the drive
  loop's start and the last discovered tap, capped at
  `DEFAULT_DISCOVERY_SETTLE_MS`. A walk the enumerator still OWES also holds
  (`DiscoveryScanner::walk_pending`): its baseline walk, the walk and
  confirmation tail a directory change asked for, and, after a watch breaks,
  the same three walks from the timed engine. On the watch the flag drops only
  when a zero-timeout probe finds no change queued, so a change that landed
  during the last walk is answered first. Quiet time is the absence of
  evidence and an event is evidence, so releasing on the boundary while that
  answer is in flight would freeze the channel set against a topic set already
  known to have moved. The cap still outranks it. It is a WALL, not a count of quiet
  enumerations: an event-driven enumeration produces no scans on a settled
  machine, so a counting rule could never be satisfied there and every plain
  recording would pay the whole cap - and the wall is the unit the guarantee was
  always about. Even a quiet graph pays the window, and an arm-time find does
  NOT start it (the recorder arms before the graph is released to step 0, so
  what it saw then says nothing about the run's producers).
  `--discovery-settle-ms 0` disables the hold entirely.
- **Schema wait.** Schema learning can hold creation past the settle cap; the
  two holds **max together, they do not add**. The realized hold is reported
  as `BagdSummary::channel_set_closed_after`; measure it from the recorder's
  own summary, never from the bag file's appearance on disk (an external
  anchor reads short under load, never long).
- **Per-verb flag spelling.** The schema-wait lever is `--schema-wait-ms` on
  `cerulion bag record` but `--schema-wait-timeout-ms` on `cerulion bagd`
  (and the background-resolver bound is `--schema-demand-timeout-ms` /
  `CERULION_RECORD_SCHEMA_DEMAND_MS`). A log or error emitted from code that
  cannot know which verb invoked it must name NO flag; naming the wrong
  verb's flag misleads the operator.
- **Co-tenancy hazard.** Both record paths run on the default `iox2_`
  shared-memory namespace, so discovery also taps other tenants' topics on
  the same machine. The only bounds are `DISCOVERY_MAX_TAPS` and the env
  kill-switch; there is no namespace isolation for recording.

## 5. Schema resolution (resolve-or-demand)

The wire carries a schema hash and no name; every network schema surface is
keyed by type NAME. So the recorder's resolver (`src/schema_resolve.rs`):

- resolves locally first (the built-in corpus plus workspace docs), then
  **demands by topic** over the network (the catalog is topic-keyed);
- **verifies, never trusts**: an externally-served doc is accepted only when
  its recomputed hash (current recipe, over doc + closure + corpus) equals the
  hash observed on the wire locally; a mismatch records `Unresolved`, never
  a wrong name (`verify_served_schema` is pure and oracle-tested);
- runs on a background resolver using the **non-waiting** netd verbs
  (`query_catalog_no_respawn` / `query_schema_no_respawn` over
  `NetdClient::connect_existing`), never the `_converged` first-contact loop
  and never a daemon spawn: a recorder must not inherit a desk-interactive
  wait, and a structural source-walk in `schema_resolve.rs` pins the verb
  choice;
- gives each topic its own budget, counted from when the recorder asks about it.
  A late channel whose hash this machine cannot name asks again and waits for
  the answer with its frames staged, never blocking the drain. The wait ends
  with an answer, the budget, an unreachable daemon or a full staging buffer;
- drops its connection after a failed query and opens a new one to a running
  daemon on the next paced round, so a daemon restart costs a round, not the
  rest of the recording. A round retires only the requests it started with;
- can name a channel only before registration. A later answer cannot
  change that channel's descriptor (section 2).

## 6. Coverage and loss vocabulary

Three loss counters partition by **where the frame died**; they are disjoint
by definition and must stay so:

| Counter | Meaning | Producer |
|---|---|---|
| `frames_lost` | Missing wire sequences between observations on a tap. A gap alone does not establish the cause. | Count once at continuous flush commit or window-only harvest, before retention cuts (`TopicHealth`). |
| `prefix_lost` | Committed on the wire before the tap's first recorded frame: head truncation, proven by sequence arithmetic | The pure `prove_prefix_loss` predicate (`TappedTopic::prefix_lost`) |
| `dropped_unwritten` | Reached the recorder but never reached the bag: the writer thread died with frames handed off | The dead-writer hand-off, its ONLY producer |

- `dropped_unwritten` appears under the same key in `BagdSummary`,
  `record_health.json`, and the `/bagd/status` surface (a serde alias keeps
  files written under its former name readable; `RECORD_HEALTH_VERSION`
  tracks the rename).
- `prefix_lost` is stamped only when `prove_prefix_loss` holds, which requires
  `BagdConfig::armed_before_producers` (flag `--armed-before-producers`, set
  only by `graph run --record`'s generated argv; default OFF). Standalone
  `cerulion bag record` cannot know it was armed before the producers started,
  so it claims nothing about head loss. A stamped marker feeds
  `is_incomplete()`, emits a truncated-at-the-head WARN, and makes `bag info`
  withhold the COMPLETE verdict.
- `loss_counting_basis` (`prefix_proven` / `prefix_invisible`) says what the
  loss numbers beside it can SEE, and it is claimed **per tap**: the
  `--armed-before-producers` guarantee covers the DECLARED set, while live
  discovery attaches taps to producers that were already running, so those rows
  read `prefix_invisible` even on an armed run (`tap_loss_counting_basis`, the
  shared first half of `prove_prefix_loss`'s rule). The document-wide token on
  `RecordHealth` and `/bagd/status` is the **floor** over the rows; those
  surfaces are read with no row in hand, so one uncovered tap takes the whole
  document down and `bag info` prints the counting caveat. Per row it rides
  `TopicHealth::loss_counting_basis` (additive `Option`, no
  `RECORD_HEALTH_VERSION` bump; `None` = a document that predates the field, making no per-row
  claim).
- `record_coverage.json` reporting rules: `enumerated` records the OUTCOME of
  scanning, never configured intent; `is_incomplete()`, not `gap_count()`,
  escalates bagd's terminal summary line; a live producer that is NOT recorded
  is named with its reason when discovery saw it. The bag reports incomplete
  coverage after a discovery worker interruption even if no missing producer
  could be named.
- `RecordCoverage::mirrors_established: Option<bool>`: `Some(false)`
  escalates `is_incomplete()` and prints an UNVERIFIED coverage line; `None`
  means NO CLAIM (unknown, not failure). Additive field, no
  `RECORD_COVERAGE_VERSION` bump. It is fed by the checked mirror gather
  (`gather_mirror_provenance_checked`; an empty windowed listen is not
  evidence of absence), retried at arm time up to `MIRROR_GATHER_ATTEMPTS` ×
  `MIRROR_GATHER_WINDOW`; the retry cost is paid only on an incomplete gather.
  Discovery also checks the transport marker before admitting a new topic
  (`tap_source::mirror_seen`).
  A marker without attribution reports `remote_mirror` with origin unavailable.
  A marker read error reports `attach_failed` and leaves the tap slot free.
  A caller that chose the topics from its own incomplete gather keeps
  `Some(false)`, whatever the recorder's gather settles.
- **A discovered topic's source is decided once** (`tap_source::SourceGate`), and
  a tap that ended is never reopened. A topic with subscribers only stays
  undecided and holds no lease, which would refuse the ingress it waits for.
  - A local publisher makes the tap take a local observation lease. The lease is
    kept only if a publisher is still attached under it. It then refuses every
    network mirror until the tap closes, and a local replacement still records.
  - The run's own network ingress is recorded without a lease. A restarted
    ingress is proven before its first frame is recorded, so that frame is kept.
    The proof is the role each injector states in its own publisher's port name
    (`PublisherRole`). The markers belong to the topic and prove no publisher.
    Any other publisher beside it or in its place ends the tap: its frames count
    as lost, unless it is a mirror, and the topic is a coverage gap.
  - A network mirror ends the tap before anything is recorded, even with a local
    publisher beside it.
  - The first look, right after a tap opens, follows the same rules as the drain:
    a verdict is final, and a source that cannot be proven yet keeps the tap for
    the bounded wait. A tap that opened is never opened again.
- The topics `bag record --all` and `--regex` pick at the start follow the same
  rule (`BagdConfig::exclude_mirrored_taps`). A topic given by name is recorded
  from whoever publishes it.
- **Limitation: older injectors.** An injector from an older build states no role
  in its publisher's port name. If the topic carries a network marker, no
  publisher on it states a role and the mirror registry does not name it, a tap
  under this rule ends as a coverage gap after two seconds. Upgrade and restart
  gateways and network daemons together with the recorder. A topic given by name
  still records.
- **Limitation: lease quota.** A topic that `--all` or `--regex` picks at the
  start takes a local observation lease when a local publisher feeds it, like a
  discovered topic. If the topic already has as many local observers as its limit
  allows (16 by default) and none leaves within two seconds, the tap ends as a
  coverage gap. A topic given by name takes no lease.
- **A mirror's frames are never recorded.** A queue can hold frames of a
  publisher that already left, so each frame is checked against the publishers
  proven so far. Under a lease the check stops once the queue was empty.
- **Frames that are dropped are counted** in `frames_lost`: those of a publisher
  that left before it was proven, those of a publisher that is not proven within
  two seconds, and those queued when a tap ends. A frame known to be a mirror's
  is not a loss. One pass discards at most one queue's worth per tap. An ending
  tap reads that much once and then closes, so with several full publisher
  queues its count is a lower bound. The end of the recording counts every
  queue behind a waiting frame. A tap that lost frames and never had a proven
  source is then a coverage gap; one that saw no frame is not. A capture that
  shutdown closes counts them after its drain check and before its coverage and
  health are written. One that closes earlier leaves them waiting. A capture whose
  window holds a waiting frame or a counted drop reads `pre_close_drain_incomplete`.
  A publisher that attaches, sends and leaves between two drains never connects
  to the tap, so its frames are not counted.
- **An excluded mirror topic stays out for the rest of the recording**, even if a
  local producer takes the name later. `remote_mirror` says that a mirror was
  seen, not that the current producer is one. A warning names the topic, and the
  tap gives its slot back: topics the tap limit refused are considered again.
- A tap that recorded or lost a frame stays listed as tapped after it ends.
- `all_channels_exact` is deprecated in place; readers consult `replay_grade`.
- Replay's side of the contract: a recorded topic outside the bag's embedded
  graph marked `source: discovered` lands in the unmodelled class and is
  skipped with exactly one warn, never a bag/graph-mismatch refusal. A
  malformed `record_coverage.json` is treated as absent plus a loud warn.

### Producer reconciliation lines

Every producer logs ONE compact `info!` line per topic at shutdown, marker
`producer reconciliation (per topic)`, carrying only structured counters:
`producer_next_sequence`, `producer_initial_sequence`,
`producer_committed_frames`, `frames_dropped_send_fail`,
`frames_dropped_overflow` (plus `node_id` on the node-side line). Two call
sites emit it, both in `cerulion_core`: the host harvest
(`GraphRuntime::log_publisher_reconciliation_stats`, reaching only
`ClosureNodeEntry` publishers) and the node-side teardown path
(`NodeContext::log_reconciliation_stats_at_teardown`, via `impl Drop for
NodeContext`, which is how a `#[cerulion_node]` macro node and a cdylib node
surface theirs; a cdylib's line arrives through its own stderr subscriber).
The `recon_logged` guard keeps each publisher to at most one line. A graph
with no host-reachable publishers logs a `debug!` note instead of a per-topic
line; the terms still print from the Drop path. A build declared
`BuildPurpose::PlanningOnly` (the multi-process supervisor's planning
build, torn down before any worker spawns) marks every context as
surfaced before `init()` moves it, so a runtime that was never meant to run
prints no line; the discriminator is the declared purpose, never the
counters, because a producer that never published is a real reconciliation
fact on a runtime that was meant to run. One grep of the marker collects the
producer side of the reconciliation from in-process and cdylib graphs alike.
What the counters mean, kept here rather than on every line:

- `producer_committed_frames` is `producer_next_sequence` MINUS
  `producer_initial_sequence`: frames THIS RUN committed. The two differ only
  on a restored replay, where the restore seeds the counter so the replayed
  stream continues the recording's numbering; reporting the raw counter there
  would mint the whole seed as phantom loss against bag-side terms that only
  ever saw this run's frames.
- The loss identity against the bag's `record_health.json`:
  `producer_committed_frames <= frames_recorded + frames_lost + headerless +
  dropped_unwritten + frames_dropped_send_fail + frames_dropped_overflow`.
  EXACT equality holds only when every producer-side drop was the topic's
  TAIL (highest committed sequence): a MID-STREAM producer-side drop is ALSO
  counted by bagd as a `frames_lost` gap (a surviving newer sequence reveals
  the hole), so it is double-attributed and the right-hand side over-counts by
  that overlap.
- The producer term derives from a u32 wire counter (wraps at 2^32, about
  49.7 days at 1 kHz); on a longer single-topic run the left-hand side wraps
  while the u64 bag-side terms do not.

Pinned by `publisher_recon_teardown_iox2_test.rs` (the marker, the fields,
the at-most-once guard, the frames-this-run rule on both call sites, and the
planning-only silence with its twin: an execution build that never stepped
still reports its zero count).

## 7. Run directory, run registry, and recorder-attach seams

- **Every `graph run`** (recorded or not) writes a run directory
  `~/.cerulion/runs/<sanitized-graph>-<run_id>/` (`run.json` plus
  `graph.yaml`/`env.json`/`recorder.json`; directory 0700, files 0600) and
  announces itself on the `/__cerulion/runs` registry topic. `recorder.json`
  lands once the nodes load (`run_dir::write_run_recorder`, atomic), before
  any ring is named in `run.json`; an attach reads `run.json` first. Run-dir
  bookkeeping is never fatal to the run: any failure is exactly one `warn!`;
  on Drop the run announces `Ending` and removes the directory.
- The run-registry record is one-per-run for its whole life: no
  register/unregister cycle, only `set_state` (`Live` → `Ending`)
  (`crates/cerulion_core/src/transport/run_registry.rs`).
- **`Ending` is a last word, not a durable state**; a fresh-subscriber poll
  structurally misses it. Consumers read it with the long-lived `RunWatcher`,
  never a one-shot gather. Lifetime verdicts: `RunEnded::{Graceful,Vanished}`,
  governed by `RUN_VANISH_GRACE` / `RUN_REPLACED_GRACE` /
  `RUN_ABSENCE_CONFIRMATIONS` / `RUN_OBSERVE_INTERVAL`; the first verdict is
  sticky.
- **Run selection** (`cerulion bag record --run`): the pure `select_run`
  resolves the target. A bare `--run` with exactly one live run attaches to
  it; two or more is a **loud refusal naming them**, never a pick; `--run=NAME`
  naming no live run is an error listing what is live. The flag uses clap
  `require_equals`: `--run=NAME` names a run, while a bare `--run` takes its
  default and every following word parses as a topic.
- **Mid-run ring attach**: trace-ring consumers attaching to a live run use
  `open_at_live` (sets `read_cursor := write_cursor`); plain `open` refuses a
  lapped ring, and the default trace ring laps in minutes on a busy graph.
  `drain_gated`'s `Ok(0)` is ambiguous between "idle ring" and "batch entirely
  before the head-step boundary"; a caller reporting coverage must also read
  `HeadStepGate::discarded()`, with `read_cursor` as the cross-check. A
  departure ring (header `rank == u32::MAX`, the multi-process departure
  sentinel) gets passthrough, never the head-step gate; that decision lives in
  `bagd::ring_head_gate`, deliberately not in the core ring layer.
- **State rings follow the recorder, declared or discovered**: a recorder
  present from the run's start (`attached_mid_run == false`, every
  `graph run --record`) opens each node-state ring with `open`, from record 0,
  so the step-0 anchor a rank publishes before the first discovery sweep is in
  the bag; only a mid-run attach uses `open_at_live` and the head-discarding
  ledger. A backpressure ring cannot lap before its first consumer (the
  producer checks `free_records` before every anchor).
- **Two recorders on one run is allowed** and mechanically safe: ring
  consumers keep local read cursors and the producer never reads consumer
  state. One bag = one run; one run may have several bags. A restarted run is
  a NEW run (new `run_id`, new ring generations); a bound recording ends
  with its run, never splices across a restart.
- **Termination semantics**: the signal path is final drain → attachments →
  success; a bound run ending (gracefully or by vanishing) finalizes the bag
  and is not a recorder failure; the recorder returns with the shutdown flag
  never set. Finalize failure is the failure path; a torn tail is the crash
  net, never a normal exit.
- **Every MULTI-PROCESS `graph run` provisions per-rank scheduler-trace rings,
  recording or not.** The supervisor's gate is `!no_rings`, never
  `record.is_some()`: trace rings are a property of the run, not of whether it
  records. The gate is a STRUCTURAL pin, not a convention: the stamp sits in a
  block whose governing condition is exactly the flag, so any `record` test
  placed around it becomes the innermost governor and fails
  `the_supervisor_stamps_trace_rings_without_asking_whether_it_records`. The
  departure ring rides the same decision, because a worker dies on a plain run
  too and the record that says so is what stops a capture reading as a clean
  roster. Where the rings exist, a Flashback capture and a `bag record --run`
  attach on the DEFAULT run shape both read them, so a capture on that shape
  carries a scheduler trace and not only frames.
- **"Provisions" is the INTENT; whether a ring exists is a separate fact the run
  reports.** Two things still stop one being created, and neither is a bug: a
  deliberate `graph run --no-rings`, and the `/dev/shm` FREE-SPACE gate
  (`gate_trace_ring` → `TraceRingGate::{Allowed, Refused}`). The gate is asked
  TWICE: once by the supervisor over the whole deployment, before any rank has
  reserved anything, and again by each worker for itself, because the
  supervisor's reading predates every allocation and a run whose earlier ranks
  used the space up must refuse the later ones rather than SIGBUS on first
  touch. A refusal is never fatal: the graph runs normally, the decision becomes
  `TracePlaneDecision::Unavailable`, and one loud warn says the captures will not
  be re-executable. Read the OUTCOME off the run's own report, and mind WHICH
  artifact you are reading; the two spell it differently, and there are two
  files called `run.json`:
  - the RUN DIRECTORY's `~/.cerulion/runs/<run>/run.json` carries
    **`trace_rings`** (`run_dir.rs`), whose grammar is `declared` / `declined:
    <reason>` / `unavailable: <reason>` / absent-is-unknown;
  - the BAG's `__cerulion/run.json` carries **`trace`**, with `state_rings`
    as its sibling (`bag_cmd.rs`).

  `docs/bag.md` holds the full state table. Do not infer "a trace exists" from
  the run shape alone.
- **The MONOLITH shapes mint NO ring, deliberately**: a PLAIN
  `--single-process` run, `ros2 attach`, `node run`, and any run that does not
  reach the supervisor. Their captures report no trace and are marked
  not-resimmable; routing them onto the recording clock's discipline is NOT
  implemented. The stated reason is a wall-driven gating clock, whose trace would
  carry step boundaries a resim cannot re-advance to, which is the reason for
  the REAL and `external` monolith shapes; a `virtual` monolith mints none
  because it is a monolith, not because `VirtualClock` is wall-driven.
- **`--time-source virtual` is NOT itself a no-ring condition**, and reading it
  as one is the easy mistake here. `resolve_deployment` rejects only
  `TimeSource::External` for multi-process, so a `process_groups:` graph under
  `virtual` on Unix still routes to the SUPERVISOR and mints its rings like any
  other multi-process run. What mints nothing is the `virtual` MONOLITH. The
  deployment decides, not the clock flag.
- **`--single-process --record` is the exception to the line above**, and the
  word "plain" there is load-bearing: a single-process RECORDING run creates a
  rank-0 ring for its own recorder and declares it. Its ring rides `--record`,
  NOT the `!no_rings` gate; that gate and the `/dev/shm` check above are the
  SUPERVISOR's, so neither statement about them transfers to this path. Both
  record paths declare what they create
  (`both_record_paths_declare_the_trace_rings_they_create`), but they do not
  declare the same VOCABULARY: the supervisor needs the general form because it
  can report `declined` or `unavailable`, whereas this path only ever has rings,
  so it declares them directly. Read the state, don't assume it.
- **`--no-rings` and `CERULION_FLASHBACK=off` are ORTHOGONAL**, and neither is a
  synonym for the other. The env kills the CAPTURE plane (arm word, state rings,
  anchors, window recorder) and leaves the trace rings up, so a later `bag
  record --run` still gets a scheduler trace. The flag kills the trace rings
  and, with them, the Flashback window recorder: with no rings nothing captured
  could be re-executed, so the run takes NO captures rather than frames-only
  ones, and "every capture is re-executable" keeps zero
  exceptions. `--no-rings` conflicts with `--record` at parse time.

  **`--no-rings` is an option of `graph run` ALONE.** `cerulion ros2 attach` and
  `cerulion node run` define no such flag, so passing it there is an
  unexpected-argument PARSE ERROR, not an inert flag; they reach a graph run
  internally and mint no ring on the monolith shapes, but there is no flag on
  them to say so. Within `graph run`, on the shapes that mint no ring anyway it
  is still NOT inert: a `--single-process` or `--time-source external` run has
  its window recorder stopped by it, so that run takes NO captures. Only two
  shapes are true no-ops: a `--time-source virtual` MONOLITH (it starts no
  recorder either way), and any NON-UNIX build, where the recorder, the run
  directory and the `flashback` verb are all `#[cfg(unix)]` and there is nothing
  for the flag to stop.
- **An absence or refusal message names the CAUSE, never another verb's flag.**
  A bag or a capture is read long after its command line scrolled
  away, so the shape is "this run declined scheduler-trace rings at launch", not
  "re-record with `--record`". `flashback_plane`'s `HANDOFF_TRACE_NONE_*`,
  `bag_cmd`'s `TRACE_*`/`STATE_RINGS_*` and `replay_cmd`'s
  `BagNoSchedulerTrace`/`BagNoStepBoundaries` all follow it, each pinned both
  positively (the cause text) and negatively (no `--record`/`--no-rings`).
- **`run.json` carries `state_ring_consumer`**, a tri-state STRING
  (`"standing"` / `"none: <reason>"` / absent-is-UNKNOWN) read by
  `run_dir::run_manifest_state_ring_consumer` into `StateRingConsumerReport`.
  `RUN_MANIFEST_VERSION` stays 1 (additive keys do not bump it). It is written
  by a THIRD manifest edit, after the window-recorder decision is taken: that
  decision is not knowable when the descriptor is written, and a best-effort
  spawn can fail. `run_dir::edit_run_manifest` is the ONE read-modify-rewrite
  shell both in-place manifest writers use; what it genuinely shares is the 0600
  re-assert, which `write_artifact`'s `OpenOptions` mode cannot supply on a
  rewrite.
- **`bag record --run` REFUSES state-ring discovery when the run reports a
  standing recorder.** Per-rank state rings are `OverrunPolicy::Backpressure`
  (one shared cursor slot), so a second consumer laps the first, and that first
  consumer is the run's own black box. The attach logs one loud line, leaves
  `state_ring_discovery_tag` unset, and the bag's `__cerulion/run.json` carries a
  `state_rings` verdict beside `trace`. Only a claim this build UNDERSTANDS
  declines: absent, unparseable and unrecognised all PROCEED and say so.
- User-facing doc for the whole capture plane (the verb, the window, what a
  capture carries, the two switches, the cost, and the known limitations) is
  `docs/flashback.md`.

## 8. Test map

`cerulion_bag` (parallel-safe; `cargo test -p cerulion_bag`):

| Test file | What it pins | Serial? | Prereq fixtures |
|---|---|---|---|
| `bag_determinism_test.rs` | Same input twice ⇒ byte-identical files; channel ids from sorted topic names, not registration order | no | none |
| `bag_roundtrip_test.rs` | Write → read back via the upstream `mcap` crate AND our reader, against hand-built payload/attachment/trace oracles | no | none |
| `bag_crash_recovery_test.rs` | Torn tail recovers all complete chunks; corrupted chunk body detected, never returned | no | none |
| `bag_validation_test.rs` | Reserved-prefix / unknown-topic / duplicate-topic rejections; empty finalize still yields a valid bag; descriptor byte oracle | no | none |
| `bag_writer_syscall_test.rs` | `writev` batching (IOV_MAX), partial-write resume at adversarial boundaries, EINTR retry, no-progress hard error | no | none |
| `bag_writer_abandon_test.rs` | `BagWriter::abandon` logs nothing and writes no byte, leaving the file for its caller to remove; a writer dropped without `finalize` warns once | no | none |
| `bag_channel_provisioning_test.rs` | Per-channel provisioning metadata round-trip through a real file, read by both readers | no | none |
| `bag_schema_catalog_test.rs` | The schema-provenance attachment's file-level contract | no | none |
| `advise_completeness_test.rs` | The completeness pre-scan's batched advise-behind memory bound | no | none |

`cerulion_bagd` (serial: `cargo test -p cerulion_bagd -- --test-threads=1`;
a process-global panic hook, not shared memory; each test builds an isolated
per-instance transport):

| Test file | What it pins | Serial? | Prereq fixtures |
|---|---|---|---|
| `e2e_test.rs` | In-process `run_bagd` end-to-end: hand-built frames/trace records, independent `mcap` re-read, backlog-aware drain no-loss, signal-path finalize | yes | none |
| `wire_gap_frame_e2e_test.rs` | rmw borrow-window gap-frame byte-fidelity: a page-aligned, gap-carrying frame records + reads back byte-identical (both readers), wire stamps verbatim | yes | none |
| `discovery_e2e_test.rs` | Coverage (an undeclared live producer is recorded) + disclosure (an unrecorded one is named with its reason); tap-attach rendezvous | yes | none |
| `discovery_event_e2e_test.rs` | Enumeration is event-driven: every walk has a directory change behind it while the timed engine's are uncaused, a real topic still wakes the worker, a burst is coalesced, and an unarmable watch degrades loudly to the timed walk; the settle hold stays up through the baseline walk and through a broken watch's hand-over, and is decided after the pass's scan is applied | yes | none |
| `prefix_loss_e2e_test.rs` | The head-loss marker: `prove_prefix_loss` + `armed_before_producers` gating, `is_incomplete()` escalation | yes | none |
| `run_lifetime_e2e_test.rs` | A bound recorder finalizes when its run ends without ever being signalled; the unbound control keeps that meaningful | yes | none |
| `schema_resolve_e2e_test.rs` | Channels named from the wire hash via the local corpus; wire-size derivation; explicit `Unresolved`; the non-waiting-verb source walk | yes | none |
| `firehose_bench.rs`, `go2_firehose_bench.rs` | `#[ignore]`d throughput measurements, not gates | n/a | none |

Related pins elsewhere:

| Test file | What it pins |
|---|---|
| `crates/cerulion_core/tests/run_lifetime_iox2_test.rs` | The `RunWatcher` verdict logic over real iceoryx2 (last word survives; a successor does not keep a binding alive) |
| `crates/cerulion_cli_engine/tests/bag_record_run_attach_test.rs` | `--run` mid-run attach over a REAL lapped live trace ring (the `open_at_live` path plain `open` refuses); the `*` arms are the attach half of the `state_ring_consumer` gate over hand-written manifests (refuse / proceed / could-not-tell), each asserting the bag's verdict AND whether the recorder really swept (read off `BagdSummary::state_coverage`) |
| `crates/cerulion_cli/tests/plain_run_resim_e2e_test.rs` | The RUN half of the `state_ring_consumer` gate over the real binary (`a_run_writes_its_window_recorder_decision_into_run_json`): without it a build that never writes the key leaves every attach on the UNKNOWN arm, which PROCEEDS, so the feature would ship inert with the attach suite green. The checkpoint window-head arms (Linux only): `a_one_rank_capture_whose_window_starts_after_the_first_reads_verifies_by_read_identity` (a capture whose shortened window holds none of the run's first reads begins at a flagged boundary and `--verify` feeds it by read identity) and `the_window_heads_of_the_plain_run_graph_stay_clear_of_its_stage_rims` (each stage's records at every window head against its rim, one `WINDOW_HEADS` line per stage, over two cadences); `mp_support_verdict_test.rs` pins the count on hand records |
| `crates/cerulion_core/tests/notify_elision_iox2_test.rs` | A data-only recording tap keeps publisher notify-elision armed (a listener-full tap disarms it) |
| `crates/cerulion_cli/tests/mp_record_e2e_test.rs` | Multi-process `graph run --record` acceptance over the real binary: one finalized bag, per-rank manifests, departure sentinel |
