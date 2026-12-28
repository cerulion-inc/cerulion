# CLI internals: `cerulion_cli_engine` + `cerulion_cli`

Contributor dossier for the CLI layer. `cerulion_cli_engine` is a library holding ALL
command logic; `cerulion_cli` is the thin clap binary over it (parse + dispatch + exit
codes). The engine is independently testable without spawning processes, which is why
almost every contract below is pinned by an engine test and only the process-level
behavior (exit codes, signals, completion stdout protocol) by a binary e2e.

Related user-facing docs: `docs/cli_completions.md`, `docs/schema_resolution.md`,
`docs/multi_process.md`, `docs/auto_partitioning.md`, `docs/networking.md`,
`docs/replay_determinism_footguns.md`, `docs/user-api.md`.

The `remote_shell::session_plan` library function prepares paired session helper
arguments without spawning a process. It accepts a `connect_cmd::plan` result, retains its
identity and route options, and puts exec arguments literally after `--`. Shell and
exec witness paths must be nonempty UTF-8 without NUL; policy requests use no witness
path. Callers must check `require_network` before identity lookup or helper resolution.
Its typed refusal and the pure `network_refusal` diagnostic share the query-side
network rules: `CERULION_NETWORK` uses the fail-closed parse, and
`CERULION_NETD_NETWORK` disables access only for the exact value `off`.
`CliError::RemoteShellNetworkRefused(String)` carries that diagnostic. Rust callers
with exhaustive matches on `CliError` must handle the new variant or a fallback arm.

`remote_shell::run` resolves explicit pins and endpoint IDs locally. Other selectors
use the owned account catalog, with canonical `account:<robot-id>` routes; duplicate
names and collisions with cached LAN names require an explicit selector. Account
login/key identity is checked before and after the bounded revocation-refresh
wait, and cancellation prevents helper startup. A failed refresh is reported;
timeout does not cancel its request worker, which may later replace the epoch
cache atomically. A changed login or key refuses the operation.
Only public account/key context and locked-store paths enter the helper arguments.
The helper owns proof handling and returns its actual exit status to the caller.
Account-session tests forward real loopback account responses, observe requests
before mutating identity or cancellation, and assert helper refusal and unchanged
cache bytes after a real HTTP refusal. Both network switches are tested before
lookup, with a successful request through the same observer after re-enabling.

---

## 1. `cerulion bag play --resim`: exit-code contract

The surface is `cerulion bag play <bag> --resim all [--verify] [-u|--duration D]
[--strict-state] [--allow-param-change] [--record-out FILE] [--report FILE] [--tolerance YAML]
[--feed-index-budget BYTES] [--verifier-record-budget COUNT]`. `resim_cmd.rs` owns flag legality and
the neutral renderer, `replay_cmd.rs` the entry gates and the stable exit-code surface, and
`replay_engine.rs` the deterministic re-execution itself. The bag is the golden: it carries
the graph, env snapshot, recorded frames, and scheduler trace, and the run re-executes the
workspace's CURRENT cdylibs against it.

For single-worker Flashback verification, a final boundary with no other work
and no evidence of a successor is outside the comparison. Use a step index to
stop the replay and keep the original trace endpoint for validating frame
timestamps. Frames whose timestamps tie the last proven step stay in the
comparison, since the shared timestamp cannot place them in the omitted step.

There is no replay verb under `cerulion` and nothing hidden behind it: no behaviour and
no stub variant that diagnoses the spelling. Typing `replay` after `cerulion` gets clap's plain
`unrecognized subcommand`, exit 2. There is no `Replay` variant to intercept, above the
login gate or anywhere else (`crates/cerulion_cli/src/cli.rs`, pinned by
`removed_verb_tests::removed_replay_verb_is_an_unknown_subcommand`). A bare `--resim all`
is NEUTRAL: it re-executes and REPORTS, claims nothing about
matching the recording, and exits 0 on any completed run. `--verify` is the verdict opt-in
and carries the whole contract below. Neutrality scopes EXACTLY the two comparison codes
(1 and 6); 2, 3 and 5 mean the re-execution could not be performed and stay loud in both
modes. `--duration D` bounds the run in SECONDS OF BAG TIME and is legal in both modes (a
per-rank resim has k step axes and no shared step number, which is why there is no tick
bound); `--record-out` shapes what the run PRODUCES and is legal in both modes
(`resim_record_out.rs` owns the file: `create_new`, one channel per produced topic labelled
with the schema the re-executed graph publishes, opened only after the whole-run checks so a refused
bag creates none, a partial file removed on any run that does not finish, its writer abandoned first
when the run stops before finalize (`BagWriter::abandon`, so no unfinalized-writer warning; a removal
that fails warns), and the
engine's `ReplayOutcome.record_out` names it in the report); `--report` and `--tolerance`
REQUIRE `--verify`, and so does `--feed-index-budget`, the bytes a fed replay's frame
index and the producer labels it reads are charged (`replay_feed::FeedNeed::check_budget`;
default 1 GiB). `--verifier-record-budget` needs only `--resim`, is legal in both modes and refuses `0`
(`replay_engine::DEFAULT_VERIFIER_RECORD_BUDGET`, 3000000, bounds each rank's read log, frame index
and per-pass schedule; the separate 200000 reads inside one step is a fixed guard it never raises).
Every misuse exits 2, never 1:
under `--verify` 1 means "your code diverged", so a malformed invocation reported as 1
would make CI announce a regression that does not exist.

| Code | Meaning |
|---|---|
| 0 | pass |
| 1 | data violation (including a per-field tolerance-exceeded) |
| 2 | bag I/O / not replay-grade / bag↔graph mismatch / schema-drift preflight |
| 3 | node failure: cdylib load error, OR panic-class execution failure mid-replay |
| 4 | tolerance-YAML validation error (pre-flight, before any cdylib loads) |
| 5 | internal error (panic, transport, scheduler) |
| 6 | structural trace divergence |

Code 7 is NOT a resim outcome: it is the CLI-wide "authentication required" refusal
from `login_cmd`'s gate in `main`, listed with the replay codes only so the whole
exit-code space stays visible in one place.

Rules that must not drift:

- **Precedence 3 > 6 > 1**: root cause over symptoms (a crashed candidate explains both
  a diverged schedule and missing frames). The verdict output still renders every block.
- **Exit-3 detection is structural** (the catch site / FFI failure codes), never message
  text. A deterministic tick `Err` is normal execution and replays to exit 0.
- **A `--report` write failure never masks a failing verdict**: a failing run keeps its
  code and emits one loud `error!`; only a PASSING run converts the write failure into
  exit 5.
- **Exit 4 is a pre-flight gate**: unknown/misspelled key, out-of-range threshold,
  unresolvable topic/field name (with ranked suggestions), or a non-`bit_exact` metric on
  a publisher-opaque field; all refused before any cdylib loads. When both an exit-4 and
  an exit-2 problem exist, exit 4 wins.
- **Schema-drift preflight (exit 2)**: each produced topic's recorded first-frame schema
  hash (only when the bag channel's recorded hash recipe matches the current one, or is
  the previous one and `bag_hash_remap::EarlierHashes` maps its hash, in which case the
  reader serves the mapped hash) is compared against the current workspace's BEFORE any
  cdylib loads; drift refuses with per-topic recorded/current hashes plus both
  remediations (re-record, or check out recording-era schemas). Other legacy-recipe
  channels, and previous-recipe channels no definition reproduces, deliberately skip the
  check.
- **Discovered-topic carve-out**: a recorded topic outside the bag's embedded graph that
  is marked `source: discovered` lands in the unmodelled class and is SKIPPED with one
  warn, never a bag↔graph mismatch. A malformed `record_coverage.json` is treated as
  absent plus a loud warn.
- **The frame-vs-boundary membership check forgives a multi-rank shutdown tail ONLY,
  and only by range.** Frames stamp their step's advanced clock (the exact value the
  step's boundary record carries), so on a healthy recording the last frame sits at the
  last boundary with ZERO margin. The "frames and trace share one writer thread, one
  batch" premise holds for SINGLE-RANK bags only: a multi-process recording's frames
  (SHM taps) and its k per-rank trace rings are cut independently at shutdown, a
  departing rank's barrier participant `Drop` opens the barrier so a survivor can
  commit one more step's frames past the last boundary the authoritative rank-0 stream
  carries (unboundedly many when a survivor outlives a dead rank 0 under
  `--peer-loss continue`), and the boundary gate itself tolerates that peer-longer
  stream. So a multi-rank LOCKSTEP bag that declares no covered range DERIVES one at
  rank 0's last boundary target (`resolve_covered_range`): a PEER-OWNED topic's frames
  past it are TRAILING: skipped by the membership check, deducted from the diff's
  expected counts, reported (`derived: true` on the report's `covered_range` + a
  cause-naming NOTE), never refused, never silent. The forgiveness is scoped to
  peer-owned topics because only a peer can legitimately out-run the authoritative
  stream: a rank-0-owned frame past rank 0's own last boundary is unreachable on a
  finalized bag (the worker banks the boundary in its ring before any publish, the
  recorder's writer drains rings after each batch's tap frames, finalize tail-drains
  the rings, and a ring overrun un-finalizes), so such a frame is a hand-edit and
  still refuses, as does a topic whose producer no manifest names. NOTE: that scoping
  DEPENDS on bagd's batch discipline; see the breadcrumb at bagd's finalize tail
  drain. Everything the boundary stream can still judge is judged at full strength: a
  mid-bag stamp matching no target still refuses exit 2; single-rank bags never derive
  (a tail frame there is genuine corruption); free-run bags are untouched (each rank
  replays to its OWN recorded end, so the class does not arise); and a DECLARED range
  always wins over the derivation, clamp and overstatement refusal included, and
  keeps the declared-capture contract's rank-agnostic forgiveness. A derived range
  with nothing beyond it
  is dropped, not reported, which keeps every pre-existing multi-rank bag's outcome
  and report byte-identical.
- **A refused read log DECLINES the frame comparison it steered; it never fails
  it.** A read-log condition never produces a data violation, and on a
  multi-process bag the read log also steers
  the cross-rank injection window. When it is refused for **a rank whose
  read-log-steered injection fell back**, that fallback can hand an injected
  frame to a fire early or late, so the rank's producers legitimately emit
  different bytes. Those topics' divergences are WITHHELD from the verdict and
  reported under `declined_frame_comparisons` (topic, rank(s), cause code, the
  outcome, and the withheld `Violation`s verbatim), with a terminal NOTE and one
  line per topic: `warn!` where divergences were withheld, `info!` where the
  topic matched under the fallback and was merely not credited; `passed`,
  `violations` and `divergence_classes` never see them, and such a topic counts
  in `topics_checked` but not `topics_passed`. The granularity is per topic
  selected by RANK. For the whole-rank census decline that is the cause's own
  granularity; for a PER-TOPIC read-log-derived refusal (`truncated_read_log`,
  `unresolved_producer`) it is deliberately WIDER than the finest truth (which
  would be "the produced topics downstream of the stood-down consumed topic")
  because the rank is the granularity the fallback is known at here, and the
  wider set errs away from accusing the candidate. The wider set is deliberate,
  not a defect. `no_read_log_coverage` is NOT in the set: it says the
  recording never carried read records for the edge, so there was no steering to
  lose, and declining on it would silently stop crediting every pre-annotation
  bag. Listing is UNCONDITIONAL: a topic that MATCHED under the fallback is
  listed too, with `matched_under_fallback: true`, and is still not credited: a
  match there is evidence the fallback reproduced the frames, not evidence the
  candidate is correct. A split topic some of whose passes' frames were not
  compared is never MATCHED: its read-log row reads `false`, and its
  `split_topic_frames_unattributed` row beside it names those ranks
  (`read_log_decline_rows`, one row per cause).
  **The bound on all of this:** the rule rests on a FALLBACK, so a refused read
  log on a rank with
  **nothing injected declines nothing; there is no fallback to withhold**,
  and no row is minted for it (the whole-rank warn says the same thing, per
  rank, in its `declines` field). One residual bounds that, the
  multi-publisher one, and it is stated in full in `read_log_forensics.md`'s
  decline row.
  **The unknown-ownership residual:** a produced topic whose OWNER rank the map
  does not name is NOT declined; it is judged and credited the ordinary way
  even when a declining rank produced it. Treating unknown ownership as
  declining would decline topics no refusal touched. A SINGLE-RANK replay has no
  owner map at all, and there every produced topic belongs to the one rank that
  ran, so the whole rank declines together.
- **The ragged-tail window opens after the last step a rank's recording PROVES ran,
  not after its last boundary.** `Scheduler::begin_step` banks step *k*'s
  STEP_BOUNDARY before any of step *k*'s fires (the same ring-before-SHM ordering the
  derived range's unreachability proof rests on), so a worker exiting in that window
  leaves a trailing boundary with no fires behind it. The resim runs that step (rank
  0's boundary stream is its clock) and re-fires there, while a ragged-tail
  rule keyed on each rank's last BOUNDARY would give rank 0 a window of
  width ZERO by construction: exit 6 plus an ExtraMessages on the rank-0-owned topic.
  The window key is `TestifiedEnd`, the last boundary step, stepped back by ONE
  **iff** that step banked no fires for that rank, and the frame diff's per-rank width
  is DERIVED from the same value, so the three gates (structural, frame, read log) still
  read one window. The step-back is exactly one and never "back to the last fire-bearing
  step": a boundary for step *k+1* proves step *k* completed, so every non-final step is
  proven and a replay fire in one is a real divergence. Fire-LESS only: a final step
  that recorded SOME fires (a SIGKILL landing mid-fires) earns nothing and still
  refuses: a partial fire set is bounded by nothing the recording carries, so the
  refusal is the tripwire. Both tolerated shapes are reported, in wording that names which
  SHAPE the bag has, but the fire-less note states its CAUSE as an either/or ("either the
  step ran and fired nothing, or the worker shut down between the step boundary and the
  step's fires — the recording cannot tell which"), because the recording genuinely cannot
  distinguish them and asserting the shutdown would be wrong on every graceful stop of a
  graph with a sub-rate node. Unlike the derived range, this half is NOT inert under free-run:
  the recorder's cut is not an artefact of the single-clock model, and a free-run rank
  is driven across its own last boundary identically. Note the rule keys on the
  RECORDING, not on the cause: a rank whose slowest node is SUB-RATE ends its stream on a
  naturally quiet step just as often as a cut worker does, and the two are
  indistinguishable in the bag (only a successor boundary can prove a step completed), so
  such a rank gets the fire-less wording and the one-step-wider window too. That is the
  cost, bounded and announced: an over-fire at exactly that one step is not caught,
  because the recording cannot say whether the step ran.
- **The bag's `graph.yaml` attachment is the EFFECTIVE in-memory config the run
  executed** (rendered by `graph_cmd::render_effective_graph_yaml` through the shared
  `prepare_recording_inputs` seam), never a copy of the on-disk graph file. The same
  renderer writes the run directory's `graph.yaml`, so run dir and bag agree by
  construction; changing one means checking the other.
- **A driver's outputs are recorded inputs**: `classify_topics` names every produced topic
  whose every in-graph writer is a driver in `TopicClasses::driver`, the driver set coming
  from `resolve_driver_set` (below). A resim never queries
  `external_source()`, so the driver fires as recorded with no device; what its tick still
  writes is published and never compared. Its topics stay in `produced` for every
  derivation about what the graph writes (the consistency checks, a cross-rank injector, the
  read gate, the `--record-out` channels) and leave only the comparison: `pass_topics`
  captures a topic only where a member other than a driver writes it and lists the rest in
  `record_out_only`, which a `--record-out` run taps (`RecordOutTap`) for the output bag
  alone, leaving out the frames its own pass's injector re-publishes on the topic, and
  `assemble_outcome` neither diffs nor counts it. A record-health-lossy driver
  topic is still a per-topic `RecordSideTapLoss`, judged in a partial report once a rank of
  its drivers completed (`topic_owner_ranks`); a topic a driver shares is owned by its other
  writers' ranks alone, so an abort in those ranks leaves it unjudged. A `multi_publisher_topics` topic a driver shares with other nodes
  (`TopicClasses::driver_shared`) stays captured: `build_capture_partitionings` leaves every
  driver out of `producible` and names in `uncompared` a driver of the pass, whose frames
  `diff_partitioned` leaves out of the diff, the tripwire and every count (the drain writes a
  replayed one to `--record-out`). A shared topic every capturing pass partitioned is judged
  per writer with no topic-level `MissingTopic`/`ExtraTopic` triage and counted as the
  partitions' sum. An unpartitioned one (any `build_capture_partitionings` fallback: no
  labels, a headerless frame, an unnamed publisher, a torn index or
  the frame-index record budget) keeps the whole recorded count, the drivers' frames
  included; `assemble_outcome` lists it in `DriverInputsReport::unattributed_topics`, whose
  NOTE says it was compared over every recorded frame, and a fed read of one is refused before
  that when its reads name more than one writer (`read_identity_frames_unattributed`, exit 2).
  Every topic, shared or not, is judged over every pass that captured it: a pass captures a
  topic its rank runs a writer of other than a driver, so a split `multi_publisher_topics`
  topic has one `CaptureSummary` per such rank, and `PassAccumulators` keeps them all.
  `uncompared` also names a pass's injector by its publisher id (`WriterKey::Origin`): it
  re-publishes the recorded frames of every foreign writer of the topic, however many, copies of
  what each writer's own pass compares or a foreign driver's recorded inputs, which no pass
  compares, so a pass's partitions hold only the writers it runs. `judge_passes` picks the
  verdict: `merge_partitioned_summaries` folds passes that all partitioned the topic into their
  union, each writer from the one pass that runs it; the only pass whose own writers published a
  frame (`CaptureSummary::own_replayed`, which leaves its injector's frames out), if it neither
  partitioned nor injected the topic (`CaptureSummary::injected`), is judged alone against every
  recorded frame, its rank the tail window; any other mix is `SplitPasses`, which
  `push_split_violations` judges: the partitioned passes per writer, the rest counted together
  (the recorded frames no partition holds against their `own_replayed` and, once each, the
  recorded frames of a driver none of them runs that any pass's injector re-published, a
  partitioned pass's included, `SplitPasses::driver_copies`, which an injector counts by frame
  index where the injection names each frame's writer, `DriverCopies` and
  `CaptureSummary::injected_drivers`; a fed pass opens no injector, so a fed `--verify` counts
  none and fails such a topic), an injecting pass's one stream compared with every
  recorded frame, and a pass of its own writers' frames alone, beside another whose writers
  published frames, returned as `SplitUnjudged`, which `assemble_outcome` DECLINES
  (`split_topic_frames_unattributed`, its one-stream verdicts withheld) when nothing else on the
  topic failed. The ragged-tail frame tolerance (`tail_extra_ranks`) bounds a partitioned
  topic writer by writer, each writer's extra frames within its rank's tail width times the most
  frames it published in one recorded step (`PartitionCounts::burst`, `writer_bursts`), and a
  one-stream topic by the sum of its ranks' windows at the topic's largest one-step burst
  (`RecordedMessages::max_burst`); a split topic is bounded part by part
  (`SplitPasses::tail_extra_ranks`), its one-stream passes' frames together by the sum of their
  ranks' windows, guarded by the frames it compares (`SplitPasses::tail_clean`). `--tolerance`
  rows fold across passes to one per field and metric (`fold_tolerance_worsts`). A metadata read that fails
  keeps the node's topics compared. `plan_driver_topic_feeds` returns `DriverTopicFeeds`. A
  LOCKSTEP pass decides its own fires, so nothing fires a driver: one WARN names every
  driver node and every topic one writes, shared ones included, and still fires for a
  driver with no output. A free-run plan sorts the topics into fed (INFO), unfed and unread
  (one WARN each): a pass that is not fed injects no in-rank topic, so a topic a node reads
  in a rank running one of its driver writers is unfed, a shared one too, while fed and
  unread hold only the topics drivers alone write (a shared topic is compared over its
  other writers, or over every recorded frame when unattributed). A `0/0` tally with a driver warns that nothing was compared. The same
  classification rides the outcome as `ReplayOutcome::driver_inputs` (`driver_inputs_report`
  over the plan; a lockstep plan counts every driver topic a node reads as unfed), so the
  `--report` JSON and the verdict NOTE lines (`render_driver_input_lines`, PASS and FAIL alike)
  carry it, not log text alone; `ResimReport::driver_lines` carries the same lines into the
  neutral summary, whose match observation names the left-out driver frames when
  `driver_frames_uncompared` (`DriverInputsReport::leaves_driver_frames_out`). The driver set
  comes from the recording: `recorder.json`'s `node_external` (each native node's flag, from
  the LOADED `info()` through `replay_engine::is_external_policy`, the predicate the
  candidate set `external_node_ids` uses too) is read at gate 2b, right after the
  completeness check, as contract key 3 (`RecordedDriverStamp`), and admitted at 6b, once
  the graph is parsed, against the embedded graph's native nodes (`DriverStamp::admit`,
  the type's only constructor; an unreadable stamp refuses `BagInvalidAttachment` there,
  and a node too many or too few refuses `RecordingInconsistent`).
  `resolve_driver_set` (pure) then classifies from the stamp and refuses
  `ReplayError::DriverSetDrift` (exit 2, every node in id order, both directions) when the
  candidate set differs, after `NodeLoad` and the resume refusals, under `--verify` and the
  neutral resim alike. A bag with no stamp takes the candidate set, with ONE warn when it is
  non-empty, and `DriverInputsReport::declared_by` (`recording` or `replayed_build`) and the
  NOTE parenthetical say which. Pinned by `driver_topic_tests`, `driver_stamp_tests`, the
  stamp arms of `replay_gates_test.rs`, the driver-graph arms of `replay_engine_test.rs`
  (the `drv_*` fixtures: the unstamped ones pin the older-recording arm, the stamped ones
  the match and both refusals) and `replay_driver_stamp_cdylib_test.rs`, which carries a
  stamp from the gate to the engine's refusal through `run_replay` over a workspace
  cdylib; `docs/bag.md` states the user-facing rules.
- **Environment divergence prints once and never changes the exit code.** A resim never
  applies the bag's `env.json`: its nodes read the replay shell's environment, and
  `replay_engine::compare_env_against` compares the two (no `env.json`, no comparison). One
  pure rule, `env_reader`, names the variables that can change the re-execution
  (`CERULION_`, `IOX2_`, `LD_`, `DYLD_`, `PYTHON`, plus the exact name `CARGO_TARGET_DIR`,
  which `graph_cmd::cdylib_target_base` reads to pick the node library build directory,
  minus every name the recorder's secret marker rule marks); such a variable set only at
  replay is `Added`. The terminal text has one source, `render_env_divergence_lines` (a
  `WARNING:` per such variable, then one `NOTE:` counting the rest, with no value or hash),
  printed by the verdict and, through `ResimReport::env_lines`, by both arms of the neutral
  summary. The engine logs each divergence once (`log_env_divergences`, after the report
  write): an `info!` for every divergence on a run that returns its outcome, and a `warn!`
  for a loud one on a run that returns an error instead (a rank aborts, or a passing run's
  `--report` cannot be written), where the CLI prints only that error (the others stay
  `info!`). At the quiet default each divergence shows once; with `-v` a loud one also
  shows as its `info!` line, as a violation does. The `--report` entry's `read_by` is
  derived from the name by the same rule.
- **Cross-host bags warn, never refuse**: bags carry a `__cerulion/recorder.json`
  host-identity attachment; replay warns on a cross-arch/os bag (float ULP-skew
  advisory). Absent = silent back-compat; malformed = loud warn.
- Nondeterministic node code (wall clock / RNG in a tick) replays as an exit-1 byte
  mismatch, provably NOT a trace divergence. The footgun catalog is
  `docs/replay_determinism_footguns.md`.

### Tolerance engine

`--tolerance YAML` RELAXES the diff. Metrics: `max_abs`, `max_rel`, `rmse`, `bbox_iou`
(feasibility-matched: PASS iff a perfect matching exists using only pairs at or above
`min_iou`; permutation-invariant; the reported worst value is the bottleneck pair),
`set_equal`, `set_subset`, `ordered_list_equal`. Resolution precedence per schema field:
`fields[path]` > topic-wide `metric:` > `default_metric`. Everything resolving to
`bit_exact` and every untargeted topic stay byte-exact, so a drifting sibling field is
still caught. A topic-wide or default metric requires EVERY covered field to be
metric-decodable, else exit 4. An all-`bit_exact` document is a loudly-warned no-op.
Worst-value tracking is O(1) running state per `(topic, field)`; frames are never
buffered; replay memory stays bounded by advise-behind eviction in the bag reader.

### Numeric false-pass classes (hunt these in any comparison/tolerance code)

1. **NaN-discarding folds**: `f64::max`/`min` silently drop NaN: a mid-computation NaN
   folds the running worst to 0.0 and passes divergent data. Gate on `!x.is_finite()`,
   not `is_nan()`; sentinel infinities get byte-exact compare.
2. **i64/u64 → f64 widening**: integers above 2^53 collapse: two distinct ns timestamps
   widen to the same f64 and diff to 0.0. Use integer-domain math for 64-bit int fields
   and reject precision-lossy metrics on them at validation time.
3. **Length-derived envelope fields**: when payload lengths may legitimately differ,
   any header field derived from length byte-fails the whole frame; compare envelopes
   field-wise excluding exactly the length-derived fields.
4. **Max-sum assignment is the wrong objective for a floor verdict**: it can false-FAIL
   when an all-above-floor matching exists. Check FEASIBILITY and report the bottleneck
   (this is why `bbox_iou` is feasibility-matched).

---

## 2. `graph run` / `graph levels` / `graph profile` / `graph partition`

### `graph run`

- **Multi-process by default** on Unix under the real clock: an unpartitioned graph
  derives a partition (cost-fused via `graphs/<name>.costs.yaml` when present, else
  process-per-node) and runs supervisor + one worker per group. A `process_groups:`
  block is respected as written. Non-Unix falls back to the monolith with a loud notice.
- **Explicit save only**: terminal and non-terminal runs adopt derived groups in
  memory without a prompt or a partition preview. `--yes` writes the groups with a
  `.bak` backup; `graph partition` retains the detailed preview and interactive
  confirmation. `--auto-partition` uses the same policy over an existing block.
  Partition refusals leave the graph file and its backup untouched. The real CLI
  tests exercise empty PTY stdin and non-terminal stdin, verify both nodes' recorded
  output against hand-written bytes, and assert the owned workers disappear on Ctrl-C.
- `--single-process` opts out entirely; `--auto-partition` re-derives over an existing
  block and conflicts with `--single-process`; virtual/external clocks keep the monolith
  routing. The in-memory derived plan and the written plan must be equal, pinned by a
  JSON-equality test in `graph_run_preflight_test.rs`.
- **Network decision** (`resolve_run_network` → `Off | Inert | Strict | Permissive`,
  pure, pinned by `network_run_gate_test.rs`): no/disabled `network:` block ⇒ Permissive
  (on Unix the shared `cerulion-netd` daemon hosts the plane; graph/worker processes
  stay network-free); an enabled block ⇒ Strict (verbatim locators, egress allow-list,
  declared ingress), routed to a per-run `graph run-gateway` child because the shared
  permissive session cannot represent verbatim locators or a per-run allow-list;
  `--network off` / `CERULION_NETWORK=off` ⇒ Off with a loud kill-switch warn;
  virtual/external clocks ⇒ Inert. Run SHAPE is not an input; networked multi-process
  is first-class. `--record` KEEPS the network; only record plus a declared `ingress:`
  block is refused, naming both workarounds.
- **Run directory**: every `graph run` (recorded or not) writes
  `~/.cerulion/runs/<sanitized-graph>-<run_id>/` (`run.json` + `graph.yaml`/`env.json`/
  `recorder.json`) and announces it on the run registry. Never fatal: any bookkeeping
  failure is exactly one `warn!`. The write sits after the partition pre-flight and
  before deployment dispatch, and the recorded `process_groups` comes from the RESOLVED
  deployment, never from the config's own flag (the config may not reflect an in-memory
  derived partition). `recorder.json` is the exception: it carries each node's driver flag
  from the LOADED metadata, so `write_run_recorder_best_effort` writes it once the nodes
  load (the monolith after `load_node_factories_from_cache`, the supervisor after
  `loaded_entry_infos`) and before any ring is named in `run.json` or the window recorder
  spawns; `bag_cmd::read_run_artifacts` reads `run.json` first, so a declared ring implies
  the file unless its write failed, and a bag or capture that carries the trace without it
  embeds no graph (`RunArtifacts::graph_yaml_to_embed`, named in the attach's
  `artifacts_unreadable`), so it is viewed, never re-executed under assumed contract keys.
  Source-order pins hold both.
- **Launch arguments**: `graph run <NAME> [NAME:=VALUE]...` reads the graph through
  `graph_launch_args::graph_read_raw_with_launch_args`, the same read `graph_read_raw` makes
  with no overrides, so every verb sees the resolved graph. The resolution is
  `cerulion_core::graph::launch_args` (pure): it lifts `args:` out of the YAML tree and
  substitutes `${name}` into `prefix`, output `topic`, input `source` and `params:` values
  before `GraphConfig` deserializes, so `GraphConfig` carries no `args` field and keeps
  `deny_unknown_fields`. The words are checked by a clap value parser at parse (a word that is
  not `name:=value` is a usage error, which keeps the bare `--record` positional contract), and
  the run's embedded config is the resolved graph, so the recorded `graph.yaml` has no `args:`
  and no reference, and a resim resolves nothing: a document with no `args:` and no overrides is
  read as written, `$` included, so resolution is a fixed point (Replay = Live over a `$$`
  escape or a `$$` in an override value). The parse returns an `ArgProvenance` beside the
  config (which argument fed which whole-reference `params:` value); `graph_read_raw_with_launch_args`
  threads it to `graph_params_check`, whose refusal names the argument and the override.
  `graph_edit` wires from `parse_graph_as_written` (the output's `topic` text with its
  reference) while judging and guarding on the resolved config. `graph run --yes` under
  overrides that change the wiring (`graph_launch_args::overrides_change_wiring`, judged on the
  bytes read, before the prefix fill) runs the pre-flight with saving off, so it never writes;
  when the outcome would have written (`InMemory`) the `--yes` run is refused, and when the file
  already carries exactly the derived partition (`AlreadyCurrent`) the run proceeds.

### Engine library migration from 1.0.0

The published `cerulion_cli_engine` 1.0.0 package exposes the graph-run partition
APIs in [`partition_emit`](https://github.com/cerulion-inc/cerulion/blob/36135c33a10a09aa0dc6e7e7317c7f93c4f63ef8/crates/cerulion_cli_engine/src/partition_emit.rs#L1515).
Removing their public fields, lifetime parameter, function argument and outcome
variant breaks Rust callers. SemVer in 1.x does not cover the `cerulion_cli_engine`
library API (see `CHANGELOG.md`), and these changes ship in a 1.x minor release with
the workspace version and internal dependency pins updated together under the
lockstep release policy in `Cargo.toml`. Rust code that calls the engine directly
applies the migrations below.

| 1.0.0 API | Migration |
|---|---|
| `PartitionConsent<'a>` with `auto_partition`, `assume_yes`, `is_tty` and `confirm` | Use `PartitionConsent` without a lifetime and initialize only `auto_partition` and `assume_yes`. Remove the terminal probe and confirmation provider. |
| `PreflightOptions` with `re_derive`, `lenient_costs`, `assume_yes` and `is_tty` | Initialize only `lenient_costs` and `assume_yes`. |
| `run_auto_partition_preflight(root, name, config, raw, opts, confirm)` | Remove the final confirmation argument. The helper derives groups and adopts them in memory unless `assume_yes` requests persistence. |
| `RunPartitionOutcome::KeptExisting` | Remove this match arm. To keep declared groups, skip re-derivation and retain the original config through the declared-layout path. |
| `PartitionIntent::Derive { re_derive }` | Match `PartitionIntent::Derive` as a unit variant. The pre-flight detects an already-current file itself, so no caller needs the flag. |
| `run_dir::PartitionProvenance::KeptExisting` (`run.json` label `kept-existing`) | Remove this match arm. No run writes the label any more; a reader keeps accepting it only for run directories written by 1.0.0. |

`graph_run` accepts `Option<PartitionConsent>` with the same two choices. A caller
that wants to respect an existing `process_groups:` block passes
`auto_partition: false`. When the resolved intent derives groups, the derivation
becomes the runtime layout even when the file stays unchanged. Direct preflight callers
that want to retain the original layout must make that decision before invoking the
helper, because it no longer has a declined-confirmation result.

`assume_yes: false` leaves the graph file and backup untouched on terminal and
non-terminal runs. Set `assume_yes: true` only for an explicit save decision; it uses
the atomic writer and backup. For detailed inspection and interactive saving, use
`cerulion graph partition <NAME>` or the engine's `graph_partition` API. Its separate
inspection and confirmation contract remains available.

### `ros2:` graph entries (spawn + supervise only)

A graph entry with a `ros2:` block instead of `type:` is a stock ROS 2 process the run
SPAWNS beside the native graph, on the identical child environment the `cerulion ros2`
pass-through verbs stage (`ros2_cmd::stage_base_child_env` is the one shared seam:
`RMW_IMPLEMENTATION=rmw_cerulion`, `LD_LIBRARY_PATH` + a staged ament prefix on
`AMENT_PREFIX_PATH`, and the preload matrix: auto-inject `libcerulion_heaphook.so` when
present beside the rmw lib, `CERULION_ROS2_PRELOAD` as an ADDITION that stacks ahead of the hook (`user.so : hook :
ambient`, user's first) or the `off`/`none` kill switch;
`decide_preload` is the pure oracle). The verbs themselves are VERBATIM pass-throughs
dispatched by `main`'s raw-argv intercept BEFORE clap (a leading `--prefix` must reach
ros2 untouched; the clap variants exist for help + completions only). Design rules, each
with a validation pin in `crates/cerulion_core/tests/graph_test.rs`:

- **Validate whole, then split.** `validate_graph` runs on the FULL file (the entry's
  shape rules: `type:` XOR `ros2:`, no ports, `package`+`executable` XOR `launch`,
  scalar `params`, never the only node kind, never in `process_groups:` /
  `level_assignments:`). `graph_run` then lifts the entries out with
  `GraphConfig::take_ros2_nodes` BEFORE the partition preflight, deployment planning,
  the recording's effective-graph attachment and the runtime build, so every seam below
  it sees a plain native graph. BOTH embeds (the run directory's and the recording's
  `graph.yaml`) render the effective config CLONED BEFORE the split (`embed_config`,
  threaded through `RecordingRun` / `SupervisorRecordingStart` / `RecordingInputSpec`):
  the whole run, in authored node order, interleaving included (the earlier re-append
  helper is gone). The resim preflight lifts them back
  out (one warn + `ReplayOutcome::ros2_entries_skipped`; never a BagGraphMismatch, never
  a respawn; pinned structurally by `ros2_resim_no_respawn_test.rs` and behaviorally by
  the record→resim e2e arm), and `bag info` renders them as their own section. A
  `--verify` replay feeds the native reads of such a bag by identity like any other
  (`replay_engine_test`'s `a_verify_replay_beside_a_skipped_ros2_entry_feeds_every_take_by_identity`);
  no refusal names the skipped entries.
  `GraphRuntime::build` refuses a config that still carries one, by name.
- **Core derivations are native-only** (`GraphTopology::build`, `build_trigger_edges`,
  `validate_process_groups`, the partition derivations): `graph levels` and
  `graph partition` need no extraction and stay accurate; `graph profile` extracts (it
  builds a runtime) and says the snapshot covers native nodes only.
- **Supervision** lives in `crates/cerulion_cli_engine/src/ros2_graph.rs`: children spawn in
  their own process group (the recorder precedent: the graph process drives the
  teardown), a death-watch thread polls `try_wait`, and the ONE pure decision
  `classify_child_exit` maps an exit to the run's `--peer-loss`: exit 0 ⇒ warn + continue
  (a sidecar finishing must not stop the robot), non-zero/lost ⇒ `continue` warns and
  runs degraded, `fail` flips the run's `running` flag (the graph drains exactly as on
  Ctrl-C) and `finish` turns the drained `Ok` into the `Err` naming the entry. Teardown
  is per child freeze → peek → SIGINT: SIGSTOP (uncatchable; a stopped child cannot
  exit), a `waitid(WEXITED | WSTOPPED | WNOWAIT)` peek so an exit already in flight is
  judged as the child's OWN death by the run's policy and never as this teardown's stop, then
  SIGINT + SIGCONT; the 10 s `ROS2_CHILD_SHUTDOWN_GRACE` for `ros2 launch` to wind its
  nodes down; then a SIGKILL backstop to the child's WHOLE process group (each entry is
  spawned as a group leader, so the launched nodes go with it). A leader that dies on its
  own takes its group with it before it is reaped, on every path that reaps one, with two
  stated residuals: a group kill the kernel refuses is logged loudly and the leader alone
  reaped; a leader whose peek the kernel refuses is judged from `try_wait` alone with its
  group untouched. `Drop` is the never-orphan floor on error paths: no grace, no SIGINT,
  the group SIGKILLed at once. Spawn
  happens once, before the deployment dispatch, so every run shape (supervisor, record,
  both monolith arms) gets the same children, and each exit folds through `finish`.
- **No product seam for tests.** The spawner resolves `ros2` through `PATH` and the rmw
  lib through `CERULION_LIB_DIR`, so the e2e puts a fixture `ros2` script first on the
  child's PATH and an empty `librmw_cerulion.so` in a fixture dir; zero test-only surface
  in the YAML or the CLI.

### `cerulion ros2 migrate`: loaned-message rewrite

Two halves with a versioned JSON seam between them. The AST prover/rewriter is a
standalone clang LibTooling tool (`tools/ros2_migrate/cerulion_ros2_migrate_clang.cpp`)
built and gated ONLY in the ROS 2 toolchain container; the Rust workspace never links
libclang; the tool consumes `compile_commands.json`, proves the safe publish pattern
from the AST, and emits byte-range edits + refusal candidates (fixed reason vocabulary,
documented in its header) as sorted, deterministic JSON. The Rust half
(`cerulion_cli_engine::ros2_migrate`) orchestrates: per-TU engine runs through the
`MigrateEngine` seam, merge (header-site dedupe; overlapping proposals demote to
`conflicting-analyses` candidates), edit application only after re-verifying the
original bytes on disk, and ONE `MigrationPlan` serving both modes: the dry-run's
printed diff and `--write`'s patch file are the same bytes by construction. Design
rules:

- **Dry-run is the default and writes exactly one thing**: the machine-readable
  manifest at `.cerulion/ros2-migrate-manifest.json` (atomic temp+rename). The manifest
  carries the workspace git key (HEAD + tracked-dirty), candidate/manual/rclpy lists,
  counts, and a consumer-owned `decision` slot this verb writes as `null` and preserves
  VERBATIM on refresh: the launch-time offer flow records a declined offer there, and
  a manual dry-run must not forget it. `--write` clears the candidates it consumed and
  re-keys to the post-commit HEAD.
- **The diff renderer is derived from the edit spans, not a heuristic diff**: change
  runs are per-edit, so the fill lines between the decl edit and the publish edit
  render as CONTEXT (the chosen 3-line diff shape). Reversibility is pinned with REAL
  `git apply -R` restoring the original bytes.
- **`--write` gates**: clean tracked tree (untracked files tolerated EXCEPT one the
  migration would edit; no committed baseline means no one-commit undo; untracked
  files are enumerated INDIVIDUALLY via `--untracked-files=all`, because git's default
  collapses an entirely untracked package to one `?? dir/` entry that matches no
  planned file and would let the gate commit a file `git revert` then deletes), consent
  (TTY y/N or `--yes`; non-TTY without `--yes` refuses naming both), then ONE commit +
  `cerulion-ros2-migration.patch`, then the automatic
  `colcon build --packages-select <affected>` (affected set via the public
  `derive_affected_packages` walk; the launch-time offer flow reuses it). A build
  failure exits 1 naming `git revert <sha>` + the patch; the commit stays. The write
  window polls an injected `interrupted` seam (the CLI arms a flag-flipping Ctrl-C
  handler for `--write` only) at three safepoints (pre-write, between file writes,
  pre-commit), and a trip rolls back what was written and refuses; anything the
  rollback cannot restore (a write failure) or deliberately preserves (foreign
  content) is reported for hand repair, never silently dropped.
- **The write batch holds the workspace lock, in the variant whose wait the user can
  end.** `--write` serializes against every other Cerulion
  writer on the SAME root (a second `migrate`, and `ros2 attach`/`node`/`graph`/
  `schema`/`cerulion-wsd` where the colcon and Cerulion workspace roots coincide) on
  `<ws>/.cerulion/workspace.lock`. The lock is per-ROOT and `--workspace` is the COLCON
  root, so two migrations of different workspaces inside one git repository are NOT
  serialized against each other even though they share an index (the in-lock
  `staged_all`-vs-`staged_ours` refusal catches the common case of that, but it is a
  TOCTOU check, not a backstop: `git commit` takes the whole index, so two
  migrations in one repository can each pass it before the other stages). Scope is exactly the
  write batch: taken AFTER consent (holding it across the analysis and an interactive
  prompt would block every other writer for as long as a human reads a diff), covering
  the TOCTOU re-verify through the commit and the manifest refresh, released BEFORE the
  colcon build (a compile, not a mutation). It is
  `WorkspaceLock::acquire_interruptibly` and neither blocking constructor, for a reason
  per rejected constructor. (1) `acquire_and_track_gitignore` appends `.cerulion/` to an
  existing `.gitignore` the first time it creates the lock directory, a TRACKED
  modification, and this verb promises a dry-run modifies nothing and a rolled-back
  `--write` leaves a pristine tree (MEASURED, when the tracked write still lived in the
  default constructor: swapping it in fails `write_rolls_back_when_the_commit_fails` and
  `a_failing_source_write_rolls_back_files_already_written` on `M .gitignore`). (2) BOTH
  blocking constructors block in the kernel, and `ctrlc` installs its handler with
  `SA_RESTART`, so that `flock` is auto-restarted and answers no signal; a wait entered
  AFTER the user consented, in the one verb whose interrupt safety is a documented
  contract, must be endable; the variant polls (on the kernel `flock` AND on the
  reentrancy registry's condvar, so a same-process peer's hold is interruptible too) and
  reports `AcquireError::Interrupted` when `deps.interrupted` trips. That enum
  deliberately has no `From` into `CliError`, so `?` cannot skip it and migrate must match
  every arm; it turns the interrupt into a DISTINCT refusal, `interrupted while waiting
  for the workspace lock at '<path>'`, not the bare `interrupted — …` the write
  safepoints use. The two have different causes and different remedies (you were queued
  behind another `cerulion` and gave up, versus your Ctrl-C landed mid-write), and the
  separate wording is also what lets a test tell the two paths apart. A THIRD arm,
  `AcquireError::Internal`, carries the lock's own internal-bug refusals (it re-entered
  its own acquire; its reservation vanished mid-acquire) and says so; folding them into
  the failure arm would send a user to audit a `.cerulion` that is perfectly fine, for an internal bug.
  Since
  `git commit` runs inside the lock, a `pre-commit` hook that shells out to a Cerulion
  WRITER verb on the same root deadlocks against this run; hooks are the user's
  responsibility, and the colcon build is outside the lock for the adjacent reason. On a
  non-Unix build the guard is a declared-weaker no-op that locks nothing, like every
  other `WorkspaceLock` caller. The dry-run takes no lock at all, not because it cannot
  (`acquire_read` creates nothing) but because its one product is HEAD-keyed, so a
  manifest written by the loser of a race is discarded by its consumer; the accepted
  cost is that a dry-run running beside a `--write` can report a half-migrated tree.
- **Rollback destroys only what it can PROVE is the migration's** (the fd-bound
  guarantees in this bullet are UNIX-SCOPED: the non-Unix build carries
  declared-weaker fallback arms (path-joined I/O, a unit `FileIdentity` that always
  compares equal, path-level type gates) per the `#[cfg(not(unix))]` arm's own
  comments in `ros2_migrate.rs`; a path or symlink swap is not defended there): every
  source restore is bound to the fd it validated (`anchored::RestoreFile`: one open,
  read + fstat identity + disposition + rewrite through the SAME descriptor, so an
  atomic replace landing after validation retargets the path, never the restore), and
  the
  rewrite RE-VERIFIES the content through that descriptor immediately before
  truncating, so an in-place same-inode edit landing after validation WITHDRAWS the
  restore (reported; residual: the re-verify narrows that window to the
  adjacent-syscall gap between the confirming read and the truncate; closing it
  outright would need mandatory locking no portable API offers). A vanished file is
  recreated strictly into absence (`O_EXCL`); the patch teardown captures whatever is
  at the patch path by ATOMIC RENAME to a private NONCE-UNIQUE quarantine name
  (pid + monotonic counter + 64 random bits, verified absent before use;
  a fixed pid-scoped name could collide with, and the rename silently replace, a
  stale quarantine left by a crashed prior run) and verifies + destroys
  only the quarantined object (ours → unlinked, prior patch restored into absence via
  `create_new`; foreign → returned in place, or preserved at the reported quarantine
  name when the path re-occupied; nothing is ever deleted unverified). The patch
  INSTALL holds the same rule: create-new FIRST, and on
  `AlreadyExists` the occupant is captured by the same nonce-unique atomic rename
  and destroyed only when it is verifiably THE FILE the preflight snapshotted:
  filesystem identity ((dev, ino) + mtime, fstat'd off the reading fd) plus the byte
  compare, never byte equality alone, since an identical-bytes file another actor
  creates after the preflight is a different file (inode recycling makes the
  identity strong evidence rather than proof; combined with the mtime and the
  unpredictable capture name there is no constructible collision); a file that
  appeared at the path after the preflight check is refused and given back
  byte-untouched, never unlinked. Foreign state
  (replaced bytes, in-place edits, planted links, hook-staged index entries) is
  preserved and reported. Stated residuals: the index unstage's `git show`-to-`git
  reset` gap (git has no per-entry compare-and-swap; the harm is re-derivable: the
  worktree is untouched and a discarded entry is one `git add` away), and the in-place
  rewrite window above.
- **No inert shipping**: the engine binary resolves via `CERULION_ROS2_MIGRATE_TOOL`
  (must exist when set), beside the `cerulion` binary, then `PATH`; absent means exit
  69 with the container build instructions, never a silently-empty analysis.
- **rclpy is report-only** (no loaned-message API upstream); the report and manifest
  state the true floor.

### `graph levels`

Read-only derived DAG levelization view: nodes + trigger policies per level, triggering
edges, the `process_groups:` band mapping, and a spawner-consumability verdict. An
invalid partition prints in full, then exits nonzero. `ros2:` entries are listed apart
from the DAG as spawned, unscheduled processes, and the `nodes:` count excludes them.

### `graph profile`

Profiles LIVE (real clock only; network-inert) and writes per-node p50, per-edge rates,
and a FROZEN default budget (`derived_budget_ns` / `profile_cores`) to
`graphs/<name>.costs.yaml`, the auto-partitioner's input; the `hop:` block is
user-editable. Per-node fire targets are auto-derived from a warm-up projection;
profiling stops when every warm-up-active node meets its own target, at `--duration`,
or on Ctrl+C (harvest isolation re-projects to the actual window, so an early Ctrl+C
never over-projects). `--fires N` is the uniform-target override. Under-sampled nodes
are ISOLATED: no fabricated cost, a loud warn (silent-through-warm-up marker +
starved-trigger hint where applicable), and the command still exits 0.

The e2e (`graph_profile_iox2_test.rs`) separates load-insensitive claims (asserted
unconditionally) from rate-target claims (routed through a pure starved-run classifier),
so a loaded machine degrades the test visibly instead of flaking it. Keep that split
when adding arms; the load-bearing assertions are counters and artifact shape, never CPU
percentages or wall-clock bands.

### `graph partition`

Derives and WRITES the `process_groups:` partition. Cost-aware fused when a costs
snapshot exists; an explicit `--costs` path must exist and parse; malformed is a hard
Err, never a silent fallback to the baseline; no snapshot ⇒ process-per-node baseline.
`--budget-ns` defaults to the artifact's frozen `derived_budget_ns` (readers never
re-derive it; `graph run` resolves its default through the same point). The rewrite is
SURGICAL: only the `process_groups:` block changes, a stale `process_group_order:` key
is removed (listing order IS rank order), comments are byte-preserved, and a `.bak` is
written (`rewrite_process_groups_block` + `write_yaml_atomically`, pinned by
`partition_emit_test.rs`). Consent floor: `--dry-run` wins over `--yes`; TTY previews
and asks; non-TTY requires `--yes`. Validation is replace-scoped, which makes the verb
the recovery tool for stale/broken partition blocks.

---

### `graph pause` / `graph resume`

- A run owns one pause page (a 4 KiB shared-memory word, `cerulion_core::pause_page`),
  created by `graph_run` and unlinked when the run returns; each worker plan carries its
  tag (`WorkerPlan::pause_tag`, additive, absent in an older plan).
- The verb (`cerulion_cli_engine::run_control`) resolves the run through the live-run
  registry, flips the page with one compare-and-swap, and mirrors the state into
  `run.json` (`"paused"`). The flip, the read-back and the mirror are one step under a
  lock on the run directory (`run_dir::transition_run_paused`), so two commands on one
  run take turns and the manifest always shows the state the page ended in. The verb
  writes only in a direct child of the run directory root whose `run.json` names the
  run, and refuses an unsettled registry gather rather than guess. The page is the
  truth, so running the verb again repairs a manifest a killed verb left behind.
- A graph with ROS 2 entries, a run on virtual time and a worker that cannot open the
  page get no page, or fail before ready; the stale-run sweep unlinks the page of a
  run that died without cleaning up.
- The live loop holds at the step boundary, the run clock (`PausableClock`) reads the
  page, and a barrier timeout that a pause overlaps is waited out instead of poisoning
  the run. Exit codes: 0, 4 not running, 1 not pausable or ambiguous.

## 3. `topic list`: discovery ladder and remote topics

Local topics list first and instantly; remote discovery runs by default (`--local`,
its `--no-network` compatibility alias, or the shared environment kill-switch
skips the whole remote half; `--connect`/`--listen` are repeatable and additive; the
opt-in `--scan` subnet sweep is a separate rung that must stay opt-in). The remote half
is best-effort: a session/query failure is a loud note plus exit 0, never silently
empty, never a hang.

The LOCAL half needs an iceoryx2 node. When one cannot be created, for example on
macOS when a stopped process left a stale `.shm_state` file on the namespace's global
management segment, node creation gives up after `creation_timeout` (1 s by default,
once for the mirror-attribution reader and once for the transport singleton) and the
verb exits 1 with the `NodeCreation` message, which names `cerulion clean`. It never
spins and never panics (`topic_list_dangling_shm_test`).

- **The ladder produces candidates, not sessions.** Rungs: mDNS browse (primary), the
  peer cache `~/.cerulion/peers.json` (TTL-bounded), the hostname convention
  (`CERULION_PEERS` / config `peers` / `<name>.local`), and opt-in `--scan`. No rung
  opens a zenoh session; found gateway locators fold into ONE bounded-connect query
  session (`bounded_connect: true` on the ephemeral session config: a positive connect
  timeout, single inline retry attempt, no exit-on-failure).
- **TCP pre-filter is half the defense.** zenoh 1.8 tries connect endpoints sequentially
  and propagates a connect timeout unconditionally, so one black-hole locator would sink
  every reachable robot. `query_remote_topics_with_candidates` therefore TCP-probes every
  endpoint first, in two concurrent batches (ladder candidates at
  `LADDER_PROBE_TIMEOUT`, explicit locators at `EXPLICIT_PROBE_TIMEOUT`) via the pure
  `plan_connect_set` planner (lives in `cerulion_discovery`; the probe primitive is
  shared with the subnet sweep). A dead ladder candidate is dropped and debug-logged; an
  unreachable EXPLICIT locator is dropped with a LOUD warn. On open failure the query
  retries once with the reachable-explicit set only.
- **Presence is verification.** A robot rows in `ROBOTS` only from announce presence or
  an mDNS browse answer; non-mDNS ladder finds render on a labeled
  `candidates (unverified):` line: not rows, not reachability evidence. No remote
  TOPIC collapses the `REMOTE TOPICS` section to ONE
  `remote: none discovered in N ms (...)` line (`render_remote_none_discovered`), after
  a blank line when a `ROBOTS` section rendered: the `--connect tcp/<host>:7683` hint
  when nothing was reachable, `retry` when a peer was (a given locator, a robot row, an
  mDNS answer). With no robot and no candidate there is no `ROBOTS` section either. A
  populated gather keeps the header and its rows unchanged.
- **Internal topics are hidden from the LOCAL section by default.**
  `topic_cmd::is_internal_topic` is the ONE predicate for the framework's own
  channels: the prefix list `topic_cmd::INTERNAL_TOPIC_PREFIXES` (`/__cerulion/`, its
  slashless twin, `/bagd/`) PLUS the bare `/__cerulion` token (the gateway's reserved
  rule), which no prefix can spell. `render_local_topics_section` skips them unless
  `--all`, ends the section with a count line naming `--all` when it hid any, and marks
  a shown one `internal` in the trailing column (the path stays the row's first token).
  REMOTE rows are NOT filtered: neither `render_remote_topics_section` nor the mirror
  fold consults the predicate, so a robot's own channel that reaches the announce or
  demand space, or a local mirror of one, prints as a plain REMOTE row with or without
  `--all`. `bag record --all` / `--regex` CALL the same predicate
  (`bag_cmd::auto_selectable`), so a row the listing hides is never auto-selected.
  `bag_cmd::AUTO_SELECT_EXCLUDED_PREFIXES` is an alias of the prefix slice and
  `cerulion_bagd::EXCLUDED_TOPIC_PREFIXES` is equality-pinned to it (bagd's
  live-discovery planner walks its prefix copy alone; the bare token is the one name
  where it would differ, and no producer creates a data service under it today). Extend
  `topic_cmd::INTERNAL_TOPIC_PREFIXES` (and mirror it in `cerulion_bagd`), never a
  call site.
- **The remote-query FAILURE note is engine-rendered.** A failed query prints ONE
  stderr line of the same shape as the empty notice,
  `remote: discovery unavailable (<error>; pass --no-network to skip it)`, from
  `topic_cmd::render_remote_discovery_unavailable` (exact oracle; a multi-line error
  folds onto the one line, control characters are neutralized). The binary prints the
  returned string verbatim, like every other `topic list` line.
- **Peer-cache write-back** goes through the `resolve_write_back` gate: only robots
  confirmed live write back; an announce-only row has no verified locator and is never
  cached (its old entries age toward the TTL).
- **Mirror fold**: a local service that is really a re-injected mirror of a remote
  robot's topic folds OUT of LOCAL and INTO REMOTE, attributed to its origin robot. The
  fold logic lives in `cerulion_core::transport::mirror_registry` (shared with the viz
  daemon); `topic_cmd` keeps only a thin adapter; do not re-implement the fold here.

### Explicit local scope

- `graph run` and `node run` OR `--local` with legacy `--network off`, then
  use the existing `resolve_run_network` gate. Local selection therefore cannot
  register/spawn a gateway or enable declared ingress/egress.
- The binary passes `TopicScope::Local` to the scoped echo/hz/info engine
  functions. The existing engine entry points delegate with `Automatic` for
  compatibility. The observer availability seam suppresses remote resolution
  and demand before any daemon connection. The local schema fallback also
  skips remote resolution, including when a local frame has an unknown type.
- `topic list` keeps one clap boolean: `--local` with visible alias
  `--no-network`. `remote_discovery_options` honors both the explicit boolean
  and the shared fail-closed environment parser before the discovery ladder,
  session or opt-in scan can run. Explicit locators do not override local scope.
- The account login gate is independent and remains first. Tests seed the
  logged-in-ever marker to isolate the runtime/topic network boundary.
- Local listing keeps SHM mirror provenance under REMOTE. Local observers
  refuse mirrors rather than take a daemon demand; they do not stop an existing
  daemon or remove another process's mirrors.
- `mirror_origin` marks all network re-injection bridges (`cerulion-netd`'s
  demand plane, the remote plane, and the per-run strict gateway's declared
  `ingress:` bridges via `register_run_ingress_topic`) before data exposure and
  retains the marker until after publisher teardown, independently of the
  best-effort robot provenance registry, so another serving plane on the machine
  cannot mistake an imported topic for a local producer. Declared run-gateway
  ingress also carries the companion `is_run_ingress` marker so `topic list`
  shows it under LOCAL and `echo`/`hz`/`info`/`list -t` attach a read-only
  subscriber in both automatic and `--local` scope without taking a
  `LocalObservationLease` or demanding a second writer from `cerulion-netd`.
  Listing
  folds a marked, unattributed source under REMOTE as `origin unavailable`;
  malformed reserved marker identities fail closed. Availability checks both
  before and after opening a subscriber. Explicit local observation acquires a
  marker listener lease before opening its subscriber and retains it until after
  that subscriber drops, so a remote injector cannot replace its local producer
  during the observation. Automatic local-direct behavior keeps its prior source
  selection. `ScopedSubscriber` owns the subscriber first and the local lease or
  remote demand guard last; error returns keep the same destruction order.
  Its local lease is boxed once during setup; delivery has no new allocation.
  Older unmarked injectors with failed
  attribution cannot be identified: upgrade/restart them. The low-level
  `NetworkManager::register_ingress` compatibility seam and raw local
  DDS/bag injectors remain unmarked; custom network writers use the marked APIs.
- Pins: `local_scope_flag_tests`, `local_scope_e2e_test`,
  `topic_list_scope_and_environment_precedence` and the explicit-local arms in
  the serial `topic_observer_iox2_test` binary.
- Release migration: the canonical README and downstream first-project lesson
  use released CLI 1.0.0 spellings until a release includes `--local`; update
  run/list/echo/hz commands together after that release. The source reference
  distinguishes the new spelling from the currently released binary.

### Observer verbs (`topic echo` / `info` / `hz`)

- `classify_observed_topic` routes each verb: a genuine local producer is read directly;
  a mirror or an absent topic goes through the network daemon's demand plane (one shared
  mirror per topic; the demand is released when the command exits).
- **Convergence wait**: schema/catalog resolution polls the daemon via the converged
  query verbs. Posture is PER SEAM: a seam that makes no absence claim must pass
  `ResolveWait::no_wait()`, or every LOCAL topic stalls the full first-contact ceiling.
  The wait loop must use the non-reconnecting `_once` client verbs (a reconnect re-runs
  connect-or-spawn and falsifies the wall). A Ctrl-C'd wait is an INTERRUPTION, never an
  absence claim: no-claim message, exit 0. All progress lines go to stderr through the
  single `write_convergence_line` seam.
- **SIGINT during a blocking transport wait** can surface as a transport `Err` before
  the ctrl-c handler flips the running flag. On such an `Err`: check the flag, retry
  bounded by attempt count (`MAX_CONSECUTIVE_WAIT_ERRORS`), never sleep-retry.
- **An event is not a message.** The observer loop paces itself when event wakes yield
  no deliverable frame (a notify flood must not spin a core), and every empty report
  names the frame source and counts "decodable" frames; the observers count only frames
  that survive decoding, so a bare "0 frames" claim would be wrong under a
  malformed-frame storm. The load-bearing test assertion is the pacing counter
  (`observer_pacing_engaged_count`), never a CPU percentage; CPU gates fail open on a
  loaded runner.
- **Echo renders through the message YAML codec** (`cerulion_core::dynamic::
  message_to_yaml_with`, arrays cut at `--truncate-length`), local walker first, then
  the remote-seeded one. Every line that is not the message is a `#` comment and each
  frame ends with `---`, so a frame block is valid YAML and an uncut message is valid
  input to anything that reads the codec. There are no per-type printers: one render
  path means one YAML form. The 2000-line cap (`ECHO_MAX_LINES`) is passed to the codec
  as `YamlEncodeOptions::max_lines`, so the encoder stops writing at the cap (a small
  frame that names a huge zero-default form costs 2000 lines of work, not the whole form)
  and ends the cut frame with a column-0 `!truncated` line that no YAML reader accepts.

---

## 4. Schema resolution

- `schema info` resolves workspace schemas (`schemas/*.yaml`, by schema ENTRY name first,
  then by file stem: `schema_cmd::workspace_lookup`, the ONE lookup the existence probe,
  the resolver's workspace arm and the validator's identity share, so an entry `Foo`
  declared in any file and a `Foo.yaml` whose entries are named otherwise are ONE
  collision, refused naming both sources, the decision below) AND built-in ROS 2 types (`pkg/Type` or
  `pkg::Type`) from the embedded registry `native_ros2_messages::BUILTIN_MSGS`. On a name
  collision the workspace wins, with a loud stderr shadow warning. `schema list` shows
  both, shadowed built-ins marked inline. The claim's own state space (entry declarers ×
  stem file × store twin × spelling) is the doc of `schema_cmd::WorkspaceLookup` and the
  table of `the_workspace_claim_state_space`. A
  spelling that names MORE THAN ONE definition is REFUSED by the lookup itself: a loud
  `Validation` error naming every source in one format, `'<spelling>' is ambiguous in this
  workspace — defined by: schemas/a.yaml (entry Foo), schemas/Foo.yaml (file stem; entries:
  Bar), schemas/nav/msg/Foo.msg (store).`, for all three shapes: an entry declared by
  several files, a file stem beside an entry of that name in another file, and a YAML
  definition the `.msg` store also spells: a bare entry or stem beside any
  `schemas/<pkg>/msg/<Name>.msg`, a nested `schemas/<pkg>/<Type>.yaml` beside
  `schemas/<pkg>/msg/<Type>.msg` for the qualified spelling (the twin, which the
  store-parity lane refuses with the same `defined by:` shape), and a bare name
  one nested sole-entry `schemas/<pkg>/<Name>.yaml` and the store, or a second nested file,
  also spell; refused by the probe, the resolver, `schema info` and the identity's own fast
  path BEFORE the store may answer "present"; an unreadable nested stem file beside another
  declarer is unchecked, naming the file. A nested file beside a TOP-LEVEL definition is NOT
  a twin: the bare spelling names the top-level one and the nested file is `<pkg>/<Name>`;
  the cfg-decided fixtures model exactly that pair as the two builds' schemas.
  `schema info`, the existence probe, the resolver and the validator's identity all render
  that one error, never "first wins" or "entry wins". The two verbs that EXECUTE a workspace
  graph apply the same lookup to
  every output's `schema:` before the graph is built: `graph run` (with the report, which
  then names it first, or without it under `--no-validate`; `node run` and a `ros2 attach`
  bridge graph run through it) and `graph profile`, which never runs the report
  (`graph_cmd::refuse_ambiguous_output_schemas`, one private fn, two call sites; a bare name
  the `.msg` store defines in two packages, and a schema file the lookup cannot read or
  parse, are refused the same way, the latter naming the file), so an ambiguous graph cannot
  run on a last-wins pick. Outside it, stated: the hidden `graph run-worker` verb is only ever
  GIVEN a plan a gated `graph run` mints, and `bag play --resim` runs the BAG's graph while
  still folding this workspace's schema-hash map last-wins (advisory), a residual. The resolver's qualified arm
  consults the lookup too, so `node create -o pkg/Foo` / `node modify` refuse a qualified
  twin exactly as the run does (and an unreadable `schemas/pkg/Foo.yaml` refuses them, naming
  the file). Precedence exists only where nothing is spelled:
  the `schema info` tree resolves a NESTED reference over built-ins → `.msg` store →
  TOP-LEVEL workspace YAML, last-wins per qualified name
  (`schema_cmd::resolution_schema_set`), so a store twin never overwrites a top-level
  workspace definition the verb selected (a nested `schemas/<pkg>/<Type>.yaml` is reachable
  by spelling, never by that fold, so a nested REFERENCE to a name it and the store both
  spell renders the store's; the served catalog (`schema_serve::build_schema_docs`, what a
  gateway answers and a bag records) keeps the STORE first, deliberately: it carries the
  `schema_hash → name` binding a runtime-registered `ros2 attach` route and `bag record` are
  named by, and the bridge encodes with the store's definitions, so for a nested twin the
  tree shows the workspace's definition while the desk decodes with the store's, a stated
  divergence). The identity's
  verdict (`graph_cmd::spelling_verdict`: `Same` / `Different` / `Refused(reason)`) carries
  the reason into the failing check, so both the producer and the consumer check name the
  sources; an unreadable claim is `Refused` as "could not be checked", never absent, and a
  refused spelling does not agree with itself; the equal-spelling fast path consults the
  claim before answering. The stem `schema info` reopens is built from real path
  components, so a `\` in a Unix filename is a filename character, not a separator.
- **One renderer for every source**: `schema_cmd::render_schema_entry` prints the same
  tree for built-in, workspace YAML, `.msg`-store, and network-resolved schemas: a
  header block, then a recursive field tree (non-primitive fields expand inline; arrays
  expand the element type once; repeats read "expanded above"; an unresolvable ref is
  flagged). `hash` and `wire fixed size` are top-level only (the message's wire
  identity); every field line keeps its `(fixed|variable)` class; `source:` is a
  one-line provenance. Network-served docs are parsed and seeded beside the built-in
  registry so nested built-in refs expand too; an unparseable root falls back to the
  verbatim served text.
- Remote resolution routes through the network daemon's shared query plane; a consumer
  opens its own transient session only when the daemon is not applicable (explicit
  locators, non-Unix) or unreachable: a loud degrade, never a silent fallback.
- `ros2 attach` type acquisition (workspace `.msg` store + built-in corpus first, then
  the wire-native type-description service, then the local ament harvest) is documented
  in `docs/schema_resolution.md`; materialized `.msg` files ride the same consent gate
  as the generated graph.

### Pinned schema-hash constants

`topic_cmd.rs` pins `STD_MSGS_STRING_SCHEMA_HASH` and `SENSOR_MSGS_IMAGE_SCHEMA_HASH`
(the TUI reuses them). `integration_test.rs` checks them twice: against the
hand-assembled hash streams of the vendored `.msg` definitions
(`pinned_hashes_are_the_hand_assembled_streams`) and against the generated constants
(`pinned_hashes_match_generated_constants`). After an INTENTIONAL hash-recipe change,
the new values come from the hand-assembled streams, never from the generated side.

---

## 5. Node metadata: source code is truth

Port and trigger metadata lives in `nodes/<type>/src/lib.rs`; there is no sidecar file.
`node_metadata::parse_node_metadata` derives it at runtime (walks the macro-form
struct's `#[input]`/`#[output]` field attributes; for raw-FFI nodes, reads the
`// CERULION:INFO_START` JSON marker block). `node info` and `node list` are direct
callers. Contracts:

- **Detection is fall-through, not hard-required**: `try_parse_raw_ffi_node` returns
  `Ok(None)` when EITHER marker is absent (macro parsing is tried next); a missing
  marker is NOT an error. The one hard ordering error is `INFO_END` appearing before
  `INFO_START`.
- New metadata extends `parse_node_metadata`; never add a parallel metadata file (a
  second source of truth is how metadata drift happens).
- **A port's schema NAME is derived from the `use` that brings its type in, and it is a
  schema name, not a Rust path.** `use native_ros2_messages::pkg::T;` → `pkg/T` (the
  codegen crate is stripped). An EXTERNAL message crate keeps its crate name as the
  package (`use unitree_go::T;` → `unitree_go/T`, what the `.msg` store and the graph
  YAML both spell). A path rooted at a module declared in the SAME scope as the `use`, or
  at `crate`/`self`/`super`, is crate-internal and yields the BARE leaf
  (`mod detections { include!(…) } use detections::DetectionArray;` → `DetectionArray`),
  because a workspace schema's canonical name IS its bare entry name
  (`schema_cmd::resolve_port_schema`'s `Workspace` arm returns it unchanged) and the
  codegen-into-a-module shape is the only way a `schemas/*.yaml` becomes a Rust type.
  Only the node struct's ancestor scope chain contributes (nearest scope wins; a sibling
  module's `use` never decides a port), and a leading `::` is always external. A port's
  type ident is resolved PER LEAF over that chain (`node_metadata::resolve_leaf`,
  whose doc is the state-space table and whose test is the same table, row for row,
  `the_use_walk_state_space`): the scope's own `use` items binding the leaf
  first (a cfg-exclusive pair carries every name; two plain imports, the later shadows),
  then what its DIRECT globs make visible: `use super::*` the parent's bindings, `use
  super::super::*` the grandparent's, `use crate::*` the root's; a narrow glob (`use
  super::helpers::*`) reaches no ancestor. A `use` path is resolved by its root (`::x`
  external; `crate`/`self`/`super`×k the corresponding scope; a module this scope
  declares, or one an ancestor declares and a direct glob makes visible, INLINE or
  OUT-OF-LINE (`mod schema_types;` is crate-internal, never the package
  `schema_types/…`); else the external crate), walks inline sub-modules, and resolves the
  leaf in the reached scope by the same rules (its full bindings on the chain, its `pub
  use` re-exports otherwise), so a local RE-EXPORT names its target before any
  qualification is stripped (`mod aliases { pub use native_ros2_messages::sensor_msgs::
  Image; } use aliases::Image;` → `sensor_msgs/Image`; a vendor crate's type keeps its
  package; a rename inside or at the node is keyed by the name the field sees; a
  cfg-gated re-export module keeps the crate spelling as its alternative) and a chain
  through sibling modules (`mod first { pub use …::Image; } mod aliases { pub use
  super::first::Image; }`) resolves to its target, with a per-(scope, leaf) cycle guard.
  A module with no `pub use` of the leaf is the codegen shape, bare. UNDECIDABLE (a
  glob re-export, a cyclic chain, or either behind a hop) is said loudly and propagated
  to whoever imports it: no schema recorded, never a bare guess, and never an older
  glob-visible binding of the same leaf; a port type no explicit `use` names while any
  glob is in scope is reported the same way. An ancestor's import is a cfg alternative of
  a nearer conditional one only when a direct glob makes it visible (without one the
  cfg-off configuration has no such name in scope: E0425). A
  `#[cfg]`-gated same-scope module is local unless its predicate is statically FALSE
  (`#[cfg(any())]` declares nothing, so the import is the crate); it is a GATE (the
  bare name reported, the crate spelling recorded as an alternative, and a warn said by
  the port that binds it) only when the predicate is undecidable (a feature, a target,
  a custom key; a `cfg_attr`-emitted `cfg` likewise; an always-present one is a plain
  local module). Measured: a same-scope `mod X` shadows an extern crate `X` for a bare
  `use X::T` while the cfg is on, and with it off the import reaches the crate instead:
  two configurations, two schema names, and a source parser cannot know the active set.
  For that shape, spell `use ::X::T;` (crate) or `use self::X::T;` (module) to make it
  unambiguous to rustc and the parser alike. A `cfg` on the `use` itself is decided the
  same way, and gives a port more names in four more shapes (each a shape whose OTHER
  configuration BUILDS and publishes the other name): an ancestor's module
  reached through a `#[cfg]`-gated glob (or a gated ancestor module reached through a glob:
  spell the module by path, `use super::X::T;`, or the crate, `use ::X::T;`), a
  `#[cfg]`-gated `use` of the MODULE a type's path starts with (`#[cfg] use vendor::foo;
  use foo::T;`: with every such import off the path starts at whatever is in scope without
  it, an ancestor's glob-reached module or the extern crate; spell the type by its crate
  under each cfg), cfg-exclusive imports of one leaf, or of the module a path
  starts with (two or more; every further one is a further name), and
  a conditional import shadowing an ancestor scope's plain one, the last two of which have
  no import spelling that ends the ambiguity (the parser's warning names the shape, and the
  node type). A `#[cfg]`-gated glob that is the ONLY path to a type is NOT one of them
  because with the cfg off the type is unbound (rustc's E0425, a configuration that does
  not build and so cannot be validated against), so the port carries ONE name, the
  configuration in which the glob exists, records NO alternative, and the parser says so for
  the port (`a #[cfg]-gated glob is the only path the parser sees to this port's type …`,
  with `node_type=` / `port=` / `glob=` / `schema=`); `graph validate` describes that
  configuration only and refuses any other label as a plain disagreement, never a
  pass-with-warning; the buildable configuration is never refused for the sake of one that
  cannot build (pinned by `an_only_path_gated_glob_port_carries_one_name_at_validation`).
  Until
  the ambiguity is gone the port carries EVERY name (`PortDef::schema_alternatives`,
  spelled by the external arm's rule, nested segments kept) and `graph validate` accepts
  any of them as a pass-with-warning on the producer and consumer checks, never a
  refusal. The names are ONE map entry per leaf ident, so a nearer UNCONDITIONAL import
  shadowing that leaf replaces them all; an ancestor scope's alternative never outlives
  the import it belonged to (a nearer conditional import keeps the ancestor's name as an
  alternative instead: that is the shadowing shape). The use-root rules are measured
  rustc behaviour (2018 uniform paths), and each rejected simplification (crate-root
  modules only, any `mod` anywhere in the file, one flat map across scopes, ignoring the
  leading colon, dropping a cfg-gated module from the local set) fails its own
  `node_metadata` unit arm; the cfg classification of input rustc rejects outright
  (`#[cfg(not())]`, a `cfg_attr` the parser cannot read) is this parser's fail-open
  convention (`Conditional`, the permissive tier), not a rustc fact.
- **`graph validate`'s schema-disagreement remedy names a value only when it resolves.**
  The node's declared name is judged ONCE (`graph_cmd::declared_resolvability`, over
  `schema_cmd::port_schema_exists` and the nested sole-entry rule) and both checks render
  that verdict: resolvable → the literal `schema:` edit, naming the port and the node id;
  a bare name that is a NESTED workspace file's sole entry → the QUALIFIED edit
  (`schema: <pkg>/<Type>`), never "absent" of a type declared there; unresolvable → the
  remedy points at the node side (declare the type under `schemas/`, or pick one from
  `cerulion schema list`), never at a value the sibling resolvability check would refuse
  on the next attempt; resolver error → the reason is printed verbatim and nothing is
  claimed about resolvability. The producer check renders through the pure
  `graph_cmd::schema_disagreement_detail`; the consumer match appends the same verdict
  (`declared_verdict_suffix`, nothing when the name resolves; the label already names
  both sides). Both are oracle-tested without a workspace, over identical inputs.
- `proc_macro2::Literal::to_string()` preserves exact source formatting (`100_000`,
  `100u64`, `0xff`) and `str::parse::<u64>()` rejects all of them; use the in-module
  `parse_int_literal` helper, or `syn::LitInt::base10_parse` when a `LitInt` is in hand.
- `node modify` source rewriting is AST-based: `syn::parse_file` → collect
  `(start, end, replacement)` edits from `Span::byte_range()` → apply LAST-to-FIRST.
  Never `str::replace` (it also matches doc comments and string literals). Item walks
  must recurse into `Item::Mod`; field splices must check for a trailing comma.

---

## 6. Shell completions: design rules

`completions.rs` (value sources) + `crates/cerulion_cli/src/completion.rs` (shell adapters).

- **One mechanism**: `clap_complete`'s dynamic `CompleteEnv`, wired as the FIRST
  statement of `main()` from the same `families::cli_command` factory the binary parses
  with (the `Commands` verbs plus every registered verb family, §14);
  the whole tree completes for free and cannot drift. No static script is ever
  generated (a frozen snapshot cannot complete a live name, and sourcing both would
  leave whichever loaded last in charge).
- **Hard rule: a TAB press never hangs, never spawns a process, never opens the
  network.** Every source runs through `run_bounded` under `COMPLETION_BUDGET`; a zero
  remaining budget refuses to START work (an exhausted budget cannot buy a later source
  a fresh ceiling). Abandoning the helper thread at the deadline is sound only because a
  completion process exits immediately after. The exclusions (process spawn, daemon
  client, zenoh, mDNS, the expensive list/parse helpers) are enforced by a
  comment-stripped structural source walk in `tests/completions_test.rs`; it names the
  forbidden tokens with reasons and carries an anti-tautology arm.
- **Value sources**: topics from the local shared-memory service directory; node types
  from a `nodes/*` scan; graph names via `graph_cmd::graph_list` (so the offered set IS
  what `graph_read` resolves, `.yaml` only); schemas from workspace YAML stems + the
  `.msg` store walk + `BUILTIN_MSGS`, first-wins so a workspace copy shadows a built-in;
  robots from `~/.cerulion/robots.toml` + the TTL-bounded peer cache.
- **Wire-safety filter**: candidate values arrive from remote-supplied records and are
  rejected on newline (forges a second candidate on zsh's wire), whitespace (breaks the
  word bash inserts unquoted), `*`/`?`/`[` (re-globbed by bash's unquoted `COMPREPLY`
  command substitution), and `:` (bash's default `COMP_WORDBREAKS` makes readline
  re-insert the prefix). The rejected set is the UNION over both shells: one candidate
  stream feeds both, so a value only one shell mangles is still unsafe. HELP text keeps
  its colons (help reaches only zsh, where the renderer handles them; values are
  inserted by both shells and get the stricter rule).
- **Path args**: clap auto-derives `ValueHint::AnyPath` for `PathBuf`-typed args; a
  `String`-typed path arg completes nothing until given an explicit `value_hint`. The
  free-form inventory walk in `crates/cerulion_cli/src/completion_wiring_tests.rs` enumerates
  every value-taking arg that completes nothing and fails on any unclassified newcomer;
  the fix for a path arg is a `value_hint`, never an inventory entry.
- **Create verbs complete nothing** (`node|graph|schema create`): the existing name set
  is exactly what a create verb rejects.
- The zsh install hint carries a `compinit` guard (the generated script ends in
  `compdef`, a function `compinit` defines, and a stock macOS zshrc never calls it);
  the hint text is byte-pinned by a test.
- The `Completions` subcommand is excluded from the identity gate: it runs from shell
  rc files and must never block shell startup on an auth prompt.
- Accepted costs (deliberate, do not "fix"): a mirrored topic carries no help text
  (better than an affirmatively wrong `local` label), and a remote robot's topics
  complete only while something holds a mirror (demands are process-scoped).

---

## 7. Signal handling: `cerulion_cli`

One `setup_ctrlc_handler` closure drives graceful shutdown for every long-running verb,
and SIGTERM/SIGHUP reach it alongside SIGINT via the ctrlc crate's `termination`
feature, an EXPLICIT `cerulion_cli` dependency. That Cargo line is the declared
contract, not the enforcement: the same feature also arrives through the `cfg(unix)`
`cerulion_bagd` dependency's feature unification, so reverting only the explicit line
stays green, including `signal_matrix_e2e_test.rs`, which is the END-TO-END behavioral
floor (each signal → graceful exit EXACTLY 0), NOT a Cargo-line guard. The matrix
regresses only if BOTH sources of the feature vanish; if they do, SIGTERM/SIGHUP
silently fall back to their default disposition (terminate with a signal, never a clean
exit 0) on every deployment. Treat the explicit feature line and the bagd link as two
legs of one contract: dropping either is safe only while the other stands, so a
dependency-trimming change touching either must re-check the pair.

---

## 8. Test map: `cerulion_cli_engine`

All paths under `crates/cerulion_cli_engine/tests/`. "Serial" means run that binary
individually with `-- --test-threads=1`; everything else is parallel-safe within its
own binary.

Unit tests in `src/remote_shell.rs` use literal argv and diagnostic oracles for
session planning, identity and path refusals, and network-disable precedence.
They perform no helper execution or network access.

| Test file | What it pins | Serial? | Prereq fixtures |
|---|---|---|---|
| `replay_engine_test.rs` | Replay engine e2e: every test crafts a bag from a reference run, replays with injected node factories, asserts against hand oracles (byte-identity via recorded-clock re-advance; violation taxonomy; the byte-mismatch line naming the field and both values, per writer and under a tolerance; the `--duration` bag-time bound; `--report` JSON; an rmw borrow-window gap-frame recording byte-diffs clean; a resim in a re-executed child whose environment holds a value that is not valid UTF-8 matches its recorded hash, and a two-pass resim beside such variables prints the node-environment line once). Checkpoint window heads: the reference recorder takes the steps a checkpoint is due at and reopens every stage after each through the production reopen, and can arm hand-chosen rims that the bag states and the replay adopts; `an_ungated_stage_at_its_rim_reads_the_same_log_across_a_mid_pass_window_head` and `a_lockstep_bag_reopens_each_ranks_stages_on_its_own_flag` are the replay reopen mirror's pins (each fails with the mirror off, the second also with a mirror that reopens every rank), and in `replay_engine.rs`'s lib tests `the_reopen_mirror_reaches_exactly_the_flagged_ranks_nodes` is its pure predicate's hand table, while `a_free_run_pass_hands_the_reopen_mirror_its_own_boundarys_flag_and_no_rank_map` and `a_lockstep_pass_hands_the_reopen_mirror_each_ranks_own_flag_and_the_rank_map` pin the flags each pass hands it (no engine fixture makes the free-run arm observable: the one shape it can move, a batch read that another read of its stage precedes in a reopened window, is pinned in `cerulion_core` only) | whole binary `#[serial]` (env mutation + empirically racy transport) | none |
| `replay_gates_test.rs` | Exit-4 pre-flight loudness (opaque-field tolerance refusal) | no | none |
| `replay_driver_stamp_cdylib_test.rs` | A crafted bag's `node_external` stamp reaches the engine through `run_replay`: a workspace build that runs a recorded driver as an ordinary node is refused with `DriverSetDrift` (exit 2) | one test (moves the working directory, mints the resim transport) | `test_node_macro_period_cdylib` |
| `integration_test.rs` | Engine integration incl. `pinned_hashes_are_the_hand_assembled_streams` and `pinned_hashes_match_generated_constants` (the pinned-hash seam) | no | none |
| `graph_profile_iox2_test.rs` | `graph profile` e2e: artifact writes on happy/cap-hit/Ctrl-C paths, auto-derived targets, starved-node isolation, load-degrade classifier | yes (global iceoryx2 namespace) | `test_node_macro_period_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `graph_params_e2e_test.rs` | `params:` e2e over the real binary: one type staged twice publishes per-instance values (hand oracles off the bag), the recorded graph carries the resolved values (defaults included), `bag play --resim all --verify` passes before and after the workspace file changes, each refusal class exits non-zero from `graph validate` and `graph run --no-validate` naming node and param, `node info` lists the params table | yes (default iceoryx2 namespace) | `test_node_macro_param_cdylib`, `test_node_macro_period_cdylib` |
| `partition_emit_test.rs` | Surgical `process_groups:` splice, block scanner, `process_group_order` removal, atomic write + `.bak`; `node stage` over a file byte-identical to the CLI's own `graph create` + `node stage` writes (default or `-n` prefix) takes no `.bak` and no warn, any byte the re-render does not reproduce keeps both | no | none |
| `graph_partition_test.rs` | `graph partition` verb: cost-mode selection, consent ladder, replace-scoped validation | no | none |
| `graph_run_preflight_test.rs` | `resolve_partition_intent` matrix, explicit save and ephemeral adoption, lenient-costs degrade, in-memory==written plan equality | no | none |
| `network_run_gate_test.rs` | `resolve_run_network` decision matrix + gateway-port parse; the kill-switch scope text (`KILL_SWITCH_SCOPE`) on the LOCAL-ONLY notices of a run and on the fail-closed warns of a run and a query (env-mutating; file-local mutex inside) | no | none |
| `completions_test.rs` | Completion value sources vs hand-written candidate lists; wire-safety filter; structural no-side-effect walk | no | none |
| `discovery_ladder_test.rs` | Hermetic injected-rung ladder pins | no | none |
| `topic_network_live_test.rs` | Live loopback remote-topic e2e (real zenoh sessions, no shared memory) | no | none |
| `mdns_live_test.rs` | Real-multicast mDNS loopback | `#[ignore]` (hardware only) | none |
| `topic_type_iox2_test.rs` | `topic type` error arms (silent topic, unnamed hash), the retry past a sample-less event, the typed listing's mirror recheck, its batches (more topics than one batch holds) and a topic that sends nothing, and `topic bw` on a publisher slower than one report a second (stamped apart from its send delay) and on two publishers whose clocks disagree, plus the wait every single send in the binary relies on: a send right after a publisher's connected-subscriber count turns nonzero reaches the reader it counted, in 3000 rounds with the reader on its own thread beside two busy threads (the topic-wide count loses frames there, and a run that outlasts its load fails), the count follows readers coming and going, and the wait ends at its deadline and on abort | yes (process-global transport singleton) | none |
| `topic_types_network_live_test.rs` | `topic list -t` / `find` remote typing from a loopback robot's catalog, and the `topic type` remote-walker ladder | no | none |
| `topic_observer_iox2_test.rs` | `topic echo`/`hz` observer loops: multiplicity oracle, timeout drain, rate-line math, notify-flood pacing counter; the unknown-schema echo and source-replacement cases wait on the writer's connected-subscriber count before their single send, while the `topic info`, echo, `hz` and flood cases still pause for a fixed time before they send | yes (process-global transport singleton) | none |
| `topic_pub_iox2_test.rs` | `topic pub` frames reach a live subscriber with the encoded body, consecutive sequences and the type's hash; a bad value opens no publisher | no (distinct topics per test) | none |
| `service_call_iox2_test.rs` | `service call` against `cerulion_core`'s `ServiceServer` (the server `rmw_cerulion` wraps) built from the same ros2_control `.srv` files: request decoded by the server, response JSON, two calls from one process, a late answer to a stopped call not taken by the next call on its client id, no-server timeout exit class | no (distinct services per test) | none |
| `viz_attach_convergence_test.rs` | Viz attach convergence against a scripted fake daemon (served-request count is the oracle; deadline arm asserts the error KIND, never a wall band) | no | none |
| `convergence_adoption_test.rs` | Structural walk: the observer seams adopt the converged query verbs | no | none |
| `bag_record_run_attach_test.rs` | `bag record --run` mid-run attach over a real lapped live trace ring | no | none |
| `ros2_cmd_test.rs` | The `cerulion ros2` pass-through plan builder: verbatim argv (never parsed or validated), exact env pairs (prepend order + separator), missing-rmw exit 69, the heap-hook preload matrix (`decide_preload` + composition: auto / off / none / explicit), ament-prefix staging (symlink, idempotence, stale refresh, installed layout), exec `NotFound` → 127; and the `--adopt-take` decision: both verbs REFUSE it (exit 69, before any file is inspected, on every host), the refusal is the LEADING flag only (a non-leading one still forwards verbatim), the direct-launch recipe it prints PREPENDS each path var to the sourced value (shell-quoted, with the expansion outside the quotes, asserted through a real `sh`) and is WITHHELD entirely for a path the loader cannot carry or that is not valid UTF-8, and the RETAINED gate keeps its own arms through a `test-seams`-gated seam | env-touching tests `#[serial]` | none |
| `ros2_migrate_test.rs` | `ros2 migrate` orchestration over an injected fixture engine + a synthetic colcon ws in a real temp git repo: dry-run byte-determinism, manifest lifecycle (decision-slot preservation; write consumes candidates), consent ladder, dirty refusal, `git apply -R` reversibility oracle, build-failure revert text, changed-file refusal | no | none |
| `ros2_resim_no_respawn_test.rs` | Structural walk (comment-stripped): no replay-path module references the ros2 spawner or builds a `ros2` command; a resim classifies-and-skips `ros2:` entries, never respawns them | no | none |
| `system_deps_manifest_test.rs` | Structural walk: every REAL `[package.metadata.cerulion.optional-system-deps]` block in the repo parses and is complete. A walk rather than a hand list on purpose: a hand list reproduces a failure this repo has already had, where a sweep missed the one node that mattered because nothing enumerated the set being swept; a node that adds a declaration is covered here by construction, with no test edit. A failure here means `cerulion node build <that node>` would refuse: a malformed declaration is a hard error by design. The decision core is oracle-tested in `cerulion_cli_engine::system_deps` against hand-written manifests | no | none |

`ros2_graph.rs` carries its own unit oracles (the `classify_child_exit` matrix, relative
launch/params resolution + missing-file refusal). Metric math + decodability
classification live as unit tests inside `tolerance_metrics.rs` /
`replay_field_registry.rs`. The byte-mismatch value diff (`replay_value_diff.rs`: what a
byte-mismatch line names, in which order, and how each value is spelled) carries its
hand-oracle unit tests in `replay_value_diff/tests.rs`.

## 9. Test map: `cerulion_cli`

| Test file | What it pins | Serial? | Prereq fixtures |
|---|---|---|---|
| `tests/replay_cli_test.rs` | Exit-code contract over the real binary (exit-6 mapping; the exit-3 execution arm via a panicking twin cdylib); a resim on its private namespace delivers nothing to a live input or an egress tap on the shared one (including external-input data-trigger isolation in both `--verify` and neutral modes) and opens no node on the shared namespace; two resims on two different slots write identical reports and `--record-out` bags carrying no slot data; and two resims in a row reuse the slot the first resim claimed, remove a leftover segment planted on it and leave one namespace's files (lockable resim slots are also swept by `ipc_cleanup::sweep_resim_slots` from `clean`, `doctor`, and exit hygiene) | yes | `test_node_macro_period_cdylib`, `test_node_macro_period_perturbed_cdylib`, `test_node_macro_period_panic_cdylib`, `test_node_nondeterministic_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `tests/replay_newer_recording_cli_test.rs` | `bag play --resim all --verify` over the real binary on a bag whose `recorder.json` stamps a `trace_format` one past the highest this build reads: exit 2 and one `Error:` line, written out by hand, that says a newer Cerulion recorded the bag, names its `cerulion_version` stamp (a release above this build's), both formats and this build's version, and says to upgrade, with no corrupt-bag or re-record text. The bag is refused before any node library loads, so the file also runs on macOS | no | none |
| `tests/node_fatal_e2e_test.rs` | A node returning `NodeError::Fatal` on a temp workspace, `--single-process`: exact delivered frames, ONE fatal log line, `graph run` exit 3 (record and plain arms), `bag play --resim all --verify` exit 0 on the recording; a recorded `Logic` error keeps the node firing (a second failure is logged), exit 0 and the same two frames | yes | `test_node_macro_period_cdylib`, `test_node_error_kind_cdylib` |
| `tests/node_fatal_mp_e2e_test.rs` | The same workspace on the multi-process default (Linux only, iceoryx2 2034 waiver on macOS): two workers, ONE fatal line, the worker's and the supervisor's `Error:` lines, exit 3, not degraded, no orphan; a `Logic` error keeps the node firing (a second failure is logged) and exits 0 | yes | `test_node_macro_period_cdylib`, `test_node_error_kind_cdylib` |
| `tests/verifier_budget_cli_e2e_test.rs` | `--verifier-record-budget` over the real binary: a free-run bag with 200016 reads verifies under the default, is refused at `--verifier-record-budget 200000`, and is admitted with `--duration 1.0`; the usage errors (`0`, no `--resim`) and `--help` | yes | `test_node_macro_period_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `tests/mp_record_e2e_test.rs` | Multi-process `--record` bag contracts (one bag, one rank per executor unit with its manifest, departure sentinel, ring sweep) | yes | `test_node_macro_period_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `tests/mp_auto_partition_e2e_test.rs` | Unix nonrecording and refusal arms; Linux recording and orphan cleanup (macOS runs none of this binary under the iceoryx2 2034 waiver). Ephemeral multi-process default over PTY and non-TTY stdin, real two-node output and clean worker shutdown; explicit persist, opt-out (one level loop, or one worker hosting every executor unit), refusal never mutates the file; a 3-worker run beside variables that are not valid UTF-8 prints each environment warning once | yes | `test_node_macro_period_cdylib`, `test_node_macro_data_trigger_cdylib`, `test_node_macro_trigger_block_cdylib` |
| `tests/mp_split_pair_e2e_test.rs` | The mid-level barrier's PLUMBING over the real binary: classify -> stamp -> serialise -> install, read off each worker's own build line. Pins the `CERULION_EXECUTION_MODE=lockstep` opt-out on purpose: a free-run deployment has no barrier to plumb, so the property under test only exists there. Deliberately NOT the ordering discriminator (that is deterministic only in-process); what it buys is that the extra generation neither desynchronises a real deployment nor loses frames, and that two live runs record byte-identical frames. | yes | `test_node_macro_period_cdylib`, `test_node_macro_period_input_cdylib` |
| `tests/mp_execution_mode_e2e_test.rs` | The execution-mode default over the real binary: a `process_groups:` run FREE-RUNS by default (`run.json` `gating: recorded_wall`, every executor unit `build_path=FreeRunTraced`, the units named by hand, no shared barrier), `CERULION_EXECUTION_MODE=lockstep` opts out (`gating: quantum`, both workers `build_path=Lockstep`, both leave the cohort), `--single-process` on a graph that is one unit is the untouched negative control (`process_groups: false`, no worker line, no barrier breadcrumb), and `--single-process` on a graph of several units free-runs them in one worker process, or runs the monolith under the opt-out. Positive `run.json` + per-unit witnesses first; breadcrumb absences second. | yes | same two |
| `tests/flashback_split_units_e2e_test.rs` | A free run whose `p0` process hosts two executor units (`relay` declares `isolate: true`) takes a Flashback checkpoint in every unit: the supervisor's `capture plane ARMED` line and no line saying a process takes no checkpoints, two `state arm attached without fork` lines (the two units of `p0`) and three state rings, and a `cerulion flashback` capture whose `anchor.per_rank` is exactly ranks 0, 1 and 2 with `nodes == complete == 1` and no `missing_ranks`. | yes | `test_node_macro_period_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `tests/mp_live_determinism_box_test.rs` | The live determinism oracle (Linux only, `#[ignore]`, iceoryx2 2034 waiver on macOS): the 3-node chain split into two ranks and into three ranks, each under `CERULION_EXECUTION_MODE=lockstep` and under the shipped free-run default (the variable REMOVED), `CER_DET_RUNS` live runs per arm (default 5) with busy-loop threads loading every CPU. Every run's merged worker trace is compared on `(node_id, step, global_level)` over `[0, k]` against an in-process monolith and a hand oracle, and prints one `DET_ORACLE mode= ranks= run= verdict= first_diff= k=` line, after the run proves its mode (one `build_path=` line per rank of the expected family) and, under lockstep, a per-rank drift of at most 2 steps; the arm prints a `DET_ORACLE_SUMMARY` line and asserts every run equal. Every harness failure panics with a `DET_HARNESS:` prefix, so a red arm made only of `DET_ORACLE` lines is a divergence, not a broken run. The free-run arms are expected to fail on a current build: free-run ranks do not agree on the step a cross-process input lands on. One pure arm pins the verdict function against hand vectors | yes | none (it scaffolds and builds its own node workspace) |
| `tests/network_gateway_e2e_test.rs` | Permissive gateway lifecycle: notice exactly once, child reaped on SIGINT/SIGTERM, graceful-forward discriminator (the gateway's own shutdown line, not just exit 0 + reap) | yes | same two |
| `tests/network_gateway_mp_e2e_test.rs` | Strict networked multi-process acceptance (worker → SHM → gateway → zenoh → external) | yes | same two |
| `tests/signal_matrix_e2e_test.rs` | SIGINT/SIGTERM/SIGHUP each exit EXACTLY 0 (`code()==None` would mean a default-disposition kill) + repeat-SIGINT idempotency, the behavioral floor for the §7 signal contract | yes | `test_node_macro_period_cdylib` |
| `tests/viz_interrupt_e2e_test.rs` | A SIGINT'd viz attach exits 0 with no absence-claim vocabulary; under `CERULION_NETWORK=off`, a `cerulion viz` that reuses a running daemon prints on stderr the note that the switch does not reach it | no | none |
| `tests/topic_list_dangling_shm_test.rs` | `topic list --no-network` on an isolated prefix (project-local `config/iceoryx2.toml`) whose global management `.shm_state` file names absent shared memory, or is empty: exit 1 within 10 s, no listing, no segment created, and stderr naming `UnableToGenerateUniqueNodeId` and `cerulion clean`; a clean prefix prints `No active local topics.` and exits 0. A 30 s watchdog kills a run that spins (macOS and FreeBSD only) | no | none |
| `tests/ros2_run_e2e_test.rs` | Both `cerulion ros2` verbs over the real binary with a fixture `ros2` first on PATH: exit-code INHERITANCE through `exec()` (42 → 42) on EACH verb, LEADING-hyphen verbatim forwarding (the raw-argv intercept pin), the heap-hook auto-inject + kill switch + explicit preload, the staged env + ament symlink, and the 69 / 127 / 2 contract; plus the `--adopt-take` refusal over the real binary (both verbs, exit 69, `ros2` never exec'd, the cause and the direct-launch recipe on stderr, with a flagless control that still execs; and that the refusal is decided BEFORE any staging, so it creates nothing) the pin that `cerulion ros2 --help` says the flag is REFUSED rather than that it arms the child; and bytes that are not valid UTF-8 reaching `ros2` as given, a forwarded argument and a `--record-deliveries` directory alike; no ROS 2 needed | no (per-child env only) | none |
| `tests/argv_not_utf8_cli_test.rs` | A command-line argument that is not valid UTF-8 over the real binary: in a text field and in the place of a verb (top level, under a verb, the `ros2` action) or a long or short flag name, exit 2 with one `Error:` line per such argument (its position and bytes) and the remedy line, every such argument named even when one is a path; in a path field, the verb runs on that path; a usage error about another argument beside such a path keeps clap's text, and `--help` beside it prints the verb's help, exit 0; never a panic | no | none |
| `tests/graph_launch_args_e2e_test.rs` | Launch arguments over the real binary: a graph with `args:` referenced in `prefix`, an output `topic`, an input `source` and `params:` runs once with defaults and once with `name:=value` overrides; the delivered topic names and the recorded frames match hand oracles from the two fixture bodies, `graph validate` lists the resolved param values, the recorded `graph.yaml` is the resolved graph (overrides applied, no `args:`, no reference) and `bag play --resim all --verify` passes for both bags; a `$$` escape in the file and a `$$` in an override value reach the node once and resim byte for byte from the recorded graph read as written; `--yes` under an override that moves a topic is refused and nothing is written (the graph file byte-identical, no backup); each load error (unknown override, undeclared reference, unterminated reference, wrong type from an override and from a default naming the argument behind the param, a word that is not `name:=value`) exits non-zero naming the argument, and a mistake in the file names its location | yes (default iceoryx2 namespace) | `test_node_macro_param_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `tests/graph_launch_args_mp_e2e_test.rs` | The other side of the `--yes` guard over a real multi-process run (Linux only, the iceoryx2 2034 waiver): with the declared partition saved by `graph partition --yes`, `graph run side:=right --auto-partition --yes` finds the file already carries the derived partition, reaches the supervisor GO, exits 0 on Ctrl-C with its workers reaped, and leaves the file byte-identical with no backup | yes (default iceoryx2 namespace) | `test_node_macro_param_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `tests/ros2_graph_e2e_test.rs` | `ros2:` graph entries over the real binary: spawn on `rmw_cerulion` with the declared argv, graceful SIGINT fan-out recorded by the child + no orphan, `--peer-loss fail` stops the run / `continue` runs degraded, missing rmw refuses before spawning, `validate` + `levels` accept the mixed graph, the multi-process default arm; the record→resim round trip (a mixed bag resims exit-0, the skip warn + report JSON name the entry, no respawn); plus an `#[ignore]`d real-`demo_nodes_cpp` machine arm with its recipe | yes | `test_node_macro_period_cdylib` |
| `tests/ros2_migrate_cli_test.rs` | `ros2 migrate` over the real binary with a stub engine script + stub `colcon` on the child PATH: the production `ClangToolEngine` spawn path, write/commit/patch + the exact colcon argv, failing-build exit 1 naming the revert commit, engine-absent exit 69, `--yes`-without-`--write` usage error | no (per-child env only) | none |
| `tests/verb_family_golden_test.rs` | The `schema` family byte for byte against its capture from before it moved onto the verb-family registry: root and family help, usage errors, a representative run of each verb, the `-v` log path, and completion (registration script and candidates) for all five shells. A diff is a user-visible change: fix the code, never re-capture | no | none |
| `src/families/mod.rs` (unit tests) | The verb-family registry with a test-only family: one registration puts it in help, completion and dispatch with its own log class; `route` applies the class, runs the gate only for a family that needs an identity and returns a refusal without running the family; duplicate names, a shadowed built-in name, alias or `help`, a taken family alias, an unknown listing anchor, every wrong `augment` and a rewritten root help are each refused; run via `cargo test -p cerulion_cli --bin cerulion` | no | none |
| `tests/network_switch_sweep_test.rs` | Every row of `src/network_switch/cases.rs` it can spawn (the `ros2` pass-throughs and the internal processes are not spawned, and their rows name why), over the real binary on a never-signed-in home, with the account service, the telemetry host and the relay at a listener that records each connection: a refused row on a pseudo-terminal exits with its own refusal, prints no sign-in text and connects to none of the three (and without the switch meets the gate); a gated row shows that the gate runs and that no usage event is sent, and does not run the verb; an ungated row runs; the listener sees only those three, not mDNS, DDS or zenoh traffic; the local forms of `topic pub`, `topic snapshot` and `service call` run on a signed-in home; each sign-in row (the gate's sign-in at a terminal, `login`, `logout`, `account devices list` and `revoke`) still reaches the account service under the switch and sends no usage event | yes (the iceoryx2 rows, `#[serial]`) | none |
| `src/network_switch/tests.rs` | The table names every verb of the command tree (hidden ones too) and every `--robot` form; each row's in-process decision under every spelling of `CERULION_NETWORK` (and the daemon switches for `viz --robot`); a refusal is given before the gate; telemetry's view of the switch, where `--local` counts on `graph run` and `node run` only and every other verb with `--local` is named; the sign-in rows are allowed under the switch; the CLI's run and query parse and `cerulion_telemetry::kill_switch` agree on every sample; the `--help` of each of the six switch flags says what the switch covers; run via `cargo test -p cerulion_cli --bin cerulion` | no | none |
| `src/main.rs` (`viz_reused_daemon_switch_note_tests`) | `cerulion viz` prints its note only when it reuses a running `cerulion-vizd` under the switch, and the note names telemetry and `cerulion telemetry off`; run via `cargo test -p cerulion_cli --bin cerulion viz_reused` | no | none |
| `src/not_utf8_args.rs` (unit tests) | The refusal for an argument that is not valid UTF-8 (one line per such argument by position, the value escaped as `{:?}` prints it, then the remedy) and which clap parse errors it replaces, built from the real command tree: a text field, a verb name (`help` included), a flag name, an argument past a verb's last one or a value given to a flag that takes none that is not valid UTF-8 get it; a flag name refused beside such a path names both; a text field beside a typed U+FFFD still gets it; another usage error and `--help` beside such a path, help text that holds U+FFFD (a test-only command), and a U+FFFD typed as valid UTF-8 (alone or beside such a path) keep clap's text; run via `cargo test -p cerulion_cli --bin cerulion not_utf8` | no | none |
| `tests/completions_cli_test.rs` | Zero-stderr completion protocol under a hostile env (trace-level logging, dead daemon socket); bare separator-delimited candidates only | no | none |
| `tests/packaged_harness_install_test.rs` | The harness a release package installs is the one `cerulion rcp` runs: an archive of this build's `cerulion` and a stand-in harness whose tree any user could write, installed by `tools/scripts/install.sh` under umask 000, leaves the tree and the install directory without group or other write, and `cerulion rcp bench --verify`, run through a link the way a PATH entry runs it (no `CERULION_HARNESS_DIR`, no checkout around the install), starts `harness/rcp.sh` from beside the canonicalized binary with `--home <config>/harness/<version> --packaged verify`; the control then opens the same install directory to every user and the CLI refuses it with `no Cerulion harness found`, the launcher never started. Unix only; skipped on a host with no release target | no | none |
| `src/completion_wiring_tests.rs` | Wired-completer inventory (set equality + spelled-out create-verb guard), free-form inventory walk, `.mcap` path filter; run via `cargo test -p cerulion_cli --bin cerulion` | file-local mutex | none |
| `src/clean_diagnostic_tests.rs` | `cerulion clean`'s wiring as a source walk (the real thing deletes from the developer's `/tmp`): the state-file diagnostic is called, sweep-before-diagnostic order, the convergence gate as a whole expression, the refusal listing between breakdown and unclassified arm, the single dead-node sweep with the verb's mode threaded into it and that sweep's convergence handed to the gate, the report-only fork placed after the registry block and returning before the summary, plus hand-oracle pins of the three pure renderers and a call-count seam over `sweep_one_node` proving a report never calls the removal. Run via `cargo test -p cerulion_cli --bin cerulion` | no | none |

**Execution mode in these spawns (hermetic in three directions).** A `graph
run` that reaches the SUPERVISOR route (a `process_groups:` graph, or any
unpartitioned graph the non-TTY floor derives a partition for) FREE-RUNS by
default, and `CERULION_EXECUTION_MODE=lockstep` opts out, so no e2e spawn may
INHERIT the variable from the developer's shell: one exported value would move
a whole binary onto the other contract without a single assertion changing. The
rule is `mp_support::SpawnExecutionMode` (pin `lockstep`, spell out `free_run`,
or REMOVE the variable). `mp_execution_mode` drives all three directions, and
`mp_record`, `plain_run_resim` and `credit_death` carry per-arm pins.
`mp_split_pair` and `mp_supervisor_box_test` pin the `lockstep` OPT-OUT,
because their whole property is the barrier and a free-run deployment has none.
`mp_live_determinism_box_test` drives BOTH directions on purpose: each of its
shapes runs once with `lockstep` pinned and once with the variable REMOVED, because
its property, run to run agreement with the monolith, is asked of both contracts.
Every other binary whose spawn can reach the supervisor REMOVES the variable,
so that it exercises the shipped default: `mp_auto_partition`,
`mp_default_ns`, `mp_consumer_first_spawn`, `network_gateway_mp`,
`graph_run_validate_gate` (its no-`--single-process` recovery arms),
`wedge_alarm`, and `ros2_graph` (its multi-process default arm, through the
sandbox helper). `flashback_resim` removes it on a `--single-process` run,
where the variable is inert and removing it only keeps the inert-request warn
out of a log the test reads.

## 10. `cerulion clean`: dead-node sweep and state-file gate

`cerulion clean` walks iceoryx2's node registry ONCE with its trace lines
captured (`ipc_cleanup::sweep_dead_nodes`), attributes every
refusal to its node with the sub-causes iceoryx2 logged, and reclaims
`.shm_state` name mappings only when the sweep left the registry CONVERGED: a
still-registered dead node needs its mappings, and one removed underneath it
can never be reaped again.

A publisher destroyed while one of its loaned samples had been leaked used to
strand its node directory: the port was deregistered, its `.port_tag` under
`<root>/nodes/<id>/` outlived it, and the sweep failed the final `rmdir` on
every sweep, forever. iceoryx2 removes that tag with the rest of a dead port's
stale resources, so the shape no longer arises and the verb reports the sweep
rather than healing it.

### `--report-only` reads the mode before the walk

`SweepMode` (`ipc_cleanup`) governs the dead-node half and the state-file half
both. `sweep_dead_nodes` walks the registry once and reaches every dead node
through `sweep_one_node`, which is the ONE classification: `SweepMode::Remove`
is that classification followed by `DeadNodeView::blocking_remove_stale_resources`,
and `SweepMode::ReportOnly` is the same classification with the removal never
called, so a report names exactly the nodes a bare run removes. The per-node
bookkeeping lines iceoryx2's own loop emitted are re-emitted through
`cerulion_core::iceoryx_logger::emit_iceoryx_log` in the same order, so
`classify_cleanup_failures` reads the shapes it always read.

A report renders `CleanupReport::dead_nodes` as the would-sweep listing, by
the entry name each node carries under the registry directory, capped at
`NODES_SHOWN` with the fold the refusal listing uses, and closes the whole verb
with one line saying nothing was removed. The listing is the set the sweep
ACTS ON, which is not the set it gets off disk: `InsufficientPermissions` and
`VersionMismatch` are raised from inside the removal, so which nodes refuse is
knowable only by attempting, and `REMOVAL_CAN_STILL_BE_REFUSED` states that
under the list rather than letting the heading promise a deletion. The counters stay at zero because
nothing was attempted, not because nothing was refused, which is why the
listing replaces the summary line rather than sitting beside it.

WHERE THE TESTS LIVE, and why they are split. A bare `cerulion clean` reclaims
`/tmp/*.shm_state` MACHINE WIDE: `shm_state::SHM_STATE_DIRECTORY` is a
compile-time constant mirroring `iceoryx2_pal_configuration::TEMP_DIRECTORY`,
iceoryx2 honours no `TMPDIR`, and no environment variable moves it, so the
reclaim unlinks every state file whose creator is provably gone whoever owns
it. No test may run the verb bare. The CLI arms
(`crates/cerulion_cli/tests/trace_inspect_and_clean_cli_test.rs`) therefore pass
`--report-only` only and prove what needs the real binary: the lines a user
reads, and the registry byte for byte beneath them. The destructive direction
is proven where it CAN be confined, over the isolated root in
`crates/cerulion_cli_engine/tests/sweep_dead_nodes_test.rs`: `sweep_dead_nodes_with_config` takes the
registry config explicitly and never reaches the state-file pass, so
`SweepMode::Remove` there touches exactly one root and nothing else.

## 11. Workspace dependencies and compiler compatibility

`workspace create` writes root `[workspace.dependencies]` by the BINARY's location,
never the current directory. The source checkout finder in `workspace.rs` first walks up
from the CLI executable; if that finds no checkout, it checks the checkout recorded at
build time (`CARGO_MANIFEST_DIR`); if neither is usable, it writes exact registry pins.
Checkout dependencies use absolute `path` entries. The result is exposed as
`CerulionWorkspace::dependency_source`; nodes inherit `{ workspace = true }`,
and user overrides are rewritten on recreation.

New workspaces write no `rust-toolchain` or `rust-toolchain.toml` and leave an
existing one as it is; any compiler at or above the MSRV builds loadable nodes.

`rust_setup::check_rust` runs before `node build` (for a node that exists) and
after `workspace create`/`init`. The decision is the pure `rust_readiness` over
what the probe found (`cargo` on `PATH`, then the `RUSTC`, `CARGO_BUILD_RUSTC` or
`rustc` release run in the workspace with `RUSTUP_AUTO_INSTALL=0`, the toolchain
file that selects it, and rustup's `default` exit status when no release reads),
whether rustup is there, and
whether stdin and stderr are both terminals; only that last case asks.
`check_rust` reads that itself and never fails the verb: a terminal error is
logged and taken as a no. Install routes, after a yes only: `cerulion-install-rust`,
else the existing rustup (stable added, default set only when unset), else the
official installer with the release installer's arguments, which installs
rustup alone with its stdout held (`run_bootstrap` shows it, through the pure
`bootstrap_stdout_shown`, only when the installer fails) and is followed, in
`bootstrap_then_add_stable`, by the existing-rustup step on the rustup it
installed in Cargo's home. A route that installs
into a Cargo home off `PATH` hands that directory to
`node_build_with_cargo_dir`, which runs its `cargo` with the directory first on
`PATH`. A declined or non-terminal check prints the command and returns, so
`node build` reaches its existing error and exit code.

`node build` uses Cargo compiler selection through toolchain files and compiler
overrides. Cargo enforces the workspace MSRV. Native loading checks the frozen
boundary major, complete layout identity and capabilities; compiler provenance
is diagnostic metadata and never a load refusal.

### Bundled starters

`workspace create NAME --starter obstacle_avoidance` calls `starter.rs`.
Its source payload lives under the engine's `src/starters/` so registry packages
carry every embedded file. Node manifests use a `.txt` suffix in the payload to
avoid nested-package exclusions; installed files retain their Cargo names.
The source-sync test compares every node and graph file with the canonical
example. `starter.toml` records the CLI version and full compiler requirements;
normal workspace dependency/toolchain selection still applies.

Stage a payload with ordinary umask-governed permissions inside a private
sibling container, then publish the complete payload with
rustix `RenameFlags::NOREPLACE`: Linux `renameat2` or macOS `renameatx_np`.
Never replace an empty directory or dangling symlink. Construct the cleanup
guard only after the container mkdir succeeds. The container stays owned until
cleanup; publishing its child never frees or transfers the container name.
Population or publication errors clean up only this call's staging tree and
leave no partial destination. A kill during population (SIGKILL, or a Ctrl+C
before any handler runs) skips the guard and leaves the hidden, private (mode
0700) `.cerulion-starter-<32 hex>.tmp` container beside the destination,
holding only that run's half-written payload; the CLI never removes a
container it did not create in the same run, so the user removes it by hand
(`cerulion clean` does not touch it). A filesystem
that refuses the no-replace rename (`EINVAL`, `ENOTSUP`, `EOPNOTSUPP`: some
network, FUSE and overlay filesystems on Linux; SMB and FAT volumes on macOS)
turns into a `Validation` refusal that names the parent and suggests a local
filesystem; every other publication error propagates as `Io`. Other platforms
refuse atomic publication.
Ordinary `workspace create` reserves its final directory with an atomic mkdir
before scaffolding, so whichever creation mode acquires the destination first
wins without a competing creator writing into it. Only parent directories use
recursive mkdir, retaining nested-name and missing-parent support.
`workspace init` captures whether its folder exists before checking its manifest;
an initially absent folder uses the same reservation, while existing-folder
initialization remains supported.
The engine tests pin collisions, racing destinations, staging ownership,
source determinism, both error paths and the publication error mapping;
`starter_cli_test` pins the command,
unknown-value refusal, umask parity and manual creation through the real binary.
The bundled controller test drives complete scan loans through an isolated
transport and asserts published stop/cruise velocities, including empty and NaN
scans; CI runs both canonical node crates serially.

## 12. The login gate

Only commands that call the Cerulion account service or authenticate to remote
robots enter the login gate. `command_needs_identity` in
`crates/cerulion_cli/src/main.rs` is an exhaustive match over `Commands`,
`GraphAction`, and `TopicAction` (no wildcard arm, so every new verb requires a
compile-time decision), and each verb family and nested verb declares
`needs_identity(&ArgMatches) -> bool`. The gated set is:

- `account *` (`account devices list`, `account devices revoke`)
- `connect`
- `rcp <robot>` (`!matches.get_flag("sim")`; `rcp --sim` and `rcp bench` are local)
- `viz --robot` (local `viz` is ungated)
- `graph live` and `graph fires`
- `topic echo`, `topic hz`, `topic info`, `topic pub`, and `topic snapshot` with `--robot`
- `service call --robot`

Every other verb (`workspace`, `node`, local `graph` verbs including `validate`
and `run`, local `topic` / `service`, `schema`, `bag`, `trace`, `flashback`,
`tui`, local `viz`, `rcp --sim`, `rcp bench`, `ros2`, `doctor`, `clean`,
`completions`, `telemetry`, `login`, `logout`, and internal subprocess verbs)
returns `false` and runs offline with no sign-in.

`ensure_login_gate` in `crates/cerulion_cli_engine/src/login_cmd.rs` reads local
state only: a machine that signed in once (or a validated claimed/paired robot)
proceeds with zero network, offline and on an expired session. On a machine that
never signed in, a gated command runs the device-code flow inline when stderr
and stdin are both terminals, and otherwise refuses at once with exit 7 naming
the resolved Cerulion account service (`CERULION_ACCOUNT_SERVICE`, default
`https://app.cerulion.com`, with URL userinfo, query parameters, and fragments
stripped by `redact_service_url`). A signed-out store (`cerulion logout` or Studio's
"Sign out": `logged_in_ever` kept, no tokens) loads as `LoadedAuth::SignedOut`
and receives its own refusal naming the redacted Cerulion account service. In
`cerulion doctor`, `account.login` reports `Status::Info` when never signed in
or signed out (so offline hosts exit 0) and `Status::Fail` only for a corrupt
file or missing config directory.

For network serving and declared ingress during `graph run` / `node run`,
`apply_serving_authority_with` in `crates/cerulion_cli_engine/src/graph_cmd.rs`
splits `RunNetwork::Strict` from `RunNetwork::Permissive`: an explicit
`network: egress:` block still refuses without `require_serving_authority()`;
an explicit `network: ingress:` block under `LanAccess::Open` (`CERULION_LAN_ACCESS=open`) also requires
`require_serving_authority()` before startup (so the gateway child does not exit
leaving declared inputs absent), and under `LanAccess::Paired` checks saved
explicit robot pairings (`robots.toml` plus the machine key) first and otherwise
runs `ensure_login_gate` (interactive sign-in at a terminal, or
`CliError::AuthRequired` / exit 7 non-interactively); while a permissive-default
(blockless) run without a prior login or robot pairing degrades to
`RunNetwork::Off` with one loud `tracing::warn!` naming the graph and
`cerulion login`, never opening a network listener without a sign-in. Explicit
`ros2 attach` (non-dry-run), `graph run-gateway`, and `cerulion-netd` listening
still enforce `require_serving_authority()`.

The network kill switch answers BEFORE the gate. A verb that would reach a robot
or a daemon over the network refuses while `CERULION_NETWORK` (or its own
`--network off`) is engaged, and that refusal comes first because the gate, on a
machine that never signed in, starts a sign-in against the account service.
`network_switch::refuse_or_gate` in `crates/cerulion_cli/src/network_switch.rs` is
the one function the gate is called from: `families::route` hands it the family's
or nested verb's `network_refusal` and `dispatch` hands it
`command_network_refusal`, an exhaustive match over `Commands`. Each refusal is built
from the engine function the verb's own path refuses with, so its text and exit code
are the ones a signed-in machine gets: `--robot` on `topic pub`, `topic snapshot`,
`topic echo`, `topic hz`, `topic info`, and `service call`, and `rcp` (exit 2),
and `viz --robot`, `graph live`, and `graph fires` (exit 1). `rcp --sim` and
`rcp bench` (`families/nested/rcp_bench.rs`) are neither refused by the switch
nor gated by login; both run the harness launcher through
`connect_cmd::spawn_child_and_wait`. The hidden `pair` stub never reaches this
check: `dispatch` answers it beside the removed `ros` family, above the switch
and the gate, with `PAIR_UNAVAILABLE_MSG` and exit 2; its table row is
`Expect::Runs`. `connect` prints a `warning:` line of its own and exits 0 on the
exact value `off`, without resolving the robot or spawning the helper. `viz --robot`
with no TOPIC is answered with its usage refusal above the switch and gate
(`viz_refusal`, beside the Android refusal).

A verb the switch does not refuse returns `None`: account verbs still meet the
login gate (and at a terminal on a fresh home start the sign-in against the
account service, which the switch does not cover), while local verbs run without
signing in. The table pins this: `Expect::SignIn` rows hold the gate's sign-in
(`account devices list` on `Home::Fresh` with `terminal: true`), `login`,
`logout` and `account` as allowed, and the sweep checks that each one still
reaches the account service. The LOCAL-ONLY notices of a run and the fail-closed
warns of a run or a query end with `graph_cmd::KILL_SWITCH_SCOPE`; the refusals,
`connect`'s warning and the replay-class notice do not.
`telemetry::CommandRun::start` sends nothing while `network_switch::engaged`:
`CERULION_NETWORK`, or the invocation's own `--network` value, under the run and
query parse, or `--local` on `graph run` and `node run`.

The gate is on in every build, released or built from source. One escape exists
for this repository's own runs: `CERULION_LOGIN_GATE` set to exactly `off`. The
match is byte for byte, so `0`, `false` and `OFF` leave the gate on. It is set
in `.cargo/config.toml` and in workflow/harness `env:` blocks for jobs that run
the binary outside cargo. No user documentation names it.

A test whose subject is the gate removes the variable on the command it spawns
and points `CERULION_ACCOUNT_SERVICE` at a closed loopback port, so it meets the
gate the way a user's machine does and reaches no network:
`crates/cerulion_cli/tests/login_gate_e2e_test.rs` and
`crates/cerulion_cli/tests/offline_graph_run_e2e_test.rs` pin the contract over
the real binary (local/offline verbs including `graph validate`, permissive
`graph run`, `topic`, `bag`, `schema`, `rcp --sim`/`bench` succeed without sign-in;
account and `--robot` verbs exit 7 naming the account service).
`src/network_switch/cases.rs` holds one invocation per verb and per `--robot`
form, `network_switch::tests` asserts exhaustiveness, switch decisions, and the
exact `needs_identity` partition (`Expect::Refused`/`Expect::Gated` require
identity; `Expect::Runs`/`Expect::LocalNoGate` do not), and
`tests/network_switch_sweep_test.rs` runs every spawnable row over the real
binary with the account service, telemetry host, and relay pointed at a loopback
recorder. A test that needs an identity provisions it with
`cerulion_cli_engine::auth::seed_logged_in_at` or `tools/ci/seed_test_login.sh <dir>`.

## 13. Python node scaffolding

`node create --lang python` (alias `node new`) emits an embedded-CPython `cdylib`
and a `node.py` declaration. Python nodes never receive invented ports, reject
`--raw-ffi`, validate port names as Python identifiers, support all five trigger
policies (`period_ms`, `data_trigger`, `sync_window_ms`, `unbounded_sync`, and
`external`), and resolve the Cerulion checkout via `CERULION_SOURCE_ROOT` when
set (validating that the directory contains both `crates/cerulion_core/Cargo.toml`
with `name = "cerulion_core"` and `crates/cerulion_py/crates/cerulion_pynode/Cargo.toml`
with `name = "cerulion_pynode"`)
before falling back to walking up from the CLI binary. `node modify` edits
`node.py` atomically via `py_modify` (`py_modify.py` invoked under `-I -S -B`),
preserving comments, encoding, BOM, line endings, and custom code, and leaves
`node.py` untouched when a combined edit fails or produces a no-op. `node build`
resolves Python via `CERULION_PYTHON`, `<workspace>/.venv/bin/python`, then
`python3`, runs the static AST determinism check (`py_lint`, invoking `py_lint.py`
under `-I -S -B` across `node.py` and local sibling modules before importing user
code), imports `node.py`, regenerates the baked INFO block (and `HOST_SPEC` when
declared), and writes workspace message stubs before Cargo runs. Schema names do
not enter `INFO_BYTES` (the runtime parser binds only hashes and sizes): they
ride a `// CERULION:PORT_SCHEMAS {...}` line inside the INFO markers, which
`node_metadata::parse_node_metadata` reads and checks against the declared ports.

## 14. Verb families: adding a top-level verb

A new top-level verb (`cerulion <family> ...`) is a verb family in
`crates/cerulion_cli/src/families/`, not a new `Commands` variant. `schema` is the
worked example (`families/schema.rs`); the families still in `Commands` move over one
at a time, each against a byte capture like `tests/verb_family_golden_test.rs`.

1. Add `families/<family>.rs` with the clap definition as a one-variant
   `#[derive(Subcommand)]` enum (the variant's doc comment is the verb's help line),
   its action enum, and a unit struct implementing `VerbFamily`:
   - `name`: the verb as typed.
   - `listed_after`: the verb it is listed behind in help and completion, or `None`
     for after every built-in verb. Families behind one verb keep their registration
     order, and each sits behind the families already listed after an earlier one.
   - `command`: `derived_verb::<YourCmd>()`, the family's one verb. The family never
     sees the root command, so it cannot change a built-in verb, a root argument or the
     root's help text.
   - `log_class`: `OneShot` or `QuietRuntime` (quiet `warn` default) or `LongRunning` (`info`), per verb.
   - `network_refusal`: the refusal of an invocation that would reach a robot or a
     daemon over the network while the kill switch in the `SwitchEnv` is engaged, built
     from the engine's own refusal so the text and exit code match; `None` for a verb
     the switch does not refuse. Routed before the login gate (section 12). It
     has no default, so a new family decides it; add the family's verbs to
     `src/network_switch/cases.rs`, which `network_switch::tests` holds against the
     command tree.
   - `needs_identity`: `true` only when the verb calls the Cerulion account service or
     authenticates to a remote robot; `false` for local/offline verbs (section 12).
   - `run`: parse the action with `FromArgMatches`, run it, return the exit code;
     `exit_code_of` gives the generic `Error: ...` mapping: exit 3 for a run that
     stopped a node on a fatal error, exit 1 for every other error.
2. Register it: `mod <family>;` and one entry in `FAMILIES` in `families/mod.rs`.
3. Give every value-taking arg a completer, a `value_hint` or a free-form inventory
   entry: `src/completion_wiring_tests.rs` walks the full command, families included.
4. Engine logic stays in `cerulion_cli_engine`; the family module is parsing, dispatch
   and output only, like the rest of this crate.

`main` routes a registered family through `families::route` before the `Commands`
parse: logging with the family's class, the iceoryx2 bridge, the kill-switch refusal
when `network_refusal` gives one, the login gate when `needs_identity`, then `run`. No edit to `Commands`, `log_verb_class`, `main`'s
dispatch or the completion code is needed. `families::build` refuses, at command build
time, two families with one name, a family whose name or alias already selects a verb
(a built-in name or alias, clap's `help`, an earlier family), an unknown
`listed_after` verb, and a `command` named for anything but the family (another verb,
or a derived enum with no variant or with several). `the_registered_families_build`
runs the production registry through it. The public-surface doc check reads the verbs
of the families `FAMILIES` names, so a family file with no entry is not a verb there
either.

### Nested verbs: adding a verb under an existing verb

A new `cerulion <parent> <verb>` under a verb that already exists (a `Commands` verb
or a family) is a nested-verb set in `crates/cerulion_cli/src/families/nested/`, not a
new variant of the parent's action enum. `topic_introspect.rs` (`topic type`, `find`,
`bw`) is the worked example.

1. Add `families/nested/<set>.rs` with `const PARENT: &str = "<parent>";`, the verbs as
   ONE `#[derive(Subcommand)]` enum, and a unit struct implementing `NestedVerbs`:
   `parent`, `commands` (`nested::derived_verbs::<YourVerbs>()`), `log_class`,
   `network_refusal`, `needs_identity` and `run`. Each method that takes matches gets the PARENT's
   sub-matches, so `YourVerbs::from_arg_matches` parses them.
2. Register it: `mod <set>;` and one entry in `NESTED` in `families/nested/mod.rs`.
3. Give every value-taking arg a completer, a hint or a free-form inventory entry, as
   for a family.

`families::route` tries the nested sets first, then the families, with the same
logging, bridge, kill-switch and login-gate order. A set hands over its verbs and never sees the
parent, so it cannot change a built-in verb or the parent's help. `nested::attach`
refuses, when the command is built, a parent that is not a verb, a verb with no name
and a verb name the parent already selects (a built-in name or alias, `help`, an
earlier set's verb). `the_registered_nested_verbs_attach` runs the production registry
through it. The public-surface doc check reads the verbs of the sets `NESTED` names and
files them under the verb their `PARENT` names. A flag on a built-in verb (such as
`topic list -t`) is still a field of that verb.
