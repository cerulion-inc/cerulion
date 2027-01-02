# Multi-Process Graph Deployment: `process_groups`, the Supervisor, and Peer Loss

A "how it works and why" reference. A graph that declares
`process_groups:` in its YAML runs as N OS **processes** (one per group)
instead of one. By DEFAULT those processes **free-run**: no shared barrier,
no handed gating quantum, each rank on its own wall-following clock, and each
rank's own boundary stream is what a recording carries and what
`cerulion bag play --resim` re-executes (RANK BY RANK).
`CERULION_EXECUTION_MODE=lockstep` opts a run out into **barrier lockstep**,
and only there does the deployment hold the SAME deterministic execution
contract as the single-process monolith (a `--single-process` run of a graph
that is one executor unit): the merged cross-process fire trace is
byte-identical to a replay of the monolith, and to a live `--single-process`
run, when timing did not perturb either one (the determinism firewall: the
barrier changes only when a process advances, never what fires). A live `--single-process` run
follows the wall clock, so timing can change its own trace from run to run, and
a replay re-executes the boundary times its recording saved, so it keeps that
difference.
Most of this page describes that lockstep machinery, because the barrier is
the mechanism the split has to explain; each section that does is marked at
its head, and the free-run default is described under
[Recording a multi-process run](#recording-a-multi-process-run---record) and
[Replaying a multi-process recording](#replaying-a-multi-process-recording).
Multi-process buys you **fault isolation** (a crashed group takes down only
its own nodes) and OS-level resource separation, not latency: intra-process
fusion remains the fastest path.

> **Deprecated:** the `CERULION_EXECUTION_MODE=lockstep` opt-out, and the
> `CERULION_BARRIER_SPIN_US` and `CERULION_BARRIER_OS_SYNC` variables that tune
> its barrier, are outside Semantic Versioning and may change or be removed in a
> 2.x minor release. A multi-process run already free-runs by default. To order
> a split edge between two nodes on the same level, mark the edge
> `#[input(trigger)]` on a data-triggered consumer (the macro refuses it beside
> `period_ms`), or co-locate both nodes in one `process_groups:` group that runs
> as one executor unit (`cerulion graph plan` shows the units; a
> `graphs/<NAME>.costs.yaml` profile or an `isolate: true` node can split a
> group, and a plain `#[input]` between two units is not ordered); to keep every
> node in one process, run `cerulion graph run --single-process`.
> Replaying a bag stamped `coordination: lockstep` is not deprecated. See
> [Multi-process execution](user-api.md#multi-process-execution).

Related: `docs/multi_publisher_topics.md` (single-writer topics across
groups), the cross-process barrier + deterministic-live clock,
recording/replay,
[`docs/bag.md`](bag.md) (the `coordination` / `trace_format` stamps a bag
declares), [`docs/read_log_forensics.md`](read_log_forensics.md) (reading a
recording's per-edge read log offline).

## TL;DR

- Declare `process_groups:` in the graph YAML, a partition of the graph's
  node ids into named groups. `cerulion graph run <name>` then becomes the
  **supervisor**: it plans the deployment, spawns one worker process per
  group, and joins them under a loud lifecycle contract.
- Workers **free-run by DEFAULT**: no shared barrier, no handed quantum, each
  rank on its own wall-following clock, per-rank boundary streams sharing only
  the GO epoch. A recording of such a run stamps `coordination: free_run` and
  is re-executed rank by rank; what a free-run run does NOT give you is the
  cross-rank equality the barrier buys, so the merged cross-process trace is
  not the monolith's.
- **Under the deprecated `CERULION_EXECUTION_MODE=lockstep` opt-out**
  workers run in lockstep: a shared-memory barrier gates every DAG-level
  boundary, and every worker advances the same deterministic-live logical
  clock quantum, so the merged cross-process fire TRACE is
  replay-deterministic, and so is the DATA on every edge the DAG orders. The
  one edge the DAG does NOT order, a same-level non-trigger cross-group pair,
  is ordered by an extra **mid-level** rendezvous on exactly the levels that
  carry one, **except where the consumer is `block`-involved**: the
  fused block group snapshots after that rendezvous, so those pairs are still
  OS-scheduled and still need one of the workarounds; see
  [Scope of the data guarantee](#scope-of-the-data-guarantee-dag-ordered-edges).
- A **`block` edge is split only when it can be credited**. On a co-located
  edge `#[input(backpressure = block)]`
  defers the producer through a PROCESS-LOCAL mirror, which a producer in
  another worker cannot see. A SPLIT edge instead carries that mirror in shared
  memory, a **cross-process credit word** the supervisor mints per edge, and
  is then lossless across the boundary. One is minted for exactly the shape it
  can describe: a topic with **exactly one in-graph producer**, one word per
  `block` consumer in another process. A split multi-producer `block` edge is
  still refused PRE-SPAWN (the word counts one producer's outstanding frames),
  and so is a split `block` input that sets `block_timeout_ms` (see
  [The per-edge credit word](#the-per-edge-credit-word)); each refusal names
  the bar. The topic's non-`block` consumers hold no
  word and may sit in any group. A `block` consumer, split or not, defers the
  producer's whole node, so wherever those `drop_oldest` and `sample(N)`
  consumers sit they receive frames at the pace the `block` consumers allow.
  The worker that runs the producer logs one load-time warning per such
  topic, naming the consumers of every group, from the list the supervisor
  derives from the whole graph (see
  [Mixed topics](user-api.md#mixed-topics-each-block-consumer-holds-its-own-slot)).
  The derived partition still co-locates every
  `block` topic's WHOLE FLOW automatically (crossing a boundary costs a real
  hop): its producers and all its consumers (shown in `graph partition`'s
  consent preview). When a `block` consumer's worker dies, the supervisor
  releases that consumer's slot and the producer resumes. One residual is
  worth knowing: on a
  `multi_publisher_topics:`-listed topic the credit word counts IN-GRAPH
  publishes only, so an out-of-graph writer can fill the consumer's queue
  without raising `outstanding`; the defer then arrives late and the queue can
  evict. That is a property of `block` on a listed topic, co-located or split.
  A consumer drain that removes more frames than its credit word has queued
  warns `block credit drain removed frames its word never counted`, naming the
  topic, at the start of a run of such drains, so the outside writer shows in
  the log; while a run lasts, the drain that takes the running total to each
  power of ten warns a different line,
  `block credit drains still remove frames their word never counted`. The
  [topic naming](user-api.md#topic-naming) table names every line of the
  report, when a run ends, and what the report misses. See
  [Hard constraints](auto_partitioning.md#hard-constraints-block-edges-are-not-a-cost-input).
- A crashed worker does NOT (by default) kill the deployment: the supervisor
  drops it from the barrier cohort (under the `lockstep` opt-out; a free-run
  deployment has no cohort to repair) and the survivors continue
  **degraded, loudly**
  (`--peer-loss continue`, the default). CI/replay runs can opt into
  fail-loud (`--peer-loss fail`).
- Unix (Linux + macOS): the lockstep barrier is a portable POSIX
  `shm_open` `MAP_SHARED` primitive. The wake shape is per-OS (Linux: a
  process-shared futex; macOS 14.4 and later: a bounded boundary spin then
  an `os_sync_wait_on_address` kernel wake, with chunked ~100 µs
  sleep-rechecks as the fallback on older macOS and under
  `CERULION_BARRIER_OS_SYNC=0`; never a busy-spin). On non-Unix hosts the SAME
  graph runs single-process (monolith fallback) with a loud notice: you lose
  process isolation. Under the `lockstep` opt-out the fallback's results match
  the split's only when timing does not perturb the single-process run, which
  follows the wall clock. Under the free-run default they need not: a split's cross-rank
  pairings are decided by OS scheduling, and what reproduces such a run is its
  recorded bag, not a second live run.

## When does a run go multi-process? (the auto-partition default)

`process_groups:` is not the only trigger: an
UNPARTITIONED graph goes multi-process **by default**:

- **Graph declares `process_groups:`** → respected exactly as written
  (the supervisor path below). No derivation, no prompt.
- **No `process_groups:` + Unix + the real (default) clock** →
  `graph run` DERIVES a partition: a cost-aware partition derived by greedy
  fusion when `graphs/<name>.costs.yaml` exists (from `cerulion graph profile`),
  else the **process-per-node baseline** (maximal fault isolation). The run uses
  the derived groups in memory without prompting or showing a partition diff.

  | You ran | File | Run |
  |---|---|---|
  | Terminal or non-terminal, no `--yes` | **Untouched** | multi-process, derived groups in memory |
  | `--yes` | Written (surgical splice, `.bak` backup) | multi-process, derived groups |
  | `--single-process` | Untouched | a single process without process isolation; no derivation |

  An in-memory derivation produces exactly the deployment a written file
  would: the same plan, ranks and subgraphs. Once the workers are ready, the
  run reports its node count, multi-process mode and Ctrl-C stop instruction.
- **`--auto-partition`** re-derives over an existing `process_groups:` block
  and runs the new groups in memory. The graph file remains unchanged unless
  `--yes` explicitly saves the new groups. Uses replace-scoped validation,
  so it also recovers a stale or broken block. Conflicts with `--single-process`.
  Under `--time-source external` it is REFUSED before any derivation (a
  multi-process deployment cannot follow an external clock), so no derivation
  runs and the graph file is never touched; drop the flag or the external clock.
- **`--time-source virtual`/`external` on an unpartitioned graph** → the
  monolith paths (the default derives on the REAL-clock live path only).
- **Non-Unix** → monolith fallback (below), derivation skipped entirely.

The run bands over the graph's own levels; `cerulion graph partition <name>`
is the cost-refined inspection surface (`--dry-run` inspects only), so its
layout can differ from the run's when a cost snapshot moves a node to another
level. Save with `cerulion graph partition <name>` after its preview and
confirmation, or add `--yes` to `graph run` to save the layout that run
derives. Subsequent runs use the saved `process_groups:`. The run directory's
`graph.yaml` holds the layout a run executed. See
[Auto-partitioning](auto_partitioning.md).

## Authoring `process_groups:` in graph YAML

> **Don't want to hand-partition?** `cerulion graph profile <name>` measures
> the live graph (per-node p50 tick durations + per-edge fire rates) into
> `graphs/<name>.costs.yaml`, the input of the cost-aware auto-partitioner;
> see `docs/auto_partitioning.md`.

```yaml
prefix: robot
nodes:
  - id: camera
    # ...
  - id: detector
    # ...
  - id: tracker
    # ...
  - id: logger
    # ...

# The partition: every node id in EXACTLY one group.
process_groups:
  sensors: [camera]
  perception: [detector, tracker]
  telemetry: [logger]

# OPTIONAL rank override (see "listed order is the contract" below).
# process_group_order: [perception, sensors, telemetry]
```

Validation (every violation fails loudly; the first three rules are checked at
graph load by `validate_process_groups`, the fourth at plan time by
`plan_deployment`):

| Rule | Enforced at | Why |
|---|---|---|
| Every node id appears in **exactly one** group | graph load | The groups are a partition: an orphan node would silently never run; a double-listed node would run twice |
| Every listed id **exists** in `nodes:` | graph load | Rejects dangling references |
| `process_group_order` (if present) is a **permutation** of the group names | graph load | Every group ranked exactly once |
| Each group owns a **contiguous band** of global DAG levels | plan time | Every rank re-levelizes its own subgraph onto the band it owns, in every execution mode, and the `lockstep` opt-out's participant map needs the same band; an interleaved partition (a group owning levels {0, 2} while another owns {1}) is rejected |

**Listed order is the contract.** `process_groups` is an ordered map
(`IndexMap`): the **declaration order defines each group's rank** (the
cross-process trace-merge tiebreaker in every mode, and the barrier's ordering under the `lockstep` opt-out) unless the
optional `process_group_order` list overrides it. Reordering the YAML
entries changes ranks; treat the listing order as meaningful, exactly like
node declaration order elsewhere in the graph file.

## The deployment model

`cerulion graph run <name>` on a `process_groups:` graph:

1. **Planning build**: the supervisor builds the FULL graph once
   (fail-fast on any validation error before a single process spawns) and
   extracts the global levelization + the graph's tightest timing.
2. **Plan**: one `WorkerPlan` per group: its subgraph, the topics it
   consumes from sibling groups (so the worker's own validation does not
   report a correct cross-group edge as a possible typo), rank, the resolved
   execution mode, the barrier
   participant-map, the shared **handed quantum** (the global tightest
   timing, identical for every worker, so all gating clocks advance in
   lockstep; the participant-map and the quantum are what the `lockstep`
   opt-out consumes, and a free-run worker mints a wall-following clock
   instead), and the deployment's shared iceoryx2 config: a
   snapshot of the supervisor's **resolved global config** (the **default**
   iceoryx2 namespace; prefix `iox2_` on a config-file-free machine),
   identical for every worker, so cross-group topics connect AND the data
   plane is visible to external tooling (see "SHM namespaces" below).
3. **Spawn**: one `cerulion graph run-worker` process per group (a hidden
   verb; users never invoke it), producer-owning groups first, each gated
   on a READY sentinel so a consumer group never opens a topic before its
   producer created it.
4. **GO gate**: no worker enters its live loop until EVERY worker is
   built + READY. This kills the startup first-sample race: all
   subscribers are connected before the first publish, so no step's inputs
   depend on which worker started first. The GO sentinel carries the
   deployment's shared start epoch, 20 ms after the supervisor writes it;
   every worker waits for that instant before its first step, so the ranks
   that reach their live loop in time start together to within one wake
   rather than one GO poll apart. A rank with a gating quantum (a free-run
   `--record` rank, whose quantum is the graph's tightest declared timing
   and at least 1 ms) that is more than one quantum late warns and starts
   its own timeline instead; a plain free-run or lockstep rank starts
   whenever it gets there. What that buys depends on the
   execution mode below. Under the `CERULION_EXECUTION_MODE=lockstep`
   opt-out the run is deterministic **from step 0**. Under the DEFAULT
   free run each rank advances on its own wall clock, so two live runs of
   one graph can pair different frames on a split same-level edge; a
   default run reproduces **from its recorded bag** instead, which is what
   `bag play --resim` re-executes byte for byte.
5. **Execution**: every worker runs the deterministic-live loop. By DEFAULT
   the run free-runs: no barrier is created, no rank maps one, and each
   worker's gating clock follows the wall from the shared GO epoch, so the
   ranks' boundary times differ and carry each rank's own jitter. Under the
   `CERULION_EXECUTION_MODE=lockstep` opt-out a shared SHM barrier
   (`MappedBarrier`) gates every global DAG-level
   boundary, and each worker's gating clock advances by the same handed
   quantum per step; the merged trace (by `(step, global_level, rank,
   seq)`) is then byte-identical to a replay of the same graph, and to a live
   `--single-process` run, when timing did not perturb either one. A live
   `--single-process` run follows the wall clock, so timing can change its own
   step lengths and trace, and a replay re-executes the boundary times its
   recording saved, so it keeps that difference.
6. **Join**: the supervisor monitors workers until shutdown (Ctrl-C, a
   clean worker exit, or the peer-loss machinery below). On a clean
   shutdown every worker exits 0; under the
   `CERULION_EXECUTION_MODE=lockstep` opt-out it also gracefully leaves the
   barrier cohort first (no poison stalls). A free-run run has no cohort to
   leave.

> **Host tuning for the latency tail:** the millisecond-class MAX you may
> see on an untuned host is dominated by ambient kernel run-queue delay (the
> measured floor/p50/p99 stay in the microseconds). See
> [`docs/deployment_tuning.md`](deployment_tuning.md) for the Linux
> isolation ladder (`isolcpus`/`nohz_full`/`rcu_nocbs`/IRQ steering/SCHED_FIFO) that
> reduces it.

### Scope of the data guarantee: DAG-ordered edges

**This section is about the `CERULION_EXECUTION_MODE=lockstep` opt-out**, the
mode that has a barrier. A free-run run (the default) creates none, so nothing
below orders a cross-group edge for it: each rank is deterministic on its own
recorded boundary stream and is re-executed on its own, and the
cross-rank properties stated here are exactly what the opt-out buys.

The barrier gates **level boundaries**, so what it orders is edges that CROSS
one. Read the guarantee in two halves, because they have different scopes:

- **The fire TRACE is byte-identical to a replay of the monolith, and to a live
  `--single-process` run, when timing did not perturb either one.** This holds
  for a `--single-process` run that is the monolith, which it is for a graph
  that is one executor unit. A live `--single-process`
  run follows the wall clock, so its own trace can differ from run to run, and
  a replay re-executes the boundary times its recording saved, so it keeps
  that difference, while the lockstep deployment's trace does not. Which nodes
  fire, in what order, at what logical time: that is what the lockstep
  quantum plus the level-boundary barrier pin, for any graph and any
  partition.
- **The DATA is deterministic on every edge the DAG orders.** A
  `#[input(trigger)]` edge levelizes its consumer strictly below its producer,
  so the publish lands in an earlier global level than the read and the
  level-boundary barrier separates them. Cross-process is deterministic and
  the recording replays.

The rest of this section is the edge the DAG does NOT model, and how it is
ordered: the shape, the barrier that orders it, and the residual that barrier
carries. Jump to [the barrier](#the-conditional-mid-level-barrier) for the
behaviour on its own.

A plain non-trigger `#[input]` is
a latest-value read; the consumer is fired by something else (a `period_ms`
timer, another input), so the edge does not levelize and producer and consumer
can share ONE global level. In the monolith that is still deterministic: the
level executor snapshots every firing node's non-trigger inputs BEFORE any
node in the level ticks, so the consumer always reads the PRIOR step's frame.
Split across two groups there is no such ordering: the consumer's snapshot and
the producer's tick run concurrently, between the same two barrier
generations, so **which frame the tick pairs with is decided by OS
scheduling**. That pairing is not recorded and cannot be, and a monolith
replay re-derives it under the snapshot-then-tick rule, so a run that paired
the other way replays as a data violation.

**What that costs a recording.** Two runs of such a graph can record
different frames on the consumer's output, so the nondeterminism is in the
LIVE run rather than in replay. The fire TRACE stays identical throughout:
this shape yields a **frame-content divergence**, never a **fire-schedule**
one, so the trace guarantee above holds. The pairing is what has to be
ordered, which is what the rendezvous below does. Marking the edge
`#[input(trigger)]` or co-locating the two nodes removes the shape entirely.

#### The conditional MID-LEVEL barrier

(Still the `lockstep` opt-out: the rendezvous IS the barrier, so a free-run
run takes none. The classification is planned and stamped either way, and a
free-run worker simply never crosses one.)

The level is not one indivisible unit of work. `run_level` is split into a
**snapshot phase** (drain, decide, freeze every firing node's non-trigger
inputs) and a **tick phase**, and on the levels that need it the deployment
rendezvouses BETWEEN them:

```text
 unflagged level                 flagged level
 ───────────────                 ─────────────
 drain / decide / snapshot       drain / decide / snapshot
 fuse-block / tick               ══ barrier ══      <- every group has snapshotted
 ══ barrier ══                   fuse-block / tick
                                 ══ barrier ══
```

After the mid-level generation opens, every group's step-start snapshots are
provably taken, so a same-level cross-group producer's tick cannot race
a consumer's read: the monolith's guarantee, held across processes. The
diagram shows the one exception in its own shape: the block fuse sits AFTER the
rendezvous, so a `block`-involved consumer's snapshot is not covered by it (the
[residual](#the-conditional-mid-level-barrier) below).

**CONDITIONAL, so most graphs pay nothing.** The supervisor classifies these
pairs at plan time, warns about them, and stamps the classification into every
`WorkerPlan` as a per-global-level flag vector. Only a level
carrying a split same-level non-trigger edge takes the extra rendezvous, and the
run's law is `global_levels + flagged_levels` generations per step,
readable on each worker's build line (`mid_level_barriers=`,
`generations_per_step=`). A graph
with no such pair takes no extra rendezvous, and runs one generation per level.

Every participant crosses the extra rendezvous, owner of that level or not
(the same rule the end-of-level boundary already follows), and the flags are
computed ONCE by the supervisor and cloned to every worker. Two workers
disagreeing about one level would desynchronise the shared generation counter
for the rest of the run, so a worker never re-derives them and a flag vector
whose length disagrees with the participant map is refused at install time.

**Cost:** one extra rendezvous per flagged level per step, paid only by the
levels that carry the shape. `barrier_test.rs` carries a print-only A/B of the
two rendezvous tiers for measuring that cost on your own host.

**RESIDUAL: a `block`-involved consumer is still unordered.** The fused block
group (`evaluate_nodes_fused`) interleaves decide+snapshot+tick
per node in graph order, so its per-node snapshot cannot be hoisted into the
snapshot phase; the mid-level rendezvous therefore sits BEFORE the fuse. A node
that declares a `block` input, or publishes onto a `block` topic, takes its own
non-trigger snapshot after the rendezvous. (`block` inputs themselves are never
snapshotted, so this is exactly "a block-involved node's OTHER plain
non-trigger inputs".) The plan-time report names this residual per finding, and
for it the workarounds below still apply.

**The residual is reachable on the default path.** A graph
whose `block` edge crosses a group boundary builds, and the derived partition
creates a fused block group for every `block` topic in the graph, so a
`block`-involved consumer's other plain non-trigger inputs land in this
residual on a derived partition as well as on a hand-written one. The
workarounds below apply to it.

Any of these also orders the pair, and remains the better shape in some cases:

| Workaround | What it changes |
|---|---|
| Mark the edge `#[input(trigger)]` | It becomes a DAG edge, so the level-boundary barrier orders it and no extra rendezvous is needed. Usually the better control shape too; this is how `examples/obstacle_avoidance` is wired. |
| Co-locate both nodes in one `process_groups:` group | One worker, so the monolith's snapshot-then-tick order applies directly. |
| `cerulion graph run --single-process` | The plain monolith: under the `lockstep` opt-out a `--single-process` run is one level loop, whatever its executor units. |

**Where it is pinned.** The ORDERING guarantee is
`crates/cerulion_core/tests/mid_level_barrier_iox2_test.rs`: two `period_ms` nodes at
one level joined by a plain `#[input]`, driven under one barrier, with the
interleave fixed by the barrier's own `peers_waiting` signal so BOTH arms are
deterministic and the pair is one flag apart. Its control reproduces the
unordered pairing on demand. The PLUMBING (classify → stamp → serialise →
deserialise → install)
is `crates/cerulion_cli/tests/mp_split_pair_e2e_test.rs`, over the real binary, which
verifies that the extra generation does not desynchronise a real deployment
(record → `bag play --resim all --verify` → exit 0) and that two live runs
record identical frames. The ordering guarantee itself is verified by the
first test, not by that e2e.

### Networking: the gateway

A multi-process run is network-viewable exactly like a monolith. The
**workers carry NO zenoh session**: they publish into and read from shared
memory only. The deployment's produced topics reach the network through a
GATEWAY, which taps them on the deployment's iceoryx2 namespace.
One robot = one network peer: only the gateway process holds a zenoh session.

- **Export scope follows the block.** Without a `network:` block, every
  produced topic is eligible for paired export. An enabled block restricts
  egress and declares ingress. Paired strict and blockless runs register with
  the shared `cerulion-netd`; authenticated imports select a unique producer.
  The data plane uses the resolved shared data namespace, separate from the
  deployment's coordination namespace. A namespace mismatch is refused.
  Explicit open LAN strict plans retain verbatim zenoh locators and their
  per-run gateway; a blockless open LAN plan retains the shared gateway and
  its fallback when unavailable.
- A per-run child is spawned AFTER the GO gate (the topics exist)
  and only while the run is live; a Ctrl-C'd spawn phase skips it.
- The gateway is NOT a DAG worker: a per-run child is held in a separate
  guard, never in the worker set, so its death never trips the `--peer-loss`
  machinery (it degrades the run to local-only with a loud warn, exactly like
  the monolith arm). `--network off` / `CERULION_NETWORK=off` opt the whole
  run out.
- Recording composes: `--record` on a networked multi-process run keeps the
  egress up while recording (the record + declared-`ingress:` refusal
  is the only exception). See `docs/networking.md` for the full
  gateway model.

### SHM namespaces: the data plane is the DEFAULT namespace

The multi-process **data plane** (every topic the workers publish and
subscribe) lives on the **default iceoryx2 namespace**, the same
`iox2_`-prefixed namespace a single-process `graph run`, `topic
echo/hz/list/info`, and every external iceoryx2 process use. That is what
makes a default multi-process deployment interoperate:

- `cerulion topic echo`, `cerulion topic hz`, `cerulion topic list` and `cerulion topic info` see (and can tap) a live mp run's
  topics with zero configuration;
- **cross-graph absolute topics** work, e.g. two graphs both publishing
  `/tf` (a `multi_publisher_topics` accumulate-all topic) connect whether
  each graph runs single- or multi-process;
- **external absolute-source publishers** (a non-Cerulion process feeding
  a graph's `source: /ext/cam` input) attach exactly as they do against a
  single-process run.

Only the deployment's **infrastructure** stays run-scoped/isolated:

| Object | Name shape | Scope |
|---|---|---|
| Cross-process level barrier (`CERULION_EXECUTION_MODE=lockstep` opt-out only; a free-run run creates none) | `cerdep_{graph}_{nonce}` (POSIX SHM) | per run |
| Trace/recording rings | `cer_rec_*` / `cer_rg_*` (POSIX SHM) | per run |
| Doorbells | `cer_db_*` (POSIX SHM; the `$USER` namespace is a literal segment of the name on Linux and folded into its hash on macOS, where a POSIX SHM name is capped at 31 characters) | per `$USER` |
| Supervisor **planning** namespace | `cer_p_{hex}` (iceoryx2) | per run: the planning build attaches real single-writer publishers for every graph-owned topic; on the shared data-plane namespace it would collide with the workers' own |

Two consequences to know:

- **Concurrent runs of the SAME graph collide LOUDLY.** Two simultaneous
  `graph run` invocations of one graph target the same topic names on
  one namespace, and the second is refused by the single-writer publisher
  checks (the designed protection, the same guard that stops two graphs
  from silently double-driving `/cmd_vel`).
- **Stale SHM from a crashed run is visible.** A SIGKILLed run's leftover
  segments share the default namespace; standard sweep discipline
  applies: `cerulion clean` (dead-node-only cleanup; live siblings are
  untouched), iceoryx2's own stale-resource cleanup on next attach, or
  remove `/dev/shm/iox2_*` for a hard reset.

> **Config-file note:** iceoryx2 honors an operator-installed **global
> config file** (e.g. `/etc/iceoryx2/iceoryx2.toml` or a
> `~/.config`-level equivalent). The supervisor **snapshots its resolved
> global config at mint time** and ships that exact `Config` to every
> worker and to bagd (the same resolution `topic echo/hz/list/info` and
> the cleanup sweep use), so all components agree on one namespace
> whatever the file says (on a config-file-free machine: `iox2_`). The
> residual caveat is only that the snapshot is taken **once at launch**:
> a config file edited mid-run affects processes started afterwards, not
> the running deployment's workers.

### Barrier boundary spin (default-on)

(A property of the deprecated `lockstep` opt-out, the mode that has a barrier
to wait on; a free-run worker never reaches this wait. The two variables
below, `CERULION_BARRIER_SPIN_US` and `CERULION_BARRIER_OS_SYNC`, are
deprecated with it.)

At every level boundary each worker waits on the shared barrier. The
blocking tier is a process-shared futex on Linux and, on macOS 14.4 and
later, an `os_sync_wait_on_address` kernel wake; a chunked ~100 µs
sleep-recheck is the fallback on older macOS and under
`CERULION_BARRIER_OS_SYNC=0`. By default that wait first **spins for a
bounded budget: 20 µs on the kernel-wake tiers, 150 µs on the macOS
sleep-recheck fallback** (that fallback observes arrivals with up to
~100 µs skew, which a 20 µs spin would miss), a bounded spin-then-block
that rides through the lockstep rendezvous instead of paying a kernel
sleep/wake round-trip at every boundary, then falls back to the blocking
tier.

`CERULION_BARRIER_OS_SYNC=0` selects the sleep-recheck tier on macOS, and
with it the 150 µs spin default. `CERULION_BARRIER_SPIN_US` overrides the
budget on every tier; `=0` is the kill switch, for power-sensitive
deployments. On Linux it restores the legacy 50-iteration pre-block spin +
futex path (a hard-bounded read loop with no `Instant` reads, then the
unchanged kernel block), **not** a pure futex wait; on macOS it goes
straight to the blocking tier, since no pre-block iteration loop exists on
the macOS paths. Values above **100ms** are clamped to 100ms
with a loud warning (still far below the ~5s barrier
boundary timeout), so a fat-fingered budget can never turn the bounded
spin-then-block into a busy-spin for the whole boundary window. (Even at
the 100ms ceiling every cycle still reaches a real kernel block within
~110ms, but during a stalled-peer teardown window such a misconfigured
budget spends most of its wait spinning; the default budget spends almost none.) Determinism
firewall: the bounded spin-then-block changes only WHEN a waiter proceeds,
never the fire set/order.

## The per-edge credit word

A `block` edge is lossless because the producer reads the consumer's `outstanding` counter
before it fires. Split the two across process groups and that read is gone, so such
a split is accepted only for a **creditable** edge
(exactly one in-graph producer; the topic's non-`block` consumers hold no word and do
not count) whose `block` input sets no `block_timeout_ms`, which gets a shared word to
read instead.

**One word per EDGE, not per topic.** The identity is
`credit_edge_id(topic, consumer_node, consumer_input)`
(in `crates/cerulion_core/src/credit.rs`, like every credit symbol named here), so two
`block` consumers of the same topic get two words; the segment name is
`credit_shm_name(ns, id)`. The payload is a `CreditShared`: the same `outstanding` mirror
the co-located case keeps on the heap, placed in shared memory instead.

### Lifetime: the supervisor owns it, the workers borrow it

1. **The supervisor MINTS it**, before any worker spawns: `MappedCredit::create_owned` unlinks
   the name and `O_EXCL`-creates it (a unix arm and a fallback arm; the unix one delegates to
   `shm_map::create_exclusive` in `crates/cerulion_core/src/shm_map.rs`, which carries the
   `unlink` and the `O_CREAT | O_RDWR | O_EXCL` open), so a stale
   segment from a dead run can never be adopted.
2. **It is STAMPED into EVERY worker plan**, not only the ranks that touch the edge
   (`stamp_credit_edges` in `crates/cerulion_cli_engine/src/graph_cmd.rs`;
   pinned by `stamp_credit_edges_writes_the_same_list_into_every_worker`). That is deliberate:
   every worker gets the WHOLE list so no two can disagree about the edge set, and each then
   opens only its own halves: entries naming neither of a rank's roles are skipped at
   consumption time (`credit_role_for`, whose comment carries the rationale). A uniqueness check per group
   (`check_credit_edges_unique`) makes a plan naming one edge twice a refused build
   bug rather than a tolerated one.
3. **Each worker OPENS it, never creates it**: `MappedCredit::open_unowned` is `O_RDWR` with
   no create bit. The supervisor mints every segment before it spawns a worker, in the same
   function of `graph_cmd.rs`, so the ordering holds by construction. A worker whose exec
   startup outruns that mint finds the `/dev/shm` segment briefly absent (a `NotFound`) and
   waits on a bounded retry rather than creating it, because a silent create would hand the
   pair two different pages that each look fine.
4. **The supervisor holds the owners for the whole run** (`credit_owners` in `graph_cmd.rs`;
   the count is logged as `credit_words`). They are MOVED into `CreditDeathWatch::arm`,
   and the `Vec<ChildGuard>` is declared AFTER that, so by Rust's
   reverse-declaration drop order the child guards drop first and the segment outlives every
   worker that maps it.

An unarmed-but-full-size segment is REFUSED rather than handed over: without that check the
peer receives a live handle whose `outstanding`/`depth`/`epoch` are all zero, i.e. a producer
whose `is_full` holds unconditionally, forever, which is a silent wedge. The refusal is
pinned by
`a_full_size_but_unarmed_segment_is_refused_rather_than_wedging_its_producer`.

### The pre-spawn reconciliation refusal

The supervisor builds the topology TWICE before it spawns anything (once from the node
libraries as loaded, once from source metadata) and refuses if they disagree
(both builds are in `graph_cmd.rs`; the refusal itself is `reconcile_credit_edges`
in `crates/cerulion_cli_engine/src/multiprocess.rs`). Be precise about WHAT is compared: the derived credit-edge KEY SET, where a
key is `(topic, consumer_node, consumer_input)`, the edge's identity, with `depth` deliberately
EXCLUDED. So the refusal catches an edge that
appears, disappears or moves between the two views; it does not police a depth that changed. A
stale cdylib whose ports no longer match its source is caught before a credit word is minted for
an edge that is not there.

### Reading a credit-death warn

Under `--peer-loss continue` the survivors keep running when a worker dies. If the dead rank
was a credited edge's CONSUMER, the supervisor releases that consumer's slot (its word only;
every other consumer of the topic keeps its own) and the producer resumes. The head is a
`warn!` (emitted by `CreditDeathWatch` in `graph_cmd.rs`) with these fields:

```
group  node_id  topic  consumer_input  producer  reason  slot_released  dead_rank
deferred_producer_ranks  deferred_producer_groups  total_failures
```

Read it as: **`topic` + `consumer_input`** identify the edge; **`dead_rank` / `group`** say who
died; **`producer`** names the edge's producer nodes; **`reason`** is `consumer_died`;
**`slot_released`** is `true` when this report released the slot; **`deferred_producer_groups`**
names the groups of the producers the dead consumer had been holding (real group names, one
per producer rank, not the batch; a rank whose group cannot be resolved renders `<rank N>`
rather than being dropped); **`total_failures`** is a running, unconditional count that
recovery never resets.

It is flood-latched on the shared `FailureRegimeLatch`: one loud head, `debug!` repeats,
and a `warn!` re-announcement at each decade of the running total. If a
producer this line reported as deferred-but-alive later dies, a RETRACTION `warn!` corrects the
record rather than the earlier line being amended, since it is already in the log. Under
free-run the departure line names its dead groups (`groups=`).

### The producer parks on the credit word

A producer deferred at the credit gate has nothing to wait ON: no publisher listener is
attached to a WaitSet anywhere, so its park has no event source of its own beyond
the recheck timer. **The credit word IS the wake channel.** The consumer's drain
(`CreditShared::record_drained`) bumps the word's `wake_seq` and, only when the `parked`
mask says somebody is waiting, pays a kernel wake; the producer's live loop carries a FIFTH
wake predicate beside listener / doorbell / external-fd / barrier, and blocks on that word
rather than sleeping out its slice.

The predicate is gated on **was this edge FULL at park entry**, which is the whole design.
An absolute "the edge has room" test reads true on every recheck of a producer that is not
blocked: an unbounded tight loop. A bare "the epoch moved" test wakes an unblocked producer
once per peer drain, so a 1 kHz consumer would wake it a thousand times a second for nothing.
Gating on was-full-at-entry means credit contributes **zero** wake sources unless this
producer is actually waiting on one. Under that gate the predicate fires on the epoch moving
OR on the edge already being below threshold. The second test is the one the kernel-block arm
uses to skip its block, so a skipped block is always answered by the next loop top: a drain
lowers `outstanding` before it bumps `wake_seq`, and between the two writes only that test
sees the freed credit. For the same reason the park reads `wake_seq` before `outstanding`
when it takes its entry baseline.

It rides `MAPPED` edges only. On a co-located edge both ends are nodes of the same runtime,
so a loop that blocked waiting for that word would be waiting for a drain only it can
perform; the watch list simply never contains a local word, which is also why the credit word
changes nothing in a single-process run.

Attribution is a counter, not a wall: `wakes_credit` on the `run_live` park-telemetry line
(and `park_wakes_credit_count_for_test`) says the peer's drain ended the park. A fire that
arrives with that counter unmoved and `wakes_timeout` bumped came from the recheck cadence,
which is how the tests tell working wake plumbing from absent wake plumbing, since the
producer fires eventually either way.

A producer whose edge-local slot is past the 32-wide `parked` mask keeps the slice cadence:
correct, bounded, and short only the latency win, with one loud warn naming the degradation.
The supervisor's sweep clears a dead producer's stale bit, so a parked producer never
waits on a bit nobody will clear.

**A consumer that is alive but has STOPPED draining is also reported.** Occupancy cannot
tell that apart from a merely busy consumer (both pin the word full), but the wake epoch
can: a consumer draining at any rate at all moves it on every freeing drain. So a producer
that has been deferred across a thousand consecutive evaluations with **no credit motion at
all** emits a `warn!` naming the topic, the consumer node and its input, flood-latched on the
shared `FailureRegimeLatch` (one loud head, `debug!` repeats, a re-announcement at each
decade) and closed by an `info!` when credit moves again. The threshold is a COUNT, not a
duration, so the decision is derivable from the recording rather than from how loaded the machine
was; the cost is that detection latency scales with the producer's own rate: about a
second at 1 kHz, about a minute and a half at 10 Hz. That is acceptable because the condition
is permanent: a stalled consumer does not resume on its own, so the warn is
late, never wrong.

This warn only reports. `block_timeout_ms` cannot bound it on a split edge: the supervisor
refuses the key, before any worker starts, on every edge it mints a credit word for, naming the
edge and both process groups or executor units. The producer and the consumer fire on different
threads there, so after a timeout release a read and a publish can interleave and the shared
word can count a frame that is gone, or miss one and let a frame published after the release be
evicted. To bound how long an alive-but-idle consumer can hold its producer, put both nodes in
one process group (or run `--single-process`) and set the key there. A consumer whose PROCESS
DIED needs no timeout: the supervisor's `CreditDeathWatch` above releases its slot.

Pinned end to end over REAL processes by `crates/cerulion_cli/tests/credit_death_e2e_test.rs`: the
loud head and its fields, the ABSENCE of a repeat, the retraction, the free-run `groups=`. The
latch's DECADE re-announcement is pinned by an in-crate unit arm in
`graph_cmd.rs` instead, not by the e2e file. The word's own semantics: `credit_test.rs` and
`credit_block_iox2_test.rs`.

## Peer loss: `--peer-loss <continue|fail>`

What happens when a worker process **dies** (crash, OOM-kill, `kill -9`)
while the deployment is live. The POLICY is the same in both execution modes;
only the barrier repair it performs belongs to the
`CERULION_EXECUTION_MODE=lockstep` opt-out, because a free-run run (the
default) has no cohort to repair:

| Policy | Behavior |
|---|---|
| `continue` (**default**) | The supervisor logs a loud error naming the lost group and keeps the survivors running **degraded**. Under the `lockstep` opt-out it also drops the dead peer from the shared barrier, so the survivors do not stall at the next level boundary; under the free-run default there is no cohort to drop from and the survivors were never stalled by the death, which the degraded summary says in those words. The run still exits 0, unless EVERY worker crashed (no survivors), which is an error. Near-simultaneous deaths are dropped as a batch (one disambiguation grace total). |
| `fail` | Any worker death stops the WHOLE deployment: the supervisor SIGKILLs every sibling and returns a loud error (non-zero exit). Deterministic: choose this for CI and replay-comparison runs. |

The flag wins outright; when absent, the hidden `CERULION_MP_PEER_LOSS`
env seam (a test seam, not a documented surface) is consulted, else the
default is `continue`.

**Replay caveat:** a degraded-continue run is faithful up to the
fault instant. A recorded run captures the
departure: the supervisor writes a Departure record naming the lost group's
rank into the bag (see "Recording a multi-process run" below), so the bag
documents WHERE the deployment degraded. The post-fault trace is still
live-only evidence (the crash instant itself is not re-executable); use
`--peer-loss fail` when you need a run that either completes
identically-replayable or stops. Under the free-run default that
re-executability is per rank, as everywhere else on this page; the
`lockstep` opt-out is what makes it a cross-rank property.

## Recording a multi-process run (`--record`)

`--record` on a `process_groups:` graph records the
MULTI-PROCESS run into **one bag**. The supervisor stamps a per-worker
trace-ring tag into every worker plan (each worker creates its ring, header
rank = its group's declaration rank, manifest = its subgraph's node ids,
BEFORE signaling READY) and creates its own **departure ring**.
That stamping is NOT what `--record` buys: every multi-process run does it,
so an unrecorded run's Flashback capture is re-executable too (`--no-rings`
declines it). What `--record` adds is the CONTINUOUS bag: it spawns ONE `bagd`
that drains every worker ring plus the departure ring into a single `.mcap`.
bagd's taps-ready handshake completes BEFORE the GO sentinel releases the
workers, so step-0 publishes and step-0 trace records are in the bag.

**Rank provenance.** bagd stamps each ring's header rank into every trace
record's `reserved` field as it writes the bag (the ring-side 40-byte record
format is unchanged; rank lives in the ring header on-ring). Per-rank
manifests land as bag attachments: `__cerulion/trace_manifest_rank{N}.json`
(that group's subgraph node ids, config order). The departure ring's
manifest is `rank4294967295` (`u32::MAX`, the reserved sentinel a worker
rank can never take) with an empty `node_ids`.

**Quantum-timed, not wall-faithful, under the `CERULION_EXECUTION_MODE=lockstep` opt-out.**
An mp recording's workers advance their gating clocks by the SAME handed
global quantum in barrier lockstep; that lockstep is the whole point of the
split, and it is what makes the merged `(step, global_level, rank, seq)`
trace replay-deterministic. The single-process recording's wall-following
property (wall-faithful `fire_time_ns` jitter) deliberately does NOT carry
over: a wall-following worker clock would advance by that worker's private
jitter and desync it from its peers. Per-step boundary times are therefore
EQUAL across ranks. Want the wall-faithful recording? Run
`--single-process --record`, the single-process path, for a graph that reads
no topic from outside it (that path refuses one that does).

**By default (free-run)** the paragraph above does not apply: there is no
barrier and no handed gating quantum, and each rank records its OWN
wall-faithful timeline, a controlled clock placed at the deployment's shared
start epoch (the `real_ns()` instant the GO sentinel carries; a rank that
reaches its live loop within one gating quantum of it places exactly that value
and counts the overshoot into its first step, and a later rank warns and places
its own `real_ns()` at its live loop instead) that then follows the wall, so
per-step boundary times DIFFER across ranks and carry each
rank's real jitter. The quantum-timed lockstep recording above is what you get
under the `CERULION_EXECUTION_MODE=lockstep` opt-out. The bag's `coordination`
stamp (`lockstep` / `free_run`) and the run directory's `gating` label
(`quantum` / `recorded_wall`) say which shape a bag is.

**Departure records.** Under `--peer-loss continue`, each lost worker gets a
Departure record (`record_type` 2) on the supervisor's departure ring:
`node_idx` = the departed group's rank; `step`/`fire_time_ns` are
deliberately zero: the supervisor cannot know the workers' current step,
and fabricating one would be fake data (the contract needs the departure
PRESENT + IDENTIFIABLE, nothing more). Under `--peer-loss fail`, the
triggering death is recorded and the bag is finalized BEFORE the abort, so
the aborted run's bag stays diagnosable. Replay does not act on a Departure
record: it does not refuse to re-execute past a departure, so read the bag's
departure records yourself when interpreting a degraded run.

**Interleave.** The drain-order interleave ACROSS rings is explicitly NOT
part of the determinism contract; replay canonicalizes records by
`(step, global_level, rank, seq)`.

### The bag says which coordination it was recorded under

The paragraphs above describe both shapes: the free-run default and the
**lockstep** recording the opt-out takes. The contract is
stamped rather than assumed: `__cerulion/recorder.json` carries a
`coordination` key, and re-execution applies the contract the bag names.

| Stamp | Recorded under | What re-execution applies |
|---|---|---|
| absent | Any bag recorded before the stamp existed | **Lockstep, INFERRED**: the verdict says so out loud (`coordination: lockstep (inferred: no coordination stamp)`), because an absence is not a claim |
| `lockstep` | The barrier path (the `CERULION_EXECUTION_MODE=lockstep` opt-out), and every MONOLITH recording (a monolith is the degenerate one-rank lockstep timeline) | Lockstep: one authoritative clock, cross-rank boundary equality, one first boundary to anchor a mid-run resume |
| `free_run` | The free-run path: per-rank wall-faithful boundary streams sharing only the GO epoch. The DEFAULT for a multi-process `graph run --record` (`CERULION_EXECUTION_MODE=lockstep` opts a run out) | **Per-rank re-execution** (below). The bag also stamps a `trace_format` past 3, so an older binary refuses it instead of mis-applying the lockstep contract (a bag this binary writes stamps 13, see [`docs/bag.md`](bag.md)) |
| anything else | Nothing this binary knows: a newer recorder, or a hand-edited bag | **Refused, exit 2**, naming the value. Never inferred to lockstep: an unknown coordination is exactly the case where guessing is a silent mis-replay |

**Why an unknown value is refused rather than tolerated.** A format-3 reader
handed a free-run stream would apply cross-rank boundary equality and
single-anchor resume to a stream built to violate both, and every record in it
decodes cleanly, so the failure would be a confident wrong answer, not a parse
error. The greater-than gate on `trace_format` plus the closed `coordination`
vocabulary is what makes it loud.

Two properties invert with the mode, and they are the reason the stamp exists:

| | `lockstep` | `free_run` |
|---|---|---|
| Per-step boundary times | EQUAL across ranks (the handed quantum) | Per-rank and wall-faithful, sharing only the GO epoch |
| Mid-run resume | Anchors on the ONE first recorded boundary of a run with ONE worker; a mid-run capture of a run with more than one worker (more than one state ring) is refused by name, and no launch mode fixes that today: re-execute it from its first step by recording the run with `cerulion graph run --record` | Anchors on the recording's first recorded boundary (the same resume, from the same anchor the capture carries) when the recording holds ONE worker rank, and the resumed pass is then re-executed like any free-run bag; a recording with several worker ranks is refused by name, since per-rank anchors are not supported |

**Recording a `free_run` bag is the default.** The reader and the per-rank
executor handle such a bag with no switch, and so does the recording arm: a
multi-process `graph run --record` stamps `free_run` and records each rank's
own wall-faithful timeline from the shared epoch unless the run opted out with
`CERULION_EXECUTION_MODE=lockstep`, in which case the bag stamps `lockstep` and
is quantum-timed. A monolith recording (`--single-process --record` of a graph
that is one executor unit, or under the opt-out) stamps `lockstep`; a
`--single-process --record` of a graph whose nodes split into several executor
units records one rank per unit and stamps `free_run`, like the default.

## Replaying a multi-process recording

`cerulion bag play <bag> --resim all --verify` re-executes a multi-process
recording the way its `coordination` stamp says it was taken.

**A lockstep bag replays byte for byte**: the monolith-with-one-clock
model, rank-0-authoritative re-advance, cross-rank boundary equality, the k-way
trace merge. That covers a bag recorded before the `coordination` stamp
existed: an absent stamp is read as lockstep, and says so in the verdict, while
a free-run bag is the one that stamps a `trace_format` past 3, so an older
binary refuses such a bag instead of applying the lockstep contract to it.

**A free-run bag is re-executed PER RANK.** One runtime per rank, one at a time,
each driven to its own recorded boundary targets:

- **Sequential, one runtime at a time, over ONE transport.** The passes run in
  rank order; each stands up its own `GraphRuntime` on the process's single
  `TransportManager` and drops it before the next begins. That drop is
  load-bearing rather than tidy: a rank's graph-owned topics are provisioned
  single-writer, so the next pass can only take an injection publisher on a
  cross-rank topic once the producing rank's own publisher is gone. Because the
  passes are sequential there is no second `TransportManager` and therefore no
  exception to one transport per process, and no k-clock multiplexing scheduler.
- **Injection is re-keyed per CONSUMING rank.** `inject_up_to(target)` has no
  single "the target" once each rank has its own clock, so each pass opens its
  own injectors (for the external sources THAT rank reads, and for the topics
  it consumes from another rank) and drives them off ITS OWN boundary
  targets.


- **Fires come from the recorded trace.** Re-derivation is the verifier's job,
  never the fire driver's: a cross-process `block` producer's pre-fire gate
  WOULD read cross-rank occupancy at instants nothing records, so an
  independently re-derived schedule could legally differ from the recorded one
  and report a fire-schedule divergence on a candidate that changed nothing.
  (Such a bag CAN exist: plan time admits a creditable split whose `block`
  input sets no `block_timeout_ms`, so `graph run --record` of one produces
  a bag carrying a cross-process `block` edge, and replay re-executes it; see
  [`docs/replay_determinism_footguns.md`](replay_determinism_footguns.md).) In
  replay that gate is demoted to a verifier ASSERT on the partial order the
  read log does record.
- **Cross-rank edges are served from the RECORDED frames**, injected through the
  real accounting drain (never a bypass; a bypass would silently lose
  `BackpressureEvent` dispatch) and steered by the consumer's own read log.
  A split `block` input is the exception: the replay delivers it no block
  event (`block_event_not_reproduced`, see
  [`docs/replay_determinism_footguns.md`](replay_determinism_footguns.md)).
- **So a divergence LOCALIZES to the producing rank.** The verdict reads "rank A
  produced different bytes" rather than a cascade of consumer-side symptoms in
  every rank downstream of it. A cross-rank edge-read divergence is impossible
  by construction, because the input side of every cross-rank edge is the bag.

### What you see on a divergence

Divergences are named by descriptive phrase, never by bare exit code, and the
same three phrases appear in the verdict header, the `--report` JSON and the
verifier's own output:

| Phrase | What it means | Attribution |
|---|---|---|
| **fire-schedule divergence** | The SEQUENCE of node fires differs from the recording: a node fired when it shouldn't have, didn't when it should, or out of order | A NODE (and, on a multi-rank bag, its rank) |
| **frame-content divergence** | The node fired exactly as recorded and produced different BYTES | A NODE |
| **edge-read divergence** | One consumer's one input READ A DIFFERENT FRAME than recorded (`fusion.lidar read seq 47 where the recording says 46`) | An EDGE, the attribution neither other class can give |

They compose: one real bug commonly trips more than one (a stale read → a
different output → a downstream node firing differently), and precedence stays
root-cause-first. On a free-run bag the localisation above is what keeps that
chain SHORT: the bag feeds every cross-rank input, so the chain cannot cross a
rank boundary.

**A known limitation:** a candidate whose fire behaviour
differs ONLY through a cross-rank interleave does not surface as a
fire-schedule divergence; it surfaces as a frame-content or edge-read
divergence instead. Divergence does not PROPAGATE across ranks.

For reading a recording's per-edge read log WITHOUT re-executing it, see
[`docs/read_log_forensics.md`](read_log_forensics.md).

## Platform matrix

The barrier rows describe the `CERULION_EXECUTION_MODE=lockstep` opt-out. A
free-run run (the default) maps no barrier on any host, so only the
process model in each row applies to it.

| Host | `process_groups:` graph |
|---|---|
| Linux | Multi-process (supervisor + workers); under the `lockstep` opt-out, futex-woken barrier + CPU-park primitives |
| macOS | Multi-process (supervisor + workers). Under the `lockstep` opt-out, the same POSIX `shm_open` `MAP_SHARED` barrier; the wait is a bounded boundary spin then an `os_sync_wait_on_address` kernel wake on macOS 14.4 and later, or chunked ~100 µs sleep-rechecks below that and under `CERULION_BARRIER_OS_SYNC=0` (no futex/UMWAIT/WFE on this OS, and never a busy-spin). Linux-only tunings (C-state cap, CPU pinning) degrade gracefully. |
| other (non-Unix) | **Monolith fallback**: the graph runs single-process with a loud notice; you lose process isolation. Under the `lockstep` opt-out its results match the split's only when timing does not perturb the single-process run, which follows the wall clock (determinism firewall). Under the free-run default a split's cross-rank pairings are decided by OS scheduling, so what reproduces such a run is its recorded bag, not a second live run. |

`--single-process` keeps every node in one process on ANY host (useful for
debugging a multi-process graph in one process, or for an
externally-clocked run; see below). For a graph that is one executor unit
(every graph without a profile and without a node declaring `isolate: true`),
and on a non-Unix host, a non-real clock or the `lockstep` opt-out, that
process is the monolith; on the real clock a graph whose nodes split into
several units runs them all in one worker process beside `graph run`.

**macOS wake-latency tier:** any host without a CPU monitor-wait
primitive (macOS included, whether running the real multi-process split
or a `--single-process` run) gets a live-loop park via the
**degraded sleep-recheck tier**, on by default for live runs. The park is a
bounded ~100 µs recheck nap (never a busy-spin): on macOS 14.4 and later each
nap is an `os_sync_wait_on_address` timed wait; below 14.4, or under
`CERULION_PARK_OS_SYNC=0`, it is a plain sleep.
Measured on macOS: a stable and lower median wake latency than the
plain blocking wait, whose median was unstable from run to run.
On macOS 14.4 and later the park also kernel-blocks on the data doorbell's wake
word, so a producer's publish wakes a consuming worker directly instead of at the
next recheck. That is the rung for a worker whose only wake source is data: a
live loop blocks on one address, so a `lockstep` barrier participant blocks on the
barrier's word instead, and a producer held at a `block` gate on that edge's
credit word. Opt out with
`CERULION_MONITOR_WAIT=0` or `--no-monitor-wait` (or with
`CERULION_DOORBELL_OS_SYNC=0`, which drops the data wake on macOS alone); see "Live-loop tuning" under
"Environment variables" in [`docs/user-api.md`](user-api.md).

## Flags

```bash
# Default: multi-process on Linux/macOS, peer-loss=continue, 100k-entry trace ring.
cerulion graph run perception_stack

# CI: any worker death stops the deployment (deterministic).
cerulion graph run perception_stack --peer-loss fail

# Debug the same graph in ONE process (works on macOS too).
cerulion graph run perception_stack --single-process

# A larger observability window (entries; 0 is rejected, see below).
cerulion graph run perception_stack --trace-limit 500000
```

| Flag | Notes |
|---|---|
| `--peer-loss <continue\|fail>` | Applies to every multi-process run, including one whose groups were derived automatically. A single-process run warns once that the option does not apply. Default `continue`. |
| `--single-process` | Keeps every node in one process even with `process_groups:` (an `info` line, shown with `RUST_LOG=info`, names the override). On a graph WITHOUT `process_groups:` it opts out of the multi-process auto-partition default entirely: no derivation, no confirm (an `info` line, shown with `RUST_LOG=info`, says so). On the real clock a graph whose nodes split into executor units (from the graph's profile or a node's `isolate: true`; without either a graph is one unit) runs every unit in one worker process beside `graph run`; a graph that is one unit, and any run on the lockstep execution mode or a virtual or external time source, is the plain monolith. |
| `--trace-limit <N>` | Caps the in-memory fire-trace ring (default 100 000 entries, stamped into every worker). Each executor unit reserves its own ring's storage when it starts, 56 bytes per entry on a 64-bit target (5.6 MB per unit at the default), so appending a fire never grows the ring; if that storage cannot be reserved, the run logs a warning and the ring grows as it fills. The trace is a bounded observability window, NOT the replay record (recording is the bag's job). Unbounded growth costs ~2 GB/h at 1 kHz × 10 nodes, so `0` is rejected at parse; there is no unbounded escape hatch. |
| `--record[=DIR]` | Records the MULTI-PROCESS run into ONE bag: the run's per-rank trace rings + the supervisor's departure ring, which exist on every multi-process run, recording or not (see `--no-rings`), all drained by one `bagd`; rank-stamped provenance in every record's `reserved`. By default (free-run) each rank records its OWN wall-faithful timeline from a shared epoch; under the `CERULION_EXECUTION_MODE=lockstep` opt-out the recording is quantum-timed (see "Recording a multi-process run" above); the bag's `coordination` stamp and the run directory's `gating` label say which. `--single-process --record` of a graph that is one executor unit (or under the opt-out) takes the single-process wall-faithful path instead; of a graph whose nodes split into several units it records from its one worker process, one rank per unit. Unix-only; requires the live clock. |
| `--no-rings` | Declines this run's per-rank SCHEDULER-TRACE rings. They are provisioned by DEFAULT on every multi-process run so that a Flashback capture of ANY serving graph can be RE-EXECUTED (`cerulion bag play --resim`) rather than only a run somebody decided in advance to record; this is the opt-out for a memory-tight robot. Cost declined: ~40.06 MiB APPARENT per rank (`65_600 + 2^20 × 40` = 42,008,640 B) plus one 106,560 B departure ring; the segment is `ftruncate`d rather than written, so it costs a page at first and converges on the full figure only as the ring fills. It ALSO stops the Flashback window recorder being started for this run: with no trace rings nothing captured could be re-executed, so the run takes NO captures rather than frames-only ones (`CERULION_FLASHBACK=off` is the SEPARATE, orthogonal switch for the state plane + anchors). **Conflicts with `--record`** at parse time: `--record` requires the scheduler trace, because that is what a deterministic re-execution reads. On shapes that mint no ring anyway it is NOT a no-op: a `--single-process` run of a graph that is one executor unit, or a `--time-source external` run, still has its window recorder stopped by it, so the run takes no captures. Each logs at `info` at launch which it was. (`cerulion ros2 attach` and `node run` define no such flag at all.) NOT `--trace-limit`, which caps the IN-MEMORY fire-trace ring above; these are the SHARED-MEMORY rings a recorder drains. |
| `--time-source external` | **Rejected** for multi-process: every worker runs on the real clock (free-run by default, each rank on its own wall-faithful clock, or barrier-gated lockstep under `CERULION_EXECUTION_MODE=lockstep`) and an external time master driving N separate processes is unspecified either way. Drop the flag, or use `--single-process`. |
| `--time-source virtual` | Ignored with a loud warning: multi-process workers always run on the real clock (free-run by default, barrier lockstep under the opt-out). With `--record` it is rejected outright: recording requires the live clock (`--time-source real`, the default). |

## Exit-code contract

| Exit | Meaning |
|---|---|
| `0` | Clean shutdown (Ctrl-C or a clean worker exit → coordinated drain, every worker exits 0), OR a **degraded** `continue` run where at least one worker survived (the degraded summary is logged loudly). |
| `3` | A node returned `NodeError::Fatal` and was stopped. Its worker kept running, exited `3` at the drain with an `Error:` line naming the node, and the supervisor reports the worker group and exits `3` too. A worker exit `3` is a clean exit, never a worker death: the run is not degraded. A failure that fails the run takes precedence (a worker death under `--peer-loss fail`, every worker crashing, a recording failure); a degraded `continue` run with a stopped node still exits `3`. |
| non-zero | Fail-loud: a worker death under `--peer-loss fail`; ALL workers crashed under `continue`; a refused run (validation error, `--time-source external` × multi-process, a `HostDriven` external node on the live path); or an internal supervisor failure. |

Individual **workers** exit `3` after a clean drain when one of their nodes
stopped on `NodeError::Fatal`, and exit `2` when terminally poisoned by a barrier
boundary timeout (a peer stalled/crashed past the ~5s rendezvous deadline),
which is reachable under the `lockstep` opt-out only, since a free-run worker
maps no barrier; the supervisor's drain machinery tolerates and reports
that; it never surfaces as a supervisor success/failure on its own.
