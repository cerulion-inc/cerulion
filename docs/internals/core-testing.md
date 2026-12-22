# cerulion_core internals: the test map

Every integration test binary under `crates/cerulion_core/tests/`, what it pins, and how to run
it. Companions: `core-transport.md`, `core-scheduler-graph.md`. Code on `main` beats this
document; when a row and the file's own header disagree, the header wins; fix the row.

## Ground rules

- **Never `cargo test --workspace`**: it launches ~100 test programs at once and the
  shared-memory tests can deadlock forever (`#[serial]` protects only within one
  program). Run per crate, and shared-memory binaries individually.
- `cargo test -p cerulion_core` runs binaries one after another, but each binary's tests
  run on parallel threads; that is exactly what the `tt1` rows cannot tolerate.
- CI SHARDS this crate 4 ways on Linux and 3 ways on macOS.
  `./tools/scripts/ci_test_shard.sh cerulion_core <n> <count>` enumerates `tests/*.rs` at
  depth 1 and takes every file whose position is `index mod count`, so a new test file
  joins a shard with nothing to edit, with ONE named exception: the script PINS
  `macro_compile_fail_test` to shard `PINNED_SHARD % count` (2 of 4 on Linux, 2 of 3 on
  macOS) and holds it out of the rotation. The blocking trybuild suite it held is now the
  `node_macro_ui` package, whose tests run in that same shard's nextest invocation
  (`--with node_macro_ui`); the pin keeps every
  other file on the shard the package map was balanced against. `PINNED_TEST` in that
  script is where the bar for adding a second pinned name lives. `--check` proves the
  pin landed where declared, and that the partition is total and disjoint. The script execs
  `cargo nextest run --profile ci` (install: `tools/scripts/install_nextest.sh`). It does
  NOT pass `--test-threads=1`, and the absence is deliberate: nextest gives each test its
  own PROCESS, and what genuinely cannot run beside a sibling is fenced BY NAME in
  `.config/nextest.toml` instead. Every shard (four on Linux, three on macOS) is the
  pre-merge bar; one shard is a targeted smoke check.
- Most binaries here mint a per-test SHM root (`init_for_test` / `generate_isolated_config`
  / `build_for_test`) and share no namespace with anything, so they run in parallel under
  nextest. The `tt1` rows below are the ones that genuinely cannot: under nextest that is
  expressed as membership of a `.config/nextest.toml` fence (the `default-namespace` group
  for binaries touching the default SHM namespace, `threads-required = "num-cpus"` for the
  wall-clock timing gates), not as a flag applied to everything.
- Serial legend:
  - **parallel**: per-test SHM root (`init_for_test` / `build_for_test` /
    `generate_isolated_config()`) or pure; parallel-safe within its own binary.
  - **`#[serial]`**: tests serialize themselves via the `serial_test` dev-dep; safe at
    default threads. `#[serial]` serializes but does NOT order; tests with ordering
    dependencies fold into one `#[test]` body.
  - **tt1**: MUST run alone with `-- --test-threads=1` (global TransportManager
    singleton, exact log-count assertions, or process-global env). Adding the flag to a
    `#[serial]` row is redundant but harmless.
  - **release**: `#![cfg(not(debug_assertions))]`; runs only under `--release`.
  - **hardware-only**: `#[ignore]`'d; run on dedicated hardware with `-- --ignored`.
- Fixture rule: cdylib tests `dlopen` prebuilt fixtures: build the named `-p` crates
  first. After ANY `cerulion_core`/`cerulion_macros` change, rebuild ALL fixtures
  (`cargo build --workspace`): a stale fixture mixes core vintages across the FFI/SHM
  plane and fails arbitrarily (SIGABRT, phantom wiring errors), indistinguishable from
  a real regression. Suspect a stale fixture FIRST.
- Executor/step/drain changes: run EVERY binary that builds a `GraphRuntime` or drives
  `step()` (the whole iceoryx2 e2e set); a hand-curated subset misses regressions.
- libtest DISCARDS stderr from passing tests; degrade/skip lines are invisible without
  `-- --nocapture`.

## Run recipes

```bash
# Default: run a binary by name (parallel and #[serial] rows).
cargo test -p cerulion_core --test <name>

# tt1 rows: the binary alone, single-threaded:
cargo test -p cerulion_core --test <name> -- --test-threads=1

# One CI shard, exactly as CI runs it (execs `cargo nextest run --profile ci`;
# install nextest with tools/scripts/install_nextest.sh):
./tools/scripts/ci_test_shard.sh cerulion_core 0 4

# Release-only latency gates:
cargo test -p cerulion_core --test latency_threshold_test --release -- --test-threads=1
cargo test -p cerulion_core --test graph_latency_test --release -- --test-threads=1

# Trybuild: the blocking suites are their own packages; re-bless after diagnostic edits:
cargo test -p node_macro_ui -p test_node_macro_cdylib
TRYBUILD=overwrite cargo test -p node_macro_ui --test compile_fail
TRYBUILD=overwrite cargo test -p test_node_macro_cdylib --test context_helpers
# The ignored toolchain-fragile groups stay in cerulion_core:
cargo test -p cerulion_core --test macro_compile_fail_test -- --ignored

# After touching notify elision or the live-loop boundary resweep:
cargo test -p cerulion_core --test notify_elision_resweep_iox2_test \
  --test notify_elision_iox2_test -- --test-threads=1

# After touching transport/liveness.rs or the gateway (parallel-safe):
cargo test -p cerulion_core --test topic_liveness_iox2_test
cargo test -p cerulion_core --test gateway_iox2_test

# Test binaries and arms needing another process (detached managers, a shared namespace join,
# `process_groups`) are compiled out under the feature.
# The `local-transport` CI job (also `transport::kind`, zero_alloc_test,
# zero_copy_hot_path_test, gateway_iox2_test). local_transport_test runs first: it
# needs the fixtures built WITHOUT the feature. The job's next step rebuilds
# test_node_macro_cdylib and test_node_raw_ffi_template_cdylib with the feature
# on their core dependency. It reruns the macro load, ABI transport-tag and
# data-flow arms, plus the raw-FFI load and init/tick/shutdown happy path:
cargo build -p test_node_macro_cdylib -p test_node_cdylib
cargo test -p cerulion_core --features local-transport --test local_transport_test -- --test-threads=1

# Hardware-only suites (dedicated Linux hardware unless noted; clean SHM first):
cargo test -p cerulion_core --test shm_footprint_probe -- --ignored
cargo test -p cerulion_core --test shm_guard_madvise_iox2_test -- --ignored --test-threads=1
cargo test -p cerulion_core --test barrier_level_gate_subprocess_iox2_test -- --ignored --nocapture  # any Unix
```

## Fuzz targets

Three fuzz targets live in `crates/cerulion_core/fuzz/fuzz_targets/` (their own workspace,
nightly-only): `fuzz_wire_header` (wire-header deserialization from arbitrary bytes),
`fuzz_parse_graph` (graph YAML from arbitrary input), `fuzz_parse_info_json` (node info
JSON from arbitrary input). The `fuzz-helpers` feature (`crates/cerulion_core/Cargo.toml`, off
by default) exposes the internal helpers the fuzz crate drives.

Use the PINNED nightly (the `PINNED_NIGHTLY` value in `.github/workflows/ci.yml`),
never a stock `+nightly`: current nightlies cannot compile the exact-pinned iceoryx2,
and the failure surfaces as an inscrutable dependency compile error that nothing
connects to the toolchain choice.

```bash
# <pin> = the PINNED_NIGHTLY value in .github/workflows/ci.yml
cd crates/cerulion_core && cargo +<pin> fuzz run fuzz_wire_header -- -max_total_time=30
cd crates/cerulion_core && cargo +<pin> fuzz run fuzz_parse_graph -- -max_total_time=30
cd crates/cerulion_core && cargo +<pin> fuzz run fuzz_parse_info_json -- -max_total_time=30
```

CI runs all three in the `fuzz` job (Linux, `continue-on-error`, non-blocking).

## Test map

### Wire format, codegen, schema

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `wire_test.rs` | Wire-format structures and header validation. | parallel | none |
| `wire_lockstep_test.rs` | Byte-compatibility drift guard between `cerulion_core::wire` and the standalone `cerulion-wire` crate. | parallel | none |
| `codegen_test.rs` | `generate_schema()` emits the SHM-backed types; schema parsing from YAML + `.msg`. | parallel | none |
| `codegen_defaults_compiled_test.rs` | Generated `.msg` constants and string, array and all-zero `Default` impls, and the `<Srv>_Request` / `<Srv>_Response` types of a `.srv`, compile and run: the `codegen_fixture_msgs` crate generates them at build time and this binary reads their values back. | parallel | none |
| `assign_shim_codegen_test.rs` | Codegen-emitted uniform `__cer_assign_<f>` write shims + the write-only diagnostic proxy for variable fields. | parallel | none |
| `fill_from_codegen_test.rs` | `<Name>Shm::fill_from_<f>` cursor bookkeeping, truncation, Err rewind, boundaries (no transport). | parallel | none |
| `fill_from_rewriter_test.rs` | Rewriter no-false-positive coverage: `fill_from` calls + `=` assignment forms preserved. | parallel | none |
| `fill_from_e2e_test.rs` | End-to-end `fill_from` through pub/sub; producer-Err non-publish gate; byte-identical determinism. | tt1 | none |
| `rewriter_var_field_assign_test.rs` | The schema-blind `=` assignment rewriter for variable fields. | parallel | none |
| `variable_schema_fixed_field_test.rs` | Variable-schema fixed fields are direct-access (write into the loaned slot), not setter-mediated. | parallel | none |
| `unaligned_nested_read_test.rs` | Generated readers never panic on bytes at an arbitrary address: a nested `Header` sub-frame at every offset mod 8, a frame copied to every alignment, truncated sources, per-schema `READ_ALIGN` (a 4 mod 8 `LaserScan` header read in place, an `f64` array at 4 mod 8 read from a copy), `read_unaligned` over `PoseArray` elements, and a property test over random and corrupted bytes. | parallel | none |
| `overflow_redirect_test.rs` | Codegen-level spill helper (`ensure_capacity_for`) + accessors (no transport). | parallel | none |
| `variable_alignment_padding_test.rs` | Generated primitive-array writers zero the alignment gap they skip (typed loan, slice set, first push, `fill_from`; 4-byte and 8-byte alignment; zero-length arrays; recycled bytes; spill; capacity refusal; producer failure), against hand-written payload oracles over poisoned buffers (no transport). | parallel | none |
| `overflow_redirect_e2e_test.rs` | Overflow spill round-trip + counter + determinism; overflow-path recovery `info!` + latch re-arm. | parallel | none |
| `max_slice_len_newtype_test.rs` | `MaxSliceLen` newtype boundary contract. | parallel | none |
| `max_slice_len_resolution_test.rs` | 3-tier `max_slice_len` resolution (YAML wins → schema default → global). | parallel | none |
| `max_slice_len_warn_emission_test.rs` | Warn emission across the resolution ladder (traced). | `#[serial]` | none |
| `adaptive_sizing_test.rs` / `adaptive_sizing_iceoryx2_test.rs` / `adaptive_sizing_proptest.rs` | Adaptive `loan_proxy` sizing: unit, iceoryx2-direct, and property-based adversarial coverage. | parallel / tt1 / `#[serial]` | none |
| `buffer_too_small_test.rs` | Proxy-buffer sizing errors + YAML `max_slice_len` parsing. | parallel | none |
| `misaligned_receive_test.rs` | Misaligned payload receive (header read off unaligned buffers, a bytemuck regression). | parallel | none |
| `frame_walker_production_test.rs` | Production-writer ↔ `FrameWalker` cross-check; generated `SCHEMA_HASH` == parser-derived hash. | parallel | none |
| `frame_walker_count_budget_test.rs` | Hostile-count budget via an ALLOCATION oracle (guard is output-equivalent; work is the point). | `#[serial]` | none |
| `wire_gap_frame_test.rs` | rmw borrow-window wire-legality oracle: `PayloadAudit::Frame` accepts the gap frame (page-aligned big field, out-of-declaration-order placement, dead gaps) byte-exact; refuses a nonzero-length entry below `data_floor`; generated accessors slice the same frame; `(0,0)` stays the unwritten idiom. Fixture: `testing::gap_frame`. | parallel | none |
| `chunk_a_bounds_test.rs` | Adversarial wire-frame bounds validation on receive paths. | parallel | none |
| `dynamic_generated_parity_test.rs` | `dynamic::FrameEncoder` bytes == generated `ChannelFloat32`/`Image` writers (published + `Shm` writer payload); `SchemaSet` YAML IR == CLI parser on the example workspaces (`core-dynamic.md`). | parallel (`TestTransport`) | none |
| `dynamic_zero_alloc_test.rs` | No heap allocation after `FrameEncoder::new` (begin/write/finish) or in `FrameView` validation + field access (counting global allocator); `FrameView::new` / `with_layout` parse the header ONCE per frame (`wire::header_parse_count`). | `#[serial]` | none |
| `std_name_collision_test.rs` | Macro emission survives user types shadowing std names. | parallel | none |
| `error_message_test.rs` | Error messages carry actionable context + suggested fixes. | parallel | none |
| `headline_examples_compile_test.rs` | The headline macro examples in `README.md` and `docs/user-api.md` compile as written. | parallel | none |
| `tutorial_yaml_test.rs` | The tutorial's documented graph YAML pinned against drift (doc-oracle test). | parallel | none |

### Transport core (publisher, subscriber, proxies, history)

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `transport_test.rs` | Zero-copy `loan_proxy`/`try_view` round-trip over real iceoryx2. | tt1 | none |
| `output_proxy_test.rs` | Proxy/view round-trips (fixed + variable); commit-time sequence (discarded loan burns none); discard-latch recovery + `output_discard_count` observability (exact log counts). | tt1 | none |
| `zero_alloc_test.rs` | Zero heap allocations on the receive path (unprobed, probed drop_oldest, sample-gated). | `#[serial]` | none |
| `zero_copy_ci_test.rs` | Structural zero-copy verification (payload sizes, round-trip). | `#[serial]` | none |
| `zero_copy_hot_path_test.rs` | Constant init cost + zero-alloc on the publisher (`loan_proxy`) side. | `#[serial]` | none |
| `history_test.rs` | iceoryx2-native late-joiner history delivery; a publisher that asks for history carries the `cerulion.retains` port name, one that asks for none does not, and a dropped one leaves `topic_publisher_retain_marks`; on a floored service a publisher retains its own history (0 and 5 of 16), on a service created deeper without a floor the creator's (16), the same on a second run. | tt1 | none |
| `pump_history_runtime_test.rs` | The runtime drives `pump_history` each live-loop iteration. | `#[serial]` | none |
| `pump_history_e2e_test.rs` | Quiescent publisher delivers retained history to a late joiner, in-process AND cdylib nodes. | `#[serial]` | cdylib fixture (header names it) |
| `pump_history_quiescent_test.rs` | Quiescent-state history behavior over an isolated per-test transport. | parallel | none |
| `deliver_history_failure_test.rs` / `deliver_history_failure_iox2_test.rs` | `deliver_history` fault injection + sent-history event suppression (isolated / singleton backends). | parallel / tt1 | none |
| `overflow_iox2_test.rs` | Overflow re-loan path: history push when a payload outgrows its slot; counter on Drop re-loan failure. | tt1 | none |
| `publisher_pool_sizing_test.rs` | Per-schema slot sizing for typed publisher creation. | parallel | none |
| `publisher_recon_teardown_iox2_test.rs` | Node-side producer-reconciliation teardown log (cdylib-parity, no FFI export); at-most-once with the host harvest; a planning-only build is silent while a never-stepped execution build still reports. | `#[serial]` | none |
| `node_host_abi_test.rs` | Host callback wire delivery and deterministic byte oracles; native lease retirement, spill lifetime, raw ingress recipients, accumulator state/drop events, pointer/error refusals and warmed allocation controls. | parallel (isolated SHM roots) | none |
| `node_plugin_raw_test.rs` | Native and stable raw SDK bytes, clock delivery, state/sink panic and unwired-output refusal parity, default/debug log filters and deferred lease release. | tt1 | `test_node_macro_cdylib`, `test_node_state_panic_cdylib` |
| `stable_node_abi_cross_compiler_test.rs` | Full downstream frame oracles in two identical runs; separate compiler CI builds pinned and stable toolchains. | parallel (isolated SHM roots; serial within libtest) | test_node_stable_abi_cross_compiler |
| `stable_node_retained_output_test.rs` | Retained output loans across a tick preserve data-trigger input maintenance and downstream byte delivery in two identical runs. | `#[serial]` | test_node_cdylib |
| `stable_node_lifecycle_test.rs` | Actual stable init and shutdown panics keep native phase classes and exact diagnostics in two independent runs. | parallel (owned contexts) | test_node_macro_cdylib |
| `upstream_waivers_test.rs` | The expiry guard for the two upstream iceoryx2 waivers this tree carries: both are pinned to the release they describe and fail closed when the lockfile moves off it; the macOS 2034 arms must carry a macOS scoped ignore naming the defect, and must NOT be ignored on any other platform; the 2035 zero-allocation arms must SUBTRACT the known per-loan allocation and keep their original bound rather than widen it. | parallel | none |
| `event_id_ceiling_iox2_test.rs` | Every event service is created with an event-id ceiling sized to the ids the transport mints, not iceoryx2's 255 default (a listener walks one bitset entry per id on every wait); a source walk catches a creation site that omits it. | parallel | none |
| `notify_shortfall_iox2_test.rs` | A notify that reaches fewer listeners than the topic reports is counted and reported; the apparatus arm kills a consumer process to prove the condition is reachable; latch lifecycle through a dead-node sweep. | `#[serial]` (spawns child processes) | none |
| `rmw_graph_registry_iox2_test.rs` | The rmw graph registry over real shared memory: all three registry services stay out of `list_topics` while a writer is live; two writers gather to a hand-written map and settle the same way twice; endpoint counts keep a pair until its last remove, and a pair added after that is seen; a snapshot of two frames arrives whole; a snapshot of 129 frames (more than a reader queue holds) settles with every pair before and after a change, with the interval sends held so each ring causes one send, whole sends drained between rings deliver every part on the third ring and not before, and a send carries 32 parts when two writers are listed; with sixteen writers listed (4 parts a send) the 129-frame snapshot settles in the listing window (idle 600 ms, limit 3 s), which one ring per 20 ms pass with a fixed 600 ms window cannot reach; a peer that never completes a generation keeps the gather past its idle bound and is cut at the limit; two types on one topic come back sorted; a refused name records nothing; a failed open keeps the counts and opens on the next call; hostile frames, and a frame that claims another writer's id, are skipped; a silent peer gives `Incomplete`, and a peer that leaves during a gather stops being required; every reader slot taken is an error; a lone writer settles without a ring; a dropped writer and a killed writer (child process) leave the answer, and the killed one is not waited for; the change watcher wakes on remote add/remove/drop, ignores steady-state republishes, gathers, and solo self-notifies, coalesces bursts, and degrades/recovers cleanly on incompatible change-service config and listener/notifier slot exhaustion. | `#[serial]` (spawns a child process) | none |
| `notify_elision_iox2_test.rs` | The notify-elision self-healing gate (owned-listener counting; foreign attach resumes notifies). | `#[serial]` tt1 | none |
| `notify_elision_resweep_iox2_test.rs` | Live-loop boundary resweep: fires only on outstanding debt + foreign listener; firing spends the debt. | `#[serial]` tt1 | none |
| `data_only_tap_iox2_test.rs` | Listener-less capture tap: event-level zero proof; frame completeness; NON-consuming `has_samples()` (a consuming probe fails it). | `#[serial]` | none |
| `open_only_subscriber_iox2_test.rs` | `create_subscriber_open_only` cannot create services; no-requirements attach; type-skew diagnostics. | parallel | none |
| `pause_runtime_iox2_test.rs` | A paused live `GraphRuntime`: no node steps and the run clock stands still while held; a wall-following clock excludes the paused time; a barrier wait outlasts a pause and only a pause. | parallel | none |
| `drain_owned_test.rs` | The sample-held-beyond-callback recording tap the recorder daemon consumes. | `#[serial]` | none |
| `fifo_consume_iox2_test.rs` | Per-message FIFO consumption for data-trigger inputs: one fire per queued frame, in arrival order: the delivery contract "fire on each message arriving". A burst between fires must not collapse to ONE fire observing only the newest frame. | `#[serial]` | `test_node_macro_data_trigger_cdylib` |
| `consume_latest_iox2_test.rs` | `#[input(trigger, consume = latest)]`: at most one fire per step on the newest queued frame, on both drain disciplines, in a live step and through a cdylib. An unread frame survives a deferral until a newer one arrives. The composition with `drop_oldest`, `block` and `sample(N)`, and the subscriber's hold-and-refill state machine. On the separate drain, a frame published between a step's trigger drain and its read (by a same-level node on the serial pass) fires nothing more, on `drop_oldest`, `block` and `sample(N)`, through closures, an in-process macro node and a cdylib; a scripted body probe pins the carried arrival and the fail-open answer, and the build names an input whose body cannot be probed, including one on an entry whose head ops serve Sync inputs only. Every stable cdylib gets the host-owned body probe, which observes an unread frame and then an empty subscriber after its release; a failed probe logs on its own latch, one per input, so an answering input leaves a failing one latched. An ignored arm measures the carried probe's per-step cost. | `#[serial]` | `test_node_macro_consume_latest_cdylib`, `test_node_sync_op_fail_cdylib` |
| `fifo_burst_within_step_iox2_test.rs` | A data-trigger consumer's THROUGHPUT is not capped at one frame per scheduler step; a queued burst is served WITHIN the step that sees it. | `#[serial]` | `test_node_macro_burst_ctx_cdylib`, `test_node_macro_data_trigger_cdylib` |
| `topic_buffer_sizing_test.rs` | Depth-is-real buffers; topology-derived ceilings; max_subscribers exactness + headroom; single-writer provisioning; degraded-open warns. | parallel | none |
| `ingress_route_depth_iox2_test.rs` | `create_ingress_publisher` provisions a SLICE-AWARE receive-queue depth, and a recorder-style tap really inherits it. | parallel | none |
| `full_queue_send_iox2_test.rs` | A publisher built with `FullQueueSend::Discard` returns from its send at a connected subscriber whose queue is full, on a data service a raw iceoryx2 node created with safe overflow disabled, and the recipient count it returns leaves that subscriber out (ingress publisher, injector and service client arms). Every constructor without the option builds its port with the iceoryx2 config's backpressure strategy, `RetryUntilDelivered` in this config, under which that send waits. | `#[serial]` | none |
| `connected_subscribers_iox2_test.rs` | A sender that waits on its own publisher's connected-subscriber count and then sends once reaches the subscriber it counted: a fresh service client and a fresh ingress injector per round, the subscriber created on a thread at the lowest priority so the host's contention widens the gap, no round loses its frame. The count follows subscribers coming and going, repeats on every run, and reads as the recipients of a send. A TRANSIENT_LOCAL read delivers history early and the `SentHistory` wake still fires. Service availability and count follow servers. | `#[serial]` | none |
| `max_loaned_samples_test.rs` | Publisher loan-budget knob (`publisher_max_loaned_samples`, which the rmw borrow-window publish path raises): default = 2 loans + 3rd refuses `ExceedsMaxLoans` (`loan_proxy` classifies `LoanCapacity`); `Some(4)` = 4 hold + 5th refuses; `Some(0)`/over-cap refused loudly at creation. | parallel | none |
| `cross_graph_collision_iox2_test.rs` | Cross-graph same-topic publishing refused (derived-name, override, degraded arms); incumbent survives. | parallel | none |
| `multi_publisher_iox2_test.rs` | `multi_publisher_topics` opt-in: cross-graph two-publisher flow, block-all cap, per-stream eviction, fail-fasts. | `#[serial]` | none |
| `absolute_source_external_iox2_test.rs` | Absolute `source:` refs + External publisher provisioning (ceiling-only, create-order independent); external-silence warn; override ownership. | parallel | none |
| `per_test_shm_root_test.rs` | The per-test SHM root isolation machinery itself. | parallel | none |
| `android_device_smoke_test.rs` | In-process publish/receive delivers every message in order, and a named POSIX shared-memory object round-trips through `posix_shm` (on Android also through its backing file). Cross-built with `cargo ndk` and run on an Android device with `--test-threads=1`; runs on the host too. | parallel (unique names) | none |
| `context_transport_test.rs` | Every runtime-built `NodeContext` carries the HOST's `TransportManager` (`Arc::ptr_eq`). | `#[serial]` | none |
| `dead_node_cleanup_config_test.rs` | Every `TransportManager` config disables iceoryx2 auto dead-node cleanup (the cdylib same-PID reap hazard). | `#[serial]` | none |
| `open_file_limit_raise_test.rs` | A child process started at a soft `RLIMIT_NOFILE` of 256 builds its transport on the raised limit (the hard limit on Linux, at most 1048576 there, at most 1024 elsewhere); a child whose hard limit equals its soft limit keeps both; a child that first raises as an embedding host (as `rmw_cerulion` and `cerulion_py` do) reaches at most 1024 on every platform, and keeps a soft limit of 4096 it started with. | parallel (spawns child processes, isolated iceoryx2 root) | none |
| `iceoryx2_version_lockstep_test.rs` | iceoryx2 family exact-pinned + single lockfile version (pure file-parse). | parallel | none |
| `shm_footprint_probe.rs` | SHM pools are lazy/demand-paged; oversizing is latency-free (floor/p50/p99). | hardware-only `#[serial]` | none |
| `shm_guard_madvise_iox2_test.rs` | The MADV_NOHUGEPAGE mitigation applies to every pool mapping (Linux smaps proof); every iceoryx2 block carries `nh` and `dc`, including a custom prefix and late subscriber mappings; a real fork child cannot read any of them while shared anonymous memory stays readable; fork and cdylib DONTFORK outcomes reach the arm-time sweep. Linux only. | serial / hardware-only tt1 | none |

### Latches and flood suppression

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `failure_regime_latch_test.rs` | The shared suppression machine: loud/suppressed/decade-ladder decisions, unconditional totals, poisoned-mutex arm, frame-drop reporting layer + field keys. | parallel | none |
| `output_discard_latch_test.rs` | Discard-latch oracle vectors: error → debug(n) → recovery(iff suppressed) → re-arm; unconditional `total_discards`. | parallel | none |
| `drain_latch_test.rs` | Pre-step-drain warn suppression cycle + inversion regressions (pure state machine). | parallel | none |
| `service_test.rs` | Deterministic request-response layer e2e over the one-at-a-time take paths: FIFO order, reply isolation, schema-hash gating, per-client sequence gap/restart diagnostics; flood-latch arms at the production take sites (level-token asserted). | tt1 | none |

### Scheduler, executor, snapshot/hold, backpressure, QoS

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `scheduler_test.rs` | Deterministic scheduler under `VirtualClock`; duration-recording gates; policy rejections. | `#[serial]` | none |
| `graph_test.rs` | YAML graph parsing, validation, runtime stepping. | parallel | none |
| `chain_census_test.rs` | The chain-fusion census: one oracle vector per rule (a trigger edge, one producer, one consumer, one fusable edge per producer, one process, neither `block` nor `sample`, the consumer fires on this frame, one trigger, no rate cap, no block-involved end, no context written at or after the head's level, no latest-value reader of a member's output between the head's level and the member's, the length ceiling), most as a PAIR built from one graph with one declaration changed. Asserts the chains AND the reason recorded for every refused edge, and that the two add up to every consumer edge. | parallel | none |
| `chain_call_identity_test.rs` | Chain calls against the level loop: one graph with three chains, members on levels shared with other nodes, a latest-value context, a latest-value reader of a member's second output, skipped frames and multi-fire steps, run 600 steps queued and with `CERULION_FUSE_CHAINS=1`. The fire trace (node, step, fire time, level, discard bit), the read log and every node's frame stream must match entry for entry, with count floors per node, stream and read input, zero chain calls on the queued run and exactly one per member per step on the called run. A second graph, `src -> mid -> far` with `far` declaring `isolate: true`, is split by the executor-unit derivation into a unit of `src` and `mid` and a unit of `far`, each run as its own runtime over its own subgraph on one shared-memory root: the first unit calls `mid` every step, the second calls nothing, and `far` reads every frame through the queued hop between them, as the queued run of the whole graph does, with every node firing at the same steps and times. A third graph gives a chain member a `consume = latest` trigger input: on the unified drain it is called and fires once per step on the newest frame, checked against `pace`'s fire count, entry for entry with the queued run; on the separate drain, where the step asks the member's body subscriber whether a read finds a frame before it fires it, the chain call is cut at that member and nothing is called. A fourth graph gives a chain member an output topic that `other`, on no chain and at a level between the chain head's and the member's, publishes too: called, the member publishes first, queued, `other` does, which the frames log shows in every step, and a FIFO reader and a `consume = latest` reader of the topic read the same frames in the same order in every step of both runs, because a subscriber reads one publisher's queue at a time, in connection order. With the seam on, each build logs one warning per member a chain is cut at, naming the chain head, the member and the reason (a hand-written member with no trigger policy, so no data-trigger binding; a member on the separate drain), and one line naming the members it calls or saying it calls none and why; with the seam off or unset it logs none of those lines. Under `oracle-mutants`, an inline trace write and a skipped dequeue must both be caught. | serial (the seam is a process environment variable) | none |
| `bounded_view_test.rs` | The scheduler-bounded read of an already-committed frame: a hand-built `Vector3` wire frame is served through the ordinary `InputView` and every field and header value is asserted against the literals the test wrote, never against a second read. Also the refusal classes (undersized, schema mismatch, `total_size` past the frame or below the header), each proving no view is handed out, trailing slot bytes past `total_size` staying unserved, and that serving one frame twice consumes nothing. Pure: no transport, no shared memory. The TYPE-level discipline (a frame cannot escape its scope or cross a thread, a view cannot outlive its serve) is pinned by the `compile_fail` doctests on `transport::bounded_view`, with the rendering in the `#[ignore]`d `tests/ui/type_error/bounded_view_escapes_its_scope.rs`. | parallel | none |
| `config_deny_unknown_fields_test.rs` | Graph-config types reject unknown keys: a typo is a loud parse error, never a silent default; round-trip + rejection oracles per config type. | parallel | none |
| `graph_params_yaml_test.rs` | The `params:` key on a graph YAML node entry: round-trip and rejection oracles for the deny-unknown-fields contract, and the graph-level resolution the runtime runs before any transport resource exists. | parallel | none |
| `node_test.rs` | `ClosureNodeEntry` + `DylibNodeEntry` loading. | parallel | cdylib fixtures (header) |
| `replay_test.rs` | Replay-equivalence (Replay = Live). | parallel | none |
| `replay_with_shutdown_test.rs` | Replay equivalence for graphs using `request_shutdown` + `shutdown` lifecycle methods. | parallel | none |
| `node_context_runtime_test.rs` / `node_context_adversarial_test.rs` | `NodeContext` surface (`env`, `env_str`, `clock`, `request_shutdown`, `ShutdownSignal`, `run_until_shutdown`): smoke + adversarial. | parallel / tt1 | none |
| `e2e_cli_test.rs` | Full user journey: create workspace → add nodes → build → run, through the CLI surface. | tt1 | built workspace |
| `runtime_shutdown_lifecycle_test.rs` / `chunk_j_pass2_test.rs` | `NodeEntry::shutdown()` invoked on every teardown path; plus cases the first file cannot distinguish (explicit shutdown vs `Drop`). | parallel | none |
| `step_zero_alloc_test.rs` | Zero allocations per `step()` at steady state, incl. multi-node and serial-gated levels. | `#[serial]` tt1 | none |
| `accumulate_input_iox2_test.rs` | `#[input(accumulate)]` through the generated tick: two writers on a listed topic, documented order, cap drops and queue evictions as one count and one event, carry-over while a latest-value input has not delivered, one fire per trigger frame, the cap above the multi-publisher ceiling refused at build, a node resumed from captured state serving the same frames and counts, an over-cap restore refused. | `#[serial]` | none |
| `accumulate_set_iox2_test.rs` | `AccumulatorSet` over a hand-built pair: refused foreign-schema frames, a receive fault ending a collect, registration refusals, the event latch while an event is still pending, the overflow regime's loud, repeat and recovery lines, the held-slot read bound. | `#[serial]` tt1, fenced | none |
| `accumulate_zero_alloc_test.rs` | Zero allocations on the accumulate collect, serve and read at steady state (minus the per-loan upstream waiver). | `#[serial]` tt1, fenced | none |
| `cdylib_accumulate_parity_test.rs` | A cdylib accumulate reader receives the same frames as its in-process twin, against a hand oracle; two cdylib runs identical. | `#[serial]` | `test_node_macro_accumulate_cdylib` |
| `rayon_fire_iox2_test.rs` | Within-level parallel fire: parallel==serial==flat byte-identity; panic isolation; decision-order merge (any other merge order fails it). | `#[serial]` | none |
| `rayon_fire_cdylib_serial_test.rs` | A cdylib with non-trigger inputs routes OFF the rayon path (fired serially). | `#[serial]` | `test_node_macro_period_input_cdylib` |
| `fire_threads_env_test.rs` | `CERULION_FIRE_THREADS` bad-value warn; snapshot-loop desync else-arm. | `#[serial]` | none |
| `snapshot_view_iox2_test.rs` | Accounting-once across snapshot vs in-body drains; frozen-slot byte-identical serves; Err-replay-then-live. | `#[serial]` | none |
| `snapshot_wiring_iox2_test.rs` | Fire-gated step-boundary snapshot: frozen prior value vs same-level publish; block excluded / sample included; flat-vs-level byte-identity; trigger-scoped Sync arm. | tt1 | none |
| `non_trigger_hold_iox2_test.rs` | Cross-step HOLD of non-trigger inputs: pre-delivery wait, held watchdog trips, borrow-floor provisioning, held wire-timestamp freshness accessors. | `#[serial]` | none |
| `wire_header_parsed_once_test.rs` | One frame, one header parse, on each of the four read entries that serve a frame. A path that parses the same thirty-two bytes twice gives identical answers and costs only time, so the rule is pinned by a COUNT rather than by a result: each arm resets the test-visible parse tally, publishes one frame, reads it through one entry and asserts the tally is exactly one. All four entries are covered because they differ in who parses and who needs the value after: the callback entry parses in its own loop, the batch entry parses in the delivery guard that the served sequence and the cursor then read from, the typed-view entry parses inside the shared frame checks, and the loaned-take entry parses in its own loop and hands that header to the owned sample it returns. A re-parse restored at a per-path site reds only that entry's arm, which is what proves those paths are independent; the served-cursor recorder is the one site all four share, so a parse restored there reds all four. Each arm also installs a served cursor, which graph wiring installs and a hand-built subscriber does not: without it the recorder returns before it reaches a header and the arms would read the same count on either side of the change. | `#[serial]` | none |
| `receive_drain_policy_walk_test.rs` | Where the listener drain is allowed to run, walked from the transport's own source. The drain runs after a read that REMOVED frames from the queue and nowhere else on a consuming path; `wait_for_message` drains before its wait, which is a different decision and is declared as one. The reason is COST, not safety: on 0.10 a drain of an empty listener is two `recvmsg` calls, two sequentially consistent atomics and a walk of the shared-memory counting bitset, where 0.9.1 was one `recvmsg`, and a call at the head of a read pays that on every receive that finds nothing. So this attributes every drain call site under three spellings, matched anywhere in a line with comments skipped, to its enclosing function, and pins three things: the set of functions allowed to drain at all, the spellings each one may use, and the exact number of sites each one holds. The count is what catches a drain added INSIDE a function that already drains, which attribution by function alone cannot see, and read the other way it catches an exit whose drain is gone. It prints the hits per spelling and the found-against-declared count per function, so a pattern that fires nowhere is visible. | parallel | none |
| `listener_drain_count_test.rs` | WHEN the drain runs, counted, because the drain changes no answer and no behaviour test can see where it runs. Four arms over the test-visible tally, which is bumped in the fallible core every spelling of a drain reaches rather than in the infallible wrapper over it: a read that removed one frame drains exactly once, a read that removed nothing does not drain at all, and the batch path and the loaned take each follow the same rule in both directions within one arm. It claims nothing about an undrained listener costing a publisher anything, which on 0.10 it does not. | `#[serial]` | none |
| `latest_value_input_has_no_listener_test.rs` | What an input that declares no trigger is BUILT with, read from the port set. Two window arms stand up a graph whose consumer reads a topic as a latest value, with a publisher of the test's own on the GRAPH'S transport (never the process singleton, which is a different iceoryx2 namespace), and assert the topic carries exactly two listeners after the traffic, the graph producer's own and the test publisher's own, with none for the input; the elision gate's expected in-process total is asserted as a base and delta beside it, scoped to the armed gate because the kill switch skips all bookkeeping. A port control reads one frame before anything is measured, so the arms cannot pass on a topic the node has no port on. The 0.9.1 observable, a publisher's failed-notify count, is NOT used and the module doc says why: this file measured a tap nobody reads absorbing four thousand publishes on 0.10 with that count never leaving zero. Two refusal arms read the other half, `wait_for_message` naming its refusal on a listenerless subscriber and not refusing on one with a listener. | `#[serial]` | none |
| `backpressure_counters_test.rs` | Pure scheduler backpressure counter registration + visibility. | parallel | none |
| `backpressure_block_iox2_test.rs` | `block` pre-fire defer e2e; a `block` consumer of a mixed topic defers the producer and stays lossless under a flood. | parallel | none |
| `block_slot_release_iox2_test.rs` | Per-consumer `block` slots on a virtual clock: a slow consumer's fire-rate drop, a same-topic `drop_oldest` consumer that never lags, `block_timeout_ms` release (touching only the timed-out slot, and, over a real depth-2 queue on a local word, a consumer that resumes after the release receives every frame published after it, a send that reached no queue restores the forgiven backlog its count clamped and the next frame is delivered, and the drains of forgiven frames report no clip; the drains of a released slot report no clip, and a local word reports the drain of a frame it never counted when the drain finds the queue empty; over the per-set Sync matcher's two slots, a frame the release forgave that the trigger fill or refill or the descent's peek moves into a slot stays forgiven, a skipped forgiven head refilled with a frame published after the release leaves that frame counted, and an errored refill holds nothing, each walk row for row against its hand oracle and twice, and on a cross-process word a refilled head counts as held; a skipped head the queue refills rings the wake word once, at the refill's pop, on a local and a cross-process word, its refill's drain does not reopen the consumer's `block` regime, and a skipped head whose refill fails leaves its slot; on a graph, a single-producer edge is released once and its consumer then receives every frame published after the release; on a word two publishers feed, a FIFO read that finds the queue empty clears the count a release left high), the fatal-stop release, on a topic two producers share too, the graph's `backpressure:` key, the build refusals (a ring of `block` edges, `block` on `network.ingress`, a timeout without `block`, a timeout on a topic with several producers, by its exact text on the single-process build, the planning build and the free-run live build of the whole graph, and a timeout on a consumer input a worker's plan binds to a credit word shared with another process, by its exact text on that worker's build, while a worker whose plan binds another consumer of the topic builds a local input with a timeout, releases that slot once and never forgives the shared word), and the mixed topic's load-time warning (its exact text, once per topic, none on an all-`block` or no-`block` topic, and a worker's plan list in place of its own view). A node library `block` consumer whose tick panics keeps its slot: after one panicked frame every other frame reaches downstream in order with the producer paced, and a node that panics on every frame still paces its producer. The mutant rows under `--features oracle-mutants`. | parallel; the two node library rows `#[serial]` | `test_node_macro_block_panic_cdylib` |
| `backpressure_sample_iox2_test.rs` | `sample(N)` wire-timestamp decimation + counter + determinism. | parallel | none |
| `backpressure_throttle_iox2_test.rs` | Node-level `throttle_ms` producer rate cap, deterministic. | parallel | none |
| `backpressure_event_iox2_test.rs` | `#[on_event]` fires for drop_oldest (wire-seq gap) and block; once-per-regime warns with unconditional counters, all three policies. | parallel | none |
| `overflow_recovery_iox2_test.rs` | drop_oldest recovery is O(1) in overflow magnitude; eviction count exact vs a hand oracle. | `#[serial]` | none |
| `on_event_test.rs` / `on_event_watchdog_test.rs` / `on_event_multi_handler_test.rs` / `on_event_liveliness_test.rs` | `#[on_event]` routing: per-regime fire, watchdog event types, (port,kind) coexistence + declaration-order dispatch, liveliness transitions. | parallel / parallel / parallel / tt1 | none |
| `expect_within_iox2_test.rs` / `promise_within_iox2_test.rs` / `tick_within_iox2_test.rs` | Input watchdog (non-trigger resets on read); output promise anchor; tick budget counter (liveness-only asserts; wall clock). | parallel | none |
| `expect_within_fifo_iox2_test.rs` | An `expect_within_ms` window that lapses on a per-message FIFO trigger input still carrying unconsumed arrivals is BACKLOG, not silence; the watchdog must not report a live producer dead. | `#[serial]` | none |
| `deadline_qos_test.rs` | Deadline QoS counter/event integration. | tt1 | none |
| `trace_merge_test.rs` | Pure k-way cross-process trace merge; duplicate rank is a loud error. | parallel | none |
| `partition_test.rs` / `auto_partition_test.rs` | Pure cross-process partition derivation/validation; cost-aware fusion + baseline. | `#[serial]` (pure) | none |
| `silent_trigger_validation_test.rs` / `sync_attr_1_trigger_warn_test.rs` / `graph_default_policy_warn_test.rs` | Loud-fail/warn guards on silent-never-fire combos, degenerate sync, and the no-policy default warn. | parallel | none |
| `sync_fire_iox2_test.rs` | Trigger-scoped Sync fire semantics: alignment, stale plain input never gates, starved-trigger watchdog. | `#[serial]` | none |
| `sync_per_set_iox2_test.rs` | PER-SET Sync delivery: one fire per COMPLETE aligned set, in set order, each trigger message consumed by at most one set; members are READ into a sink and compared against hand-written tuples, because a fire COUNT cannot see which frames a fire observed. | `#[serial]` | none |
| `sync_per_set_backpressure_iox2_test.rs` | Per-set Sync composed with the input backpressure policies. | `#[serial]` | none |
| `sync_capture_stamp_iox2_test.rs` | Capture-time (`header.stamp`) Sync: generated `PoseStamped` frames whose wire and capture stamps differ fuse the hand-written capture pairs, a publish-time control on the same frames fuses nothing, backwards and undecodable stamps are dropped, counted and flood-latched (one `warn!`, one recovery line), a resumed run drops the same backwards frame as the live run, a run resumed between a capture clock restart and the partner's first new-epoch frame discards the same stale frame and fires the same set as live, two runs agree, and a missing stamp location refuses the build by name. | `#[serial]` | none |
| `sync_capture_stamp_zero_alloc_test.rs` | Capture-time Sync steps allocate exactly as often as publish-time steps on the same stimulus, a run that discards a backwards and an undecodable frame every step allocates exactly as often as the clean run, and the pure stamp decode and head op allocate nothing on their own (thread-scoped counting allocator). | `#[serial]` | none |
| `sync_trigger_wiring_guard_test.rs` | Build-time loud guards for unwired/degenerate/absent sync triggers; anti-tautology clean-build control. | parallel | none |
| `sync_window_period_warn_test.rs` | Build-time sync window period warnings (`sync_window_ms >= slowest_period_ms` and `unbounded_sync` over periodic inputs), safe-window control, two-worker split-graph stamping (fires once on the Sync worker, never on `PlanningOnly` or producer worker), and the reworded runtime UNMATCHABLE discard warning. | parallel | none |
| `macro_sync_threading_test.rs` | Sync policy threads YAML-wired inputs through the policy conversion. | parallel | none |
| `data_trigger_macro_binding_test.rs` | Runtime synthesizes the data-trigger binding from macro-reported trigger fields. | parallel | none |
| `drain_discipline_seam_test.rs` | `CERULION_DRAIN_DISCIPLINE=separate` seam: exact matching, one warn per build, fan-out provisioning desync pin (a count-site desync fails the build), closure eligibility. | `#[serial]` tt1 | none |
| `collapse_no_publish_test.rs` | A collapsed tick must not arm publish on a fixed-schema output. | `#[serial]` tt1 | none |
| `lazy_loan_iox2_test.rs` | Lazy loan-on-first-write: untouched outputs never loan/publish/discard; partial writes still discard loudly; fieldless `emit()`; read-back-after-write. | `#[serial]` tt1 | none |

### External-trigger nodes and the live loop

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `external_fire_iox2_test.rs` | `trigger_external` + `step` fires an External node. | `#[serial]` | none |
| `external_live_fire_iox2_test.rs` | The external fire seam: fd/Blocking/HostDriven sources, wake coalescing, level-trigger refire, launch refusals, wake-storm no-lost-tail, eventfd arm (Linux). | `#[serial]` | none |
| `node_fatal_external_wake_iox2_test.rs` | A fatally stopped `external` node with a hung-up device fd no longer wakes the live wait: the reactor wait and three live steps last their full timeouts, the node never fires again, and its binding is kept for a reset. | `#[serial]` | none |
| `external_gating_replay_iox2_test.rs` | Polled path never queries `external_source()`; sticky aggregated launch refusal; replay firewall (source never touched). | `#[serial]` | none |
| `waitset_fd_source_iox2_test.rs` | Mixed listener + raw-fd wake sources; declaration-order reporting; invalid/stale fd guards (host-side EBADF-abort protection). | `#[serial]` | none |
| `waitset_capacity_test.rs` | WaitSet attachment-capacity guard boundary. | parallel | none |
| `waitset_listener_source_discipline_test.rs` | Source walk: every `WaitSource::Listener` CONSTRUCTED in `crates/cerulion_core/src` takes its listener from a trigger subscriber, an external `Notified` doorbell, or a caller-owned `WakeSource`. Pins the premise that licenses the read path to stop draining the body subscriber's listener under 0.10: a wake source nothing drains keeps its fd readable and the live loop free runs. | parallel | none |
| `waitset_busyspin_test.rs` | The live loop sleeps its heartbeat only when the WaitSet reported nothing (busy-spin guard). | `#[serial]` | none |
| `waitset_reactor_iox2_test.rs` / `waitset_live_loop_iox2_test.rs` / `chunk25b_live_default_iox2_test.rs` | WaitSet reactor wake/dispatch; the live loop seam; live-default behavior. | `#[serial]` | none |
| `wake_set_iox2_test.rs` | Public `WakeSource`/`WakeSet` over real iceoryx2 (data-service-gates-first; fired-index ordering). | `#[serial]` | none |
| `monitor_wait_park_iox2_test.rs` | Park FUNCTIONAL behavior (pure-Period park, doorbell data path, no-data-input degrade); a per-set Sync join keeps the wake for a frame published after its align pass (a test hook publishes it from inside the drain), under the park with no park timeout and under the WaitSet with the wake still pending, and two adjacent joins, or a join one level down declared first, each fire their own set once; CPU-park latency needs park-capable hardware and is not asserted here. | `#[serial]` | none |
| `unified_stale_wake_park_test.rs` | Stale unified-binding events are drained (timeout-paced idle; re-arm still delivers), the free-run regression pin. | `#[serial]` tt1 | none |
| `live_spin_budget_test.rs` | Scheduled spin-then-block receive path budget semantics. | `#[serial]` | none |
| `polled_vs_live_iox2_test.rs` | Replay=Live firewall: polled seam == live seam == hand oracle; parked live seam identical. | `#[serial]` | none |
| `live_gating_clock_iox2_test.rs` | Deterministic-live gating clock: quantum advancement, wall-independent interleave, watch-clock decoupling. | `#[serial]` tt1 | none |
| `live_pace_anchor_iox2_test.rs` | Live wait sizing in the gating domain: exact pre-anchor quantum cap, anchored wait bound, and a handwritten 16-step clock/fire oracle over real live steps; upper rate bound retained without a lower wall-rate floor that changing CPU load can invalidate. Also covers pace slipping, resume anchoring, and wake-schedule determinism. | parallel (per-test roots) | none |
| `live_exact_deadline_iox2_test.rs` | The live loop waits to a Period node's exact deadline, not a 1 ms floor, pinned without the wall clock: on a one-rank lockstep runtime whose gating clock the test moves, a deadline 700 µs ahead is waited for exactly, one closer than 10 µs waits 10 µs, and a passed one keeps the 1 ms poll. A 1 kHz node whose tick takes 300 µs runs live, and every frame past the warm-up is received or counted by the consumer's eviction counter (`backpressure_drop_oldest_count`); on Linux every frame is received. The grid itself is measured in `exact_deadline_grid_latency_test`. | `#[serial]` | none |
| `period_park_iox2_test.rs` | The live loop's period-park (`CERULION_PERIOD_PARK=1`, forced per runtime): a ring from another runtime ends a kernel nap at once (a ring cuts a nap short) and every frame is read in order, with no wait ending on its 2 s timeout; a ring on an input other than the armed one cuts no nap and every frame on it is read in order; a 1 kHz node sleeps between its ticks; with the switch off the period-park never runs; past the start-up catch-up the consumer reads the same frames with the switch on as off. Each arm is judged against the host facts the period-park is gated on (the monitor-wait primitive and the doorbell wake word); elsewhere it asserts the switch did nothing. A build-level arm judges the refusal's wiring with the primitive taken as held: a doorbell-off runtime reading a topic written from outside refuses with `no_data_wake` on every host. | `#[serial]` | none |
| `free_run_ctor_iox2_test.rs` | The free-run switch: the two FREE-RUN build ctors thread the stamped `topic_requirements` union (borrow-5-above-floor oracle, single-process ctors as negative controls); the deterministic sibling derives the LOCAL quantum + installs no participant; `place_gating_epoch` re-phases the `Period` deadline + re-seeds the `promise_within` window (no burst, no phantom miss) and refuses a RealClock build / a lockstep participant / a post-step placement; the RealClock arm's inert `set_gating_follows_wall` warn. Further arms: the wall-following clock is REFUSED on a lockstep participant (OFF accepted; the free-run build accepts ON); a placed epoch yields a hand-oracle fixed-quantum trace (`[E+4ms..E+20ms]`, two runs identical); a placed epoch re-seeds the INPUT watchdog window (the quantum IS the window; zero misses); an epoch ARMED for the live anchor is placed when `run_live` takes the anchor (real `run_live`, zero steps) and by the test seam, is one-shot, is refused at arm time with text naming the arm entry point, is refused after a step, and is warned ONCE when stepped past through the polled seam and at `Drop` when never spent. | parallel (per-test roots) | none |
| `lat_probe_env_test.rs` | Latency-probe env → behaviour wiring over a subprocess. | parallel | none |

### Barriers and multi-process

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `barrier_test.rs` | `BarrierShared` + `MappedBarrier` oracle vectors: lockstep, drop/arrive races, orphan reuse, parking `wait()`, wake word, munmap-during-park safety (hardware-only subset `#[ignore]`'d). | `#[serial]` (hermetic) | none |
| `barrier_level_gate_iox2_test.rs` | The barrier firewall: split contexts merge byte-identical to the monolith; stalled-peer terminal poison; build validation errors. | `#[serial]` | none |
| `mid_level_barrier_iox2_test.rs` | The MID-LEVEL barrier: two period nodes at ONE global level joined by a plain non-trigger input, split across contexts: the one edge the DAG does not model. Owns the ORDERING guarantee; the interleave is fixed by the barrier's own signal, never a sleep. | `#[serial]` | none |
| `barrier_level_gate_subprocess_iox2_test.rs` | The real-subprocess (cross-address-space `MAP_SHARED` + real park) firewall replica; single-child block-timeout-poison anti-tautology. | hardware-only (any Unix) | none |
| `cross_process_pubsub_iox2_test.rs` | Separate publisher and subscriber processes prove that a final publisher event wakes an idle subscriber after earlier notifications are drained. | parallel (per-test isolated root) | none |
| `credit_block_iox2_test.rs` | The cross-process `block` CREDIT WORD end to end: two transport contexts over one SHM root plus one supervisor-created `MappedCredit` page each side opens separately. The producer plateaus at the FOREIGN consumer's depth, the consumer's drain frees credit across the boundary, every committed frame arrives gap-free, and every plan/topology skew is a loud refusal (depth, policy, both role negatives, the rank-stranger skip). Drives ALL THREE multi-process ctors with a NON-EMPTY binding list (the free-run live one, the lockstep barrier one and the free-run record one), so no ctor is inert-shipped. Per-test SHM roots + pid-scoped credit namespaces; 57 arms, 56 `#[serial]` (the odd one out is a pure `MAX_CONSUMER_DEPTH` drift guard). The fed-edge arms pin a replay build that feeds a `block` edge from its recording: its consumer end builds with no credit record, an entry a credit binding also names (mapped or local word) is refused, and two builds with two bad entries refuse with one text; overfilled past its depth, a fed input (latest-value and FIFO trigger) raises no event, counts no eviction and stages the reads its rules give, beside a sibling that keeps its `drop_oldest` probe, a credited twin that stages the same reads and a `drop_oldest` twin that counts the three evictions; the producer end takes a trailing refill below the burst cap; and `run_live` refuses either end before it arms anything. Includes the flow-mode credit producer-park arms: the wake predicate and its was-full gating, the beyond-mask slot's degradation against an in-mask control, and a LOCKSTEP rank holding a barrier participant while credit-blocked at depth, which must return from the live park rather than wedge, and a producer held on a mapped edge for 60 s of steps, which nothing forgives or releases and only the peer's drain frees (a credit binding carries no timeout). The send-window arms pin the count before visibility on all four send paths through `BlockSendHook` (a consumer that pops and records its drain before the producer's publish returns leaves the word at 0, and the producer's gate opens again), the take-back of a send that reached no queue, a send that reached no subscriber keeping its count, the iceoryx2 configuration that makes that take-back exact, the clipped-drain report (once per regime, not once per frame when a writer outside the graph interleaves with the producer, and not closed by reads that find the queue empty), and two runs of the two-consumer window scenario against one hand oracle. With two consumers on two pages, a drain inside the window on both leaves both words at 0 on every send path, a drain on one leaves the other word counting the frame its queue holds, and a send that reached no queue takes its count back on every word to that word's own prior count while a released word stays as it was. | `#[serial]` | none |
| `barrier_park_wake_iox2_test.rs` | Barrier-arrival park wake predicate: liveness, attribution, correctness, no-false-wakes, park-off routing, wake-word arms. | `#[serial]` | none |
| `supervisor_precreate_iox2_test.rs` | Core seams for supervisor-side pre-creation of owned services before worker spawn. | `#[serial]` tt1 | none |
| `precreate_services_iox2_test.rs` | Graph build pre-creates every owned topic service (startup-race close). | parallel | none |
| `reg_channel_iox2_test.rs` | The cross-process runtime-egress registration channel e2e; the per-process writer-slot arithmetic. | parallel | none |
| `egress_scope_iox2_test.rs` | Native producer exclusion and remote admission: local byte-oracle delivery, refused taps and ingress, retained ownership, concurrent admission, namespaces, quotas, service families, child policy and full registration-name attribute identity. | `#[serial]` (process-wide counters) | none |
| `credit_test.rs` | The cross-process block-credit word and its SHM productization `MappedCredit`, over real `MAP_SHARED` POSIX SHM on both shipping platforms (no stub arm on either). Includes the take-back of a count: on a local word it restores the forgiven backlog the count clamped, after another writer moved a mapped word it subtracts one queued frame and stops at 0, and a negative pin shows counting before the send under-counting on a backlog word a second thread drains, the shape graph load refuses. | parallel (self-re-exec subprocess arm, NOT `#[ignore]`'d) | none |
| `doorbell_os_sync_independence_test.rs` | The data doorbell's macOS `os_sync` tier is INDEPENDENT of every sibling plane's kill switch, and `CERULION_DOORBELL_OS_SYNC` is the only one that decides it. The credit plane shipped this exact coupling once, so the doorbell carries the same pin: a gate that asked `barrier::os_sync_active()` instead of its own switch passes every other test in the tree. Each arm re-execs this binary with the env it wants, because every switch is `OnceLock`-cached and one process can observe exactly one combination; the child reports BOTH the availability predicate and the runtime block decision, so a defect at either site fails this test, and every verdict parse fails closed. Arm 1 is an anti-vacuity control (no switch set must read AVAILABLE, else the host has no usable backend and the test skips loudly). macOS-only: the os_sync switch exists only there, and on Linux and Android `wake_word_block_primitive_available` is a compile-time `true` (the futex word has no backend or switch to couple to). | parallel (self-re-exec subprocess arms) | macOS-only (`#![cfg(target_os = "macos")]`) |
| `credit_os_sync_independence_test.rs` | Flow mode: the credit plane's macOS `os_sync` tier is INDEPENDENT of `CERULION_BARRIER_OS_SYNC`. Pins against a coupling: if the availability predicate or `park_wait_credit` itself routes through `barrier::os_sync_active()`, which ANDs in the barrier's switch, disabling the barrier's tier silently disables the credit plane's while `docs/user-api.md` promises independence. Each arm re-execs this binary with the env it wants, because both switches are `OnceLock`-cached and one process can observe exactly one combination; the child reports BOTH the predicate and the runtime park decision, so a defect at either site fails this test. Arm 1 is an anti-vacuity control (no switches set must read AVAILABLE, else the host has no usable backend and the test skips loudly). macOS-only: on Linux the credit word rides a shared futex and the predicate is unconditionally true. | parallel (self-re-exec subprocess arms) | macOS-only (`#![cfg(target_os = "macos")]`) |
| `wedge_alarm_iox2_test.rs` | The wedge alarm's OBSERVABLE half over a real `GraphRuntime`: a node stuck INSIDE a tick stops advancing its progress words while its rank keeps stepping. | parallel | none |
| `wedge_slot_binding_test.rs` | `Scheduler::set_wedge_page` slot binding: the SUPERVISOR owns the node→slot mapping, and a supervisor/worker desync is reported loudly in BOTH directions. | parallel | none |

### Liveliness, liveness, and diagnostics

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `liveliness_sweep_iox2_test.rs` | Graceful-disconnect liveliness transitions across multiple publishers. | `#[serial]` | none |
| `liveliness_crash_iox2_test.rs` | TRUE-crash path: a SIGKILLed forked publisher's lingering port → disconnect event. | `#[serial]` tt1 | none |
| `topic_liveness_iox2_test.rs` | The data-flow liveness observer: dating rule, baselines, cross-clock arms, epoch reset (incl. `a_lull_free_restart_dates_again_within_the_confirmation_window`), budget policy, rate estimate, degradation to UNKNOWN. | parallel | none |
| `gateway_iox2_test.rs` | Gateway plan oracles + demand-driven egress e2e; liveness-over-egress (`*` arms); demand-plane epoch reset (`*`); rate-over-egress (`*`); slot hand-off ordering (reversing release and attach fails it); a restarted gateway's liveness reaching the latched catalog, and the host teardown dropping the earlier run's frames; a later gateway on one manager demanding its own ingress topics through the shared demand set; the rmw borrow-window gap frame forwarded byte-identical. The `TopicBridgeManager` egress posture gate itself (`enable_bridge` / `disable_bridge` / `register_topic`) is unit-tested in `transport/bridge.rs`. | parallel | none |
| `gateway_egress_congestion_iox2_test.rs` | Gateway egress through an in-process TCP proxy that stalls the link: a reliable topic loses no frame; a full reliable send queue refuses loudly and every frame is counted; a best-effort topic drops without the drive pass waiting; an undeclared `send_queue` is as deep as the tap; demand end and LAN close discard queued frames; a stalled link does not stall a topic on another link, whose frames go one at a time, each after the one before it arrived, so its own queue bound cannot decide the result. Each stall stays under zenoh's 5 s `wait_before_close` and asserts it. | timing fence (`threads-required = num-cpus`) | none |
| `local_transport_test.rs` | In-process delivery between threads, deterministic oracle frames, localhost TCP gateway forwarding, cross-process refusal, loader refusal of cdylibs built without the feature (macro and legacy), and the ignored Android serving role. Run with `--features local-transport`. | `#[serial]` tt1 | `test_node_macro_cdylib`, `test_node_cdylib` (built without the feature) |
| `cross_machine_data_plane_harness.rs` | Two-machine data-plane A/B diagnostic (env-driven roles); not run in CI. | hardware-only | none |
| `catalog_query_warn_test.rs` | Loud once-per-robot fallback warn on an undecodable catalog reply. | `#[serial]` | none |
| `node_name_refusal_iox2_test.rs` | An unrepresentable graph identity REFUSES the transport instead of aborting the process, proven at the constructors that really build an iceoryx2 node. | parallel | none |
| `dangling_shm_state_iox2_test.rs` | A stale macOS/FreeBSD `.shm_state` file on the global management segment (one naming absent shared memory, one empty) fails node creation within its `creation_timeout` with `NodeCreation`, registers no node and creates no segment, the same way on every attempt; the singleton returns that error, stays unset, and initializes once the planted file is removed; the `NodeCreation` text names `cerulion clean`. Every arm plants under an isolated prefix with a 20 s watchdog; on the previous fork revision every planted arm spun past it. | `#[serial]` tt1 (installs the singleton); nextest `default-namespace` fence | none |

### Network plane

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `network_test.rs` | Network transport basics over the SHM-backed API. | tt1 | none |
| `network_graph_wiring_test.rs` | `network:` block → `GatewayPlan` derivation; a graph build starts nothing network. | parallel | none |
| `network_quic_carrier_test.rs` | The `quic/` carrier on loopback with a self-signed certificate as its own trust anchor (ECDSA P-256 and Ed25519): a frame arrives, a `best_effort` topic arrives with zenoh's best-effort marker while others stay reliable, a producer built from a graph `network:` block puts each topic at its own `reliability` else `default_reliability` (both directions), a connector trusting a different certificate receives nothing, and a missing `tls` path, a file with no PEM block, or a listener certificate marked `CA:TRUE` fails the session open. | parallel | none |
| `network_team_auth_test.rs` | Team sessions end to end on loopback over `quic/` and `tls/` with test team credentials (`transport::test_ca`): a robot's frames reach a viewer; a viewer's frames never reach a robot while an operator's do, and a robot drops a viewer's put on ingress; demand tokens and `cerulion_q/**` queries reach the robot; a viewer gateway and a robot gateway each pull a topic through the full demand path; another team's leaf never links; a previous-generation leaf fails the data session and gets only the bundle exchange on the bundle session; a leaf a retired CA signed with a current robot name is refused by the data session as listener and as dialer, and admitted only when the retired CA is anchored; a `tcp/`, `udp/...?rel=1;mixed_rel=1` or `#`-config locator, or team credentials together with certificate files, fail the open; no key material appears in the config's `Debug` or serialized forms. | parallel | none |
| `network_ingress_test.rs` | Byte-identical re-injection; schema-mismatch counted-not-delivered; structural loop exclusion; lazy session; teardown release. | `#[serial]` tt1 | none |
| `mirror_origin_test.rs` | Required network identity despite failed robot attribution; consumer-first attach; multiple-owner rollback; local replacement; malformed identity refusals. | per-test SHM | none |
| `network_ingress_e2e_test.rs` | Cross-session producer→gateway→zenoh-TCP→re-inject→subscriber, byte-identical vs hand-stamped headers. | `#[serial]` | none |
| `network_ingress_unregister_test.rs` | Ingress teardown: slot freed, self-ingress cleared, full re-register cycle, loud double-unregister. | `#[serial]` | none |
| `network_yaml_e2e_test.rs` | Config-only cross-machine delivery: two YAML graphs, bit-identical payload through the full chain. | `#[serial]` | none |
| `network_tf_e2e_test.rs` | Worst-case wire shape (variable array of nested-with-strings) crosses the link byte-identical, empty-array edge included. | `#[serial]` | none |
| `network_two_gateway_inversion_e2e_test.rs` / `network_two_gateway_reconcile_e2e_test.rs` | Queryable-inversion demand on a strict connect-only peer link; true two-gateway egress + reconciler delivery. | `#[serial]` | none |
| `network_boot_order_e2e_test.rs` | Two listening gateways with the connect endpoint passed by hand: a demanded topic reaches the consumer byte-identical whichever side dials, the producer or the consumer. | parallel | none |
| `ingress_injection_seam_test.rs` | The zenoh-free local-SHM ingress injection seam (`create_ingress_injector`). | `#[serial]` tt1 | none |
| `ingress_publish_raw_notify_iox2_test.rs` | A raw-ingress publisher wakes foreign consumers from `publish_raw` itself. | `#[serial]` tt1 | none |
| `mirror_provenance_e2e_test.rs` | Mirror-provenance registration over the control service; gather-back attribution. | `#[serial]` | none |
| `run_registry_iox2_test.rs` / `run_lifetime_iox2_test.rs` | The run registry (one record per run, `Live`→`Ending`); run-watcher lifetime binding. | `#[serial]` | none |
| `runs_serve_iox2_test.rs` | The `runs` verb's SERVE side over real iceoryx2: gather `/__cerulion/runs` at serve time in the process hosting the gateway, then read each run's directory. | parallel | none |
| `runs_query_zenoh_e2e_test.rs` | The `runs` verb over a REAL zenoh hop: a serving gateway answering a desk-side GET with a real run directory underneath. | `#[serial]` | none |
| `ingress_build_iox2_test.rs` | The ingress-build PROGRESS channel over real iceoryx2, the WIRE half; the recorder-side policy is oracle-tested in `cerulion_bagd`. | parallel | none |
| `ingress_hash_preflight_test.rs` | `graph validate` must not pass a graph that `graph run` then REFUSES to build: a network `ingress:` topic consumed by a node whose parsed `InputMeta::schema_hash` is the `0` no-declared-schema sentinel. | parallel | `test_node_macro_data_trigger_cdylib`, `test_node_snapshot_fail_cdylib` |

### Trace rings and recording seams

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `shm_ring_test.rs` | SPSC POSIX-SHM ring: wrap/overrun math, torn-commit truncation, corruption rejection, SPSC guard, cross-process child rendezvous. | `#[serial]` (per-test tags) | none |
| `shm_ring_zero_alloc_test.rs` | Wait-free `push` does zero heap allocations (thread-scoped counter, one-body fold). | `#[serial]` | none |
| `shm_ring_backpressure_test.rs` | The ring's `BACKPRESSURE` overrun mode and `ShmRingProducer::resync_after_fork`: changes to a SHIPPED primitive, so the arms pin what must NOT move as much as what must. | parallel | none |
| `trace_ring_hook_test.rs` / `trace_ring_hook_zero_alloc_test.rs` / `trace_ring_parallel_test.rs` | Scheduler → trace-ring hook e2e; recording-ON zero-alloc; parallel-level merge-ring arm. `the_boundary_after_a_due_step_carries_the_reopen_flag` pins the window-head flag: a real runtime's 40-byte STEP_BOUNDARY records carry bit 0 of `global_level` exactly at the step after each due step, the boundary after step 0, which that test's arm, armed from step 0, makes due, included, against hand oracles. | `#[serial]` | none |
| `node_stop_record_iox2_test.rs` | The NODE-STOP trace record (kind 7) at each stop site, against hand-written record streams: a `NodeError::Fatal` return, a tick panic (the poisoned node keeps firing, one stop record), an entry poisoned outside a tick, the consecutive-panic breaker on a bare scheduler, a stop inside a catch-up burst on the serial and the parallel fire path, and two recordings of one run carrying the same stop records. | `#[serial]` | none |
| `fire_tap_graph_test.rs` | A built graph's fire tap: while a reader holds the lease, one record per node tick with the run-topology node index, cause, write mask and the panic, tick-error, fatal-stop, wrote-unknown, wrote-truncated and trigger-ambiguous flags, against hand oracles under a `VirtualClock`. Disarmed or past the lease: no record and no commit-count probe. `install_fire_tap` is idempotent and sets `reports_writes`; arming changes no fire (trace identity); a count probe that panics in a tick is that node's tick panic; one that panics at install reports no writes, is not asked again, and its node keeps ticking. Prints the armed and disarmed cost of 100k relay steps (run that test alone to compare them). | parallel | none |
| `recording_honest_clock_iox2_test.rs` | The replay-grade recording clock model (runtime half). | `#[serial]` tt1 | none |
| `recording_provisioning_iox2_test.rs` | The record-side tap provisioning raise through the real `recorded_topics` build seam. | `#[serial]` | none |
| `publish_trace_integration_test.rs` | The publish trace captures wire-header metadata from real publishes. | parallel | none |
| `received_message_origin_iox2_test.rs` | `ReceivedMessage::origin` names the publisher of every frame on a two-publisher topic, through `wait_for_message` and `try_receive_one`; a hand-built message reads `0`. | parallel (per-test isolated root) | none |
| `read_outcome_capture_iox2_test.rs` | Per-edge READ-OUTCOME capture over real iceoryx2, including the per-site `role_view` arms, and a stopped node's FIFO trigger drain: one more frame after the stop and then nothing, `NoFrame` while its queue is empty, a stop restored with an unconsumed arrival that records nothing, two runs of a restored hold that record one stream, and a refused restore that leaves the input unheld. The window-head arms: `every_sites_first_read_after_a_due_step_carries_its_writer` (five shapes each name their writer again at their first read after a due step: unified with refill, separate, Sync peek, chain call, and a plain-input snapshot on a held frame) and `a_reopen_kept_to_one_node_leaves_every_other_nodes_run_open`. | `#[serial]` | none |
| `read_outcome_cdylib_capture_iox2_test.rs` | Read-outcome capture for a **cdylib** node over a real POSIX-SHM trace ring: the capture sites run inside the cdylib's OWN statically linked copy of `cerulion_core`, which no in-process arm reaches. | `#[serial]` | `test_node_macro_period_input_cdylib` |

### State capture, checkpoints and restore

The checkpoint arc: what a node's state looks like on the wire, who is allowed to capture it,
when, and what a restore refuses. Several rows come in PURE/BEHAVIOURAL pairs: the decision
layer is oracle-tested in-module or in a `*_restore_test`, and the row here is the half that
needs a real `GraphRuntime`, a real SHM mapping or a real `fork(2)` to be observable at all.

| Test file | Pins | Serial | Fixtures |
|---|---|---|---|
| `state_derive_test.rs` | `#[derive(CerulionState)]` end to end: every type derived by the production macro, compiled by rustc, driven against a hand-written byte oracle. | parallel | none |
| `state_derive_max_variants_test.rs` | The 256-variant boundary, COMPILED for real: exactly 256 is accepted, and 256 one-byte tags exhaust `u8`, which makes the derive's invalid-tag arm genuinely unreachable. | parallel | none |
| `node_state_test.rs` | The `#[cerulion_node]` fold-in: a node struct that declares NOTHING is capturable, over exactly its non-port fields, through the production attribute macro. | parallel | none |