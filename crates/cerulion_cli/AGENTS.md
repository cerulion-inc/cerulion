# cerulion_cli

Parsing, dispatch and exit codes only. Read `crates/cerulion_cli_engine/AGENTS.md`; behavior lives there.

## Invariants
- `clap_complete::CompleteEnv::with_factory(families::cli_command).complete()` is the FIRST
  statement of `main()` - it owns stdout for a completion invocation. Nothing may print
  before it, and completion output must stay bare candidates with zero stderr bytes
  (pinned by `tests/completions_cli_test.rs` under a hostile logging env).
- Login gate: account/remote only; exhaustive `command_needs_identity` (cli.md §12).
- Serving/ingress: strict & attach gated; permissive degrades to Off.
- Account robot lookup lives in the engine; `--no-network` and completions never fetch it.
  `viz --robot` resolves BEFORE vizd starts. Hidden `bootstrap-robot` dispatches before
  telemetry, logging and the login gate. Paired LAN skip: INFO.
- Multi-value flags use exact `num_args = N`, never a range (clap's Append flattens repeats
  into one Vec). Length guards run BEFORE any positional access.
- Optional-value flags (`--record`, `--run`) use `require_equals`: a bare flag takes its
  default and the following words parse as positionals.
- A `String`-typed path arg completes NOTHING without a `value_hint` (`PathBuf` gets
  `AnyPath`). Every new value arg needs a completer/hint or an inventory entry
  (`src/completion_wiring_tests.rs`); for a path the fix is the hint.
- New top-level verb: a `src/families/` module + a `FAMILIES` entry, not a `Commands` variant (cli.md §14)
- `fleet check` is offline, exempt from telemetry and login. `fleet_check_cli_test` pins model-only v1 and per-unit v2 JSON, human output and exit codes.
- `fleet diff` compares saved local v2 runs offline. `fleet_diff_cli_test` pins changed cases and names, blocked reports (1) and invalid comparisons without reports (2).
- Unverified counts are unknown. Save null, accept historic integers without treating them as evidence, and require an unsigned integer for every other status. A lost reply does not prove no command was sent.
- `fleet prepare` joins protected fixture events to the approved prelaunch plan. Keep raw logs and unapproved fields out of the export. No implicit project approval.
- `fleet seal` is producer-only. Require four independent project-approved CI records, verify closed exports, publish outside both sources without replacement. Never infer approval from the delivery.
- `fleet receive` is read-only. Keep the delivery verdict separate from verified vault selection. Check only immutable public exports, including whole-tree pins, against an independent register. Never follow links or execute evidence. With active paths require the four ordered stages, both build relationships, separate paths and no vault. Report positions only after full verification.
- `fleet verify` is offline. Keep `--release` mutually exclusive with individual evidence paths and require an external CI record. Bind any separate release inventory with `--inventory`. Keep CI requirements separate from the reviewed archive. `fleet_verify_cli_test` pins redaction, job bindings, default and external reports, and exits 0/1/2.
- Only `fleet diff --recovery` adds a third run. Keep receipt claims distinct from device traces and the recovery verdict distinct from candidate coverage.
- `fleet fingerprint` uses the same declared inputs as collection. It must never execute the supplied argv or create a qualification.
- Keep `fleet collector-id` offline and bound to the exact source sent to Python.
- `fleet test` runs only explicit argv after `--`. Keep the collector embedded and isolated, the checker pinned to the same binary, and ROS import paths available to the test. Bound each process group, checkpoint each receipt before reusing its slot and refuse unresolved attempts. Only explicit `--jobs` can overlap independent units. Serialize each unit and append receipts in inventory order. `fleet_test_cli_test` covers concurrency, deadlines and interruption.
- Default an unset or empty `ROS_LOG_DIR` to each attempt's own `ros-logs` directory. Preserve explicit paths and keep nested logs out of resume's attempt count.
- Keep CI IDs and local `--inputs` identities distinct on resume. Stage the final check privately and recheck declared inputs before replacing the aggregate. Pending successes stay unverified in copies. Refuse sibling `.in-progress` markers before and after offline checks.
- Create verbs (`node|graph|schema create`) complete nothing.

## Tests
- `network_gateway_e2e_test`: local switches/egress exclusion, independent open TCP peer, local and allowed delivery.
- Wiring tests are binary-crate unit tests (no lib target): `cargo test -p cerulion_cli --bin cerulion`.
  They move cwd + `HOME` under a file-local mutex declared as the fixture's LAST field (Rust
  drops fields in declaration order).
- Never run a bare `cerulion clean` from a test: the `/tmp/*.shm_state` reclaim is machine wide by
  construction (compile-time directory, no `TMPDIR`), so arms here pass `--report-only` only and the
  destructive proof lives in `cerulion_cli_engine`'s `sweep_dead_nodes_test.rs`
  (`tests/trace_inspect_and_clean_cli_test.rs`).
- `account_offline_dispatch_test` (alone): offline listing and hostile-env completion make
  no account request and no netd spawn, against positive-control sentinels.
- E2E binaries drive the REAL binary; run each `#[serial]` one alone with
  `-- --test-threads=1`. Build fixtures first:
  - `mp_record`, `mp_execution_mode`, `flashback_split_units`, `verifier_budget_cli`, `network_gateway{,_mp}` e2e:
    `cargo build -p test_node_macro_period_cdylib -p test_node_macro_data_trigger_cdylib`;
    `mp_auto_partition`: those two + `..._trigger_block_cdylib`
  - `replay_cli_test`: `period`, `data_trigger`, `period_{perturbed,panic}`, `test_node_nondeterministic_cdylib`.
    `graph_start_order_e2e`: `test_node_start_order_{prod,cons}_cdylib`.
  - `signal_matrix`: `period` only. `credit_death`: + `..._trigger_block_cdylib`.
    `mp_split_pair`: `period` + `period_input`. `mp_consumer_first_spawn`: those two + `data_trigger`.
    `graph_params_e2e`: `period` + `param`. `graph_launch_args*`: `param` + `data_trigger`.

## Gotchas
- Signal tests assert exit code EXACTLY 0 (a signal kill is `code()==None`). Gateway-teardown
  tests also need the gateway's shutdown log line: a reap alone passes kill-on-drop too.
- `mp_support::ChildGuard` has NO public field: `spawn_group_leader` if the child owns a
  subtree, else `single_process`; reap/poll via `wait_bounded`/`try_wait_noting` to note live
  workers; never cache an empty note from t=0. `Drop` only reports leaks: assertions call
  `#[must_use]` `finish().assert_clean()`. The walk checks constructors/bare reaps; await GO
  (`deployment live`) before a kill, else ABORT path.

Reference: docs/internals/cli.md (contracts, completion, verb families, test maps).
