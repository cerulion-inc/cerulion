# cerulion_cli_engine

Clap delegates; bound helper tests. Writers hold `workspace_lock::WorkspaceLock` (`<root>/.cerulion/workspace.lock`) through check/write: reentrant UNIX flock with wsd; others wait (one warn); no-op elsewhere.
Reads: `acquire_read` creates nothing, refuses same-thread re-entry; all
refuse symlinked `.cerulion`. Only `acquire_and_track_gitignore` edits
tracked `.gitignore` when creating `.cerulion/`; polls use
`acquire_interruptibly(root, interrupted)` -> `AcquireError` (no `From`); per-root; `--workspace` selects COLCON.
Ports: `graph_cmd::stage_declared_node`.
## Rules
- Engine enforces invariants; CLI checks are UX.
- `fleet::check` reads only the named snapshots. Match versions exactly. V1 keys on model and firmware, v2 also requires unit. Preserve inventory order and let any bad job block coverage, including a reused job across units.
- `fleet::diff` shares the checker. Verify both saved identities against the collector's canonical JSON. Read only fixed regular snapshot files, never declared paths or commands.
- Unverified counts are unknown. Save null, accept historic integers without treating them as evidence, and require an unsigned integer for every other status. A lost reply does not prove no command was sent.
- `fleet prepare` joins protected fixture events to the approved prelaunch plan. Keep raw logs and unapproved fields out of the export. No implicit project approval.
- `fleet seal` is producer-only. Require four independent project-approved CI records, verify closed exports, publish outside both sources without replacement. Never infer approval from the delivery.
- `fleet receive` is read-only. Keep the delivery verdict separate from verified vault selection. Check only immutable public exports, including whole-tree pins, against an independent register. Never follow links or execute evidence. With active paths require the four ordered stages, both build relationships, separate paths and no vault. Report positions only after full verification.
- `fleet::verify` shares the v2 snapshot reader. Strict release mode requires a separate CI record, complete inputs and both inventories. Check both the snapshot and any separate inventory against the independent CI digest. Open only pinned public inputs, fixed job members and session reports without following links. Never expose observed values or execute archive code.
- A recovery must verify the baseline build in a distinct run. Join by expected unit, model and firmware. Never turn an unverified command count into evidence of zero commands.
- An unverified unit can have a completed job awaiting validation. Direct operators to inspect the log and reconcile attempts before deciding on another run.
- Sessions: literal argv; network refusal before lookup/spawn.
- Catalogs bind account/key; resolve collisions. Paired skips implicit LAN; Open/locators/scan keep it; diagnose broken pairs. Refresh<=2s, save<=1s; enroll/renew<=2s once/process, existing keys, no browser. Cache debug. Unread catalogs prove no absence; unpaired account keys need login; warn on failed registration.
- Scope precedes ports: off/inert excludes all, strict non-egress. Drop after ports/workers; recorder I/O absolute; output/status keep spelling.
- Paired graph producers need serving_authority; canonical ingress before GO retains pinned demands; refuse schema/QoS/writer mismatches.
- Observers pin source/hash/channel; busy=unknown. Loss re-demands, graph rechecks identity. Epoch errors retain trust and route latches on reconnect.
- Paired starts are quiet; Open warns for every plan using the daemon's posture.
- `account_robot_access`: only netd opens WAN. Probes 4s/500ms per robot, no pair/demand; catalogs 4s, coalesce keys. LAN/account merge only on robot ID AND key. Auth keeps `/v1/me.account_id`; pairing maps via `account_identity::pairing_account_id`. Login checks mapping/challenge/registration/leaf/key before writing; `device-chain.json` commits LAST.
- `node build` uses Cargo's rustc/MSRV, no pin; load checks the frozen boundary, never compiler provenance.
- Android libs: <target>/<triple>/<profile>, then <target>/<profile>; viz refuses before connect/spawn; account TLS: system roots, no JVM.
- Ports/triggers: only `node_metadata::parse_node_metadata`; INFO_END before INFO_START is fatal.
- `topic_cmd.rs` pinned hashes come from `integration_test.rs` hand streams only.
- Completions: no hangs/spawns/network (`run_bounded`, `completions_test`).
- Size ports before acceptance; unverifiable: `CliError::SchemaUnchecked`.
  Un-carryable duplicate bearers refuse.
- Rewrite `node modify` with `syn` spans, never `str::replace`. Raw INFO has PORT_SCHEMAS names and typed wire facts.
- iceoryx2 namespace prefixes must be prefix-free: fixed-length hashes and
  `Config::global_config().clone()`, never `Config::default()`.
- Interrupted waits check running; retry<=MAX_CONSECUTIVE_WAIT_ERRORS, never sleep-retry errors. Foreign SIGINT: child_signals (exec inherits ignore/blocks), self_exe excepted.
- For `templates.rs` changes, regenerate at repo root:
  `cargo run -p cerulion_cli_engine --example dump_raw_ffi_emit > crates/test_fixtures/test_node_raw_ffi_template_cdylib/src/lib.rs`.
## Dependencies
Binary deps: checkout/exact registry pins; checks: cli dossier §11.
## Tests: lib env `test_env::env_lock`
- `ci_test_coverage_test`/`ci_doc_pin_walk_test`: no CI step gated on an
  ungrounded or unmarked (`selection:`) selection, no `# doc-pin:`-less doc
  root; no bash-only construct in a `container:` run step lacking `shell: bash`.
- Serial: `replay_engine_test`, `graph_profile_iox2_test`, `topic_observer_iox2_test`,
  `topic_type_iox2_test` (last 3 share namespace), `account_robot_access_e2e_test` (env);
  `pairing_*_parity_test` JSON oracles match the app byte-for-byte. Build
  `test_node_macro_{period,data_trigger}_cdylib` first.
## Gotchas
- `proc_macro2::Literal::to_string()` keeps `100_000`, `100u64`, `0xff`;
  use `parse_int_literal`/`syn::LitInt::base10_parse`.
- Guard NaN, >2^53 widening and lengths.
`docs/internals/cli.md`: topics/scope/starters/replay/completions/Python (§13)/graph run/profile/partition.
