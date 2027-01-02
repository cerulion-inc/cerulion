# Cerulion agent guide

## Before you run anything

- Never run `cargo test --workspace`. Shared-memory suites can deadlock across test binaries. Read the affected crate's guide even when only running its tests. Run shared-memory binaries one at a time with `-- --test-threads=1`; build the cdylibs named in each test header first.
- For one core CI shard, run `./tools/scripts/ci_test_shard.sh cerulion_core <shard> 8` on Linux or `./tools/scripts/ci_test_shard.sh cerulion_core <shard> 9` on macOS. See the [core test map](docs/internals/core-testing.md) for serial fences and fixture builds.
- Run `./tools/scripts/verdict.sh --fast` for static gates, `./tools/scripts/verdict.sh` for full verification, or `./tools/scripts/verdict.sh --selftest` for gate fixtures. See [lint rules](lint/rules.json) for debt limits and fixes.
- No hardware-in-the-loop runs in agent sessions. Replay executes node code and can drive hardware. Never run bare `cerulion clean` on a shared host; use `--report-only` for inspection.
- Stop and remove only the processes, device images, browser profiles, and scratch files you created. Record process IDs when you launch them. Keep evidence. After device or browser work, check `adb devices`, `~/.android/avd`, and Chrome processes with `--user-data-dir`. Report other sessions' leftovers with size and age.
- For live acceptance, use [verify-cerulion](.agents/skills/verify-cerulion/SKILL.md) to build the reviewed commit and capture the observed behavior.

## Runtime contracts

- Declare example triggers on the node type.
- Publish and receive with no heap allocations. Justify cold-path exceptions with `// hot-path-alloc-ok: <reason>`. Replay must reproduce the live run byte for byte. Use `VirtualClock` and stable iteration order such as `IndexMap`. Keep wall time and randomness out of execution.
- State is observable without callbacks or log parsing. Use counters and wire stamps. Reuse `FailureRegimeLatch` for repeated hot-path failures. Keep tracing messages constant; put runtime values in fields. Use warn for recoverable failures, info for lifecycle, and debug or trace for ordinary operation.
- Do not fabricate test, benchmark, or report data. Compare tests against independent oracles. Assert downstream delivery; a fire count only proves scheduling. For new behavior cover success, boundaries, adverse inputs, determinism, and refusals. Mutate pure decisions against a committed baseline, never live syscalls or transport. Every mutant must fail a test. See [testing rules](docs/internals/testing-rules.md).
- Treat macro attributes, CLI flags, YAML, environment variables, defaults, and diagnostics as contracts. Update the test or live verification journey for a behavior change in the same PR. Update [user API docs](docs/user-api.md) when user behavior changes. Get independent review of the commit for user API changes, new dependencies, or `unsafe`. Edit generator inputs, never generated files. Use typed crate error enums and map errors to exit codes only at the CLI.

## Delivery and privacy

- Keep files, branch names, and commit messages free of credentials, internal tracker references, private project names, and machine identifiers. Verify the effective Git config before committing. Use the maintainer's GitHub noreply identity for their commits and sign with the configured SSH key. Verify the publishing account with `gh api user`. Preserve human authorship. No generated authorship trailers or session links.
- Read the issue and dependencies before work. Stack on unmerged dependencies. Plan the files, tests, and risks, then make 3 to 5 verified commits for substantial implementation work. Verify each chunk. After each major chunk, review correctness and coverage. Fix severe and actionable findings, then re-read the diff for regressions and inaccurate comments. Push only after both reviews and the docs gate are clean.
- Before merge, verify required checks, affected serial suites, and latency within about 10% of baseline if applicable. A regression blocks merge. Sweep the entire diff for severe findings from one external review of the current head. Fix them together here; file lesser findings separately with an oracle. Re-read all threads after a substantive push. Enqueue when all gates pass, code quality is 5/5, and all threads are resolved, refuted, or filed. Never force-push or rewrite published history without authorization.
- Do not drop a finding or remove a shipped claim without a maintainer ruling. PRs target `main` unless stacked, use the squash title as the commit subject, and explain why. Include what changed, exact verification, latency for runtime changes, migration for breaking changes, and a closing issue on the last line if applicable. Split diffs above about 800 lines into independent changes. In a substantial handoff list unexpected decisions and deferrals with their tradeoffs, or say none serious.

## Shipped surface

- Cite the shipped benchmark package for every published benchmark figure. Copy its precision. Edit quoted literals individually and run the tests that read them.
