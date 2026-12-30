# CLI behavior

- Completion owns stdout from the first statement of `main`. Output bare candidates with empty stderr even under a hostile logging environment. Add a completer or hint for new value arguments; create verbs offer no existing names.
- Keep account lookup in the engine. Offline commands and completion must not fetch account data. Resolve `viz --robot` before starting vizd. Hidden bootstrap dispatches before logging, telemetry, and login.
- Multi-value flags take exact arity: clap flattens repeated values. Check lengths before indexing. Optional-value flags use `require_equals` so a bare flag cannot eat the next positional.
- Put new top-level verbs in `FAMILIES`; check [CLI internals](../../docs/internals/cli.md) and [fleet rules](../../docs/internals/fleet.md).

Run `cargo test -p cerulion_cli --bin cerulion` for parser and wiring tests. Run SHM E2E binaries alone with `-- --test-threads=1`; read the test header and [fixture map](../../docs/internals/cli.md) for cdylib builds.

- Tests that change cwd and home take the file-local mutex and drop it last. Never run bare `cerulion clean`; its sweep is machine-wide even with a private `TMPDIR`.
- Signal proofs require exit code 0. For gateway teardown, also require the gateway's shutdown line. In MP tests, await `deployment live` before signaling. Use the group-aware `ChildGuard` for supervisors, then `finish().assert_clean()`; `Drop` only reports leaks.
