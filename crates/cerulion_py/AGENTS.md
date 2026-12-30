# Python bindings

- Run pytest in one process with unique topics. `connect()` shares the process transport. Keep publishers alive until receivers get their frames; the publisher owns the segment.
- A frame holds a borrowed slot until all views are released. Receive views are read-only, loan views are writable only inside their block. A view that outlives the block causes discard. Describe `to_bytes()` as a copy and `publish(buffer)` as single-copy.
- Keep ergonomic validation in the facade and transport semantics in Rust. Variable arrays take pre-framed bytes on publish. Mutating a schema set must not change a typed publisher's hash.
- Bind `cerulion.msgs` to the current workspace for each node type. Create views through `schemas.message_type`; regenerate built-in stubs through `_stubs.write_builtin_stubs` after renderer or corpus changes.
- Embedded nodes use one interpreter, no Python threads, fork, or signal handlers. Retain escaped views and code metadata for their actual lifetime. Flush deferred releases before Python runs. Keep pointers and Python objects inside the originating boundary.

Use pinned Rust 1.95.0 for this standalone workspace. Build `cerulion_py_fixtures` in release before running pytest outside the checkout with `CERULION_PY_FIXTURE` set to the resulting binary. Run `./scripts/e2e_fresh_venv.sh` when testing the installed wheel. Rebuild `fixtures/pynodes` cdylibs after embedded boundary changes. See [Python examples](../../docs/python.md) and [node ABI internals](../../docs/internals/node-abi.md).
