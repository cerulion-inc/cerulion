# Workspace daemon behavior

- Adapt engine verbs; never reimplement them. Bump the protocol when an older client could misread a reply. Keep graph edit refusals structured and preserve the engine diagnostic. See `protocol.rs` for request and error types.
- Hold the write lock across version comparison, engine mutation, and post-hash. Reads do not create the lock and cannot re-enter a write from the same thread. Read the socket-directory rule in `cerulion_hygiene`'s module docs and the [USER_API socket-path cell](../../docs/user-api.md). Do not duplicate it here.
- Only `node.build` streams and cancels on EOF or a failed write. Reap completed connection tasks. Reject an over-long line and close that connection; keep accepting after listener errors.
- Never load node code into the daemon for validation. Inspect in the production child with bounded output and deadline; keep its output channel isolated before loading the library. A descendant holding a pipe must not extend the deadline.

Run `cargo test -p cerulion_wsd` for socket and workspace tests. For production inspector arms, first run `cargo build -p test_node_cdylib -p test_node_params_no_symbol_cdylib` in the test binary's profile. Do not run ignored inspector child arms on their own.
