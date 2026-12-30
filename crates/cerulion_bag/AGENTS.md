# MCAP format

- Keep format I/O clock-free. The caller supplies timestamps and flush boundaries; the writer only auto-flushes at the size cap.
- Preserve byte identity for identical call sequences. Initial IDs are sorted, late channel IDs are assigned in registration order. That is a writer guarantee; independent live recordings do not have identical input sequences.
- Copy frames into the chunk arena so the recorder can release its SHM borrow immediately. Write late Schema and Channel records outside the open chunk and commit the tables only after those writes succeed.
- A write error poisons the writer. The only exemption is a chunk `writev` that made zero progress, which lets the recorder salvage. Recover complete chunks from a torn tail and reject corrupt chunk bodies.
- Check format changes with upstream MCAP readback. Run `cargo test -p cerulion_bag` (parallel-safe). See [recording internals](../../docs/internals/recording.md) before changing chunks or coverage.
