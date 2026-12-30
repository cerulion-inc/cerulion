# Visualization behavior

- Build viz packages explicitly. Reconnects get statics and the blueprint, not historical frames. Keep the Rerun transport fork's instant-only semantics. Re-log statics only when bytes change because the store appends them.
- Pin remote attaches to robot, channel, topic, and schema. Changing source needs detach. Account routes do not fall back to LAN. Hold no map lock over I/O; retire before releasing demands. Control-close only releases events; taps outlive the connection and end on detach, rollback, or shutdown.
- Use a listener on every attach path. Drain before waiting; a wake does not count frames. MarkerArray is a mutation stream. Never coalesce frames or clear absent markers. A new layout signal must join the drain-loop comparison.
- Validate explicit model imports strictly. An absent visual or joint field can default; malformed or non-finite input cannot. Keep statics on fixed joints. Keep only the latest valid pose and reset it on reconnect. Handlers do not read model files. Cancel only routes admitted for the removed model.
- OpenH264 is fetched at runtime, never vendored. Verify its digest before caching. Keep explicit layout above model reflow.

Run `cargo test -p cerulion_viz` and `cargo test -p go2_tf` in parallel-safe lanes. Run vizd with `cargo test -p cerulion_vizd -- --test-threads=1`. Prove composed transforms, not chunk presence. The sink counts chunks, not rows; bound `flush_blocking()` or use distinct entities for exact counts. Check the owned port, never machine-wide absence.

Read [viz internals](../../docs/internals/viz.md) for models, lock order, and the Rerun fork.
