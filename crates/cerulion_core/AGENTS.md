# Core runtime hazards

- Checkpoint per worker; partial Flashback proof never permits replay. Read only via the iceoryx2 queue. In-process fused chains may serve the just-committed frame. Advance sequence at commit, never at loan or discard.
- Exclude producers before creating ports. Keep scope and source leases until mirror or export withdrawal. Do not expose private v2 run IDs or counts via remote inventory. Match RMW marker and port owners. Declared ingress precreates a single writer at consumer capacity; imports require native capacity one.
- Bump `CERULION_ABI_VERSION` for FFI signature or error-meaning changes. Do not feature-gate fields across cdylibs; gate setters. Shared bytes contain offsets, not pointers. Check the stable boundary layout rather than compiler provenance.
- Drain a publisher's own event listener on every notifying path. Drain queues before waiting, never wait on an empty slice, and preserve the doorbell's `SeqCst` fences. macOS iceoryx2 aborts when a WaitSet sees an fd number of 1024 or greater.
- Sync consumes each trigger at most once and fires once per complete aligned set. Preserve in-order consumption and arrived sets. Read `external_source()` at live entry, not polled `step()`. Keep multi-writer REST publication in declaration order.
- Use one exact iceoryx2 pin. Version skew can silently stop delivery. Keep LAN paired by default; open fixtures opt in.

Read [core test map](../../docs/internals/core-testing.md) and resolve fixture prerequisites before running. Rebuild cdylibs after core changes; stale ones can abort. Executor, step, or drain changes need all affected `GraphRuntime` binaries. For frame identity, publish in lockstep and use `try_receive_one`; drain-all keeps only the newest. Tracing tests that use `#[traced_test]` need `no-env-filter`.

Use the relevant internals guide before changing the [transport](../../docs/internals/core-transport.md), [scheduler](../../docs/internals/core-scheduler-graph.md), or [dynamic wire layout](../../docs/internals/core-dynamic.md).
