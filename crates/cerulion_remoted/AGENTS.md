# Remote access invariants

- Gate scope and origin before creating ports; retain tap and mirror leases. Actions check e-stop, then arguments, then scope. E-stop is available to any paired account without a lease and remains available during shutdown.
- Bind proof subjects to the peer TLS key, never a client argument. Verify one pairing proof, including chain, clocks, and revocation. Keep trust keyed by account and device. Persist before binding; fail closed on corrupt or unverifiable state. Use one cloud-access predicate for all planes and verbs.
- Shell and exec require owner and policy. Invalid policy or missing authorization denies. Preserve fail-closed settings and hard-off precedence. Do not overwrite desk keys. Append audit before forwarding; reserve the exit record and bound peer text.
- Work tickets outlive dropped waits. Hold the serving fence until drain and witness end. The parent uses an exclusive fence for idle reap; never unlink it. On Linux, an unreaped leader pins its session ID. Baseline fallback rechecks identity and does not prove containment.
- `cerulion_link` is not cancel-safe. Keep one task per stream; no `select!` around its reads. Update connectd's matching wire contract with remoted. Pairing byte changes use hand vectors; stores migrate or refuse and epochs replace monotonically.
- Metadata cannot start netd or hold leases. Recheck scope and capability after awaits. Imports keep reliable one-writer delivery; mirrors cannot be re-exported. Same-user outbound shares the endpoint but fences authorization before dial; cleanup errors fence control.
- Embedded teleop is paired-only. Synchronize the stop hook with latch changes. Stamp single shots at admission and refuse unsent requests past `SINGLE_SHOT_MAX_AGE`. Keep clear and restart atomically fenced by shutdown.

Run `wire_plane_test` alone with `-- --test-threads=1` for macOS file-descriptor limits. Run loopback tests with bounded awaits. Read [remote-access internals](../../docs/internals/remote-access.md) before changing verbs, wire, trust, pairing, or epochs.
