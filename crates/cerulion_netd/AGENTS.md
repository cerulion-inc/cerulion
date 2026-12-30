# Network daemon behavior

- Apply producer scope before probes and ports, even on open LAN. Keep the serving plane and source pinned. Last release retires the mirror and frees its single-writer slot. Socket close counts as a release; do not unlink singleton or serving locks.
- Report unknown during cold convergence or a demand-free busy probe. Reconnect restarts spawn-wait, so convergence uses non-reconnecting queries. Control must wait on both socket and push slot. Do not replace replies when queuing mirror loss.
- Keep Busy retry on the same socket and exact request; preserve the bounded deterministic delays and terminal diagnostic. Report recovery at debug. For protocol defaults that assert a new positive claim, bump the protocol and test the client's version floor.
- Only an explicit, non-loopback, nonzero listen address admits mDNS and standing mode. Network off wins. Validate login or claimed trust before egress. Queries must not spawn remoted.
- Share one WAN controller for manual and account routes. Run `prepare_demand` for every demand. Validate `account:` before key normalization and keep metadata I/O out of registry locks. Retire outbound readers on loss; cleanup errors fence control.
- Reap idle serving only after work, latch, and owed delivery clear. Keep the singleton and exclusive fence through reap. Do lifecycle I/O outside verb locks. Identity and key changes fence the endpoint; expiry gates enrollment, not durable binding.

Build `cerulion_cli` and `cerulion_remoted` before WAN fixtures. Run affected netd tests with `-- --test-threads=1` and check `--no-default-features`. Assert delivery and counters; thread-local tracing does not see plane workers.

Read [network-daemon internals](../../docs/internals/network-daemons.md) and [remote access](../../docs/internals/remote-access.md).
