# Benchmark verification

- Prove delivery for each leg: publish and received counts agree and per-input drop counters are zero. Separate setup, drain, and period catch-up from loss. `drop_oldest` is a counted latest-wins policy; `block` is lossless.
- Build in release mode and report min, p50, p99, and max. For payload flatness use the low-percentile floor, not the min. A drop-one-highest gate needs two large copy-sensitive sizes. Prove a lucky-low sample is tolerated and an injected per-byte copy fails.
- Spawn `cerulion graph run` as a subprocess. The host and cdylib transport singletons do not rendezvous in-process. Use the same exact iceoryx2 pin for peers and a shared isolated config. Skew can hang with zero delivery; bound each size and suppress log floods.
- Stage benchmark results explicitly. Keep the raw samples needed to recompute every published percentile.

Read [latency methodology](latency/METHODOLOGY.md) and [failure modes](latency/PITFALLS.md) before changing a suite or gate. Run `python3 benches/latency/bench.py smoke` from the repo root for the local smoke gate.
