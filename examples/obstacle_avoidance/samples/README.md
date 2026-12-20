# Sample native Cerulion recording

`obstacle_avoidance.mcap` is a real, finalized native Cerulion deterministic MCAP recording (480 frames across 2 topics, 4.780 s span, 374,113 bytes) of the `obstacle_avoidance` starter graph.

It is not an arbitrary ROS 2 rosbag. Deterministic re-simulation (`cerulion bag play --resim all --verify`) relies on Cerulion's recorded scheduling trace, node state anchors, and wire schema hashes embedded in the MCAP container.

## CLI version note

This recording uses scheduler-trace format version 13 (from `main`). The currently published `v2.1.0` release binary supports up to format version 10 and still requires `cerulion login` for local commands. Build `cerulion_cli` from this checkout (`cargo build --release -p cerulion_cli`) to replay this sample without signing in; both the no-signup local path and version 13 replay ship in the next release.

## How it was generated

```bash
cargo build --release -p cerulion_cli
export PATH="$PWD/target/release:$PATH"
cerulion workspace create safety_demo --starter obstacle_avoidance
cd safety_demo
cerulion node build laser_scanner --release
cerulion node build safety_controller --release
cerulion graph run obstacle_avoidance --release --record --network off
# Stopped with SIGTERM (Ctrl+C) after ~5 seconds so the recorder finalized the bag.
```

## Replay against the starter workspace

From inside a built `safety_demo` workspace created with `cerulion workspace create safety_demo --starter obstacle_avoidance`:

```bash
BAG=../examples/obstacle_avoidance/samples/obstacle_avoidance.mcap
cerulion bag info "$BAG"
cerulion bag play "$BAG" --resim all --verify
```

Expected verdict: `replay PASS` (exit 0), with `2/2 topic(s) matched byte-for-byte and were credited`.

Note: if you replay on a different OS or CPU architecture than the recording host (aarch64 macOS), Cerulion prints an advisory host-mismatch warning; the `obstacle_avoidance` graph still replays byte-for-byte.
