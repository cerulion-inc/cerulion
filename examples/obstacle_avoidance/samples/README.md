# Sample native Cerulion recording

`obstacle_avoidance.mcap` is a real, finalized native Cerulion deterministic MCAP recording (480 frames across 2 topics, 4.780 s span) of the `obstacle_avoidance` starter graph.

It is not an arbitrary ROS 2 rosbag. Deterministic re-simulation (`cerulion bag play --resim all --verify`) relies on Cerulion's recorded scheduling trace, node state anchors, and wire schema hashes embedded in the MCAP container.

## How it was generated

```bash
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
cerulion bag info path/to/obstacle_avoidance.mcap
cerulion bag play path/to/obstacle_avoidance.mcap --resim all --verify
```

Expected verdict: `replay PASS` (exit 0), with `2/2 topic(s) matched byte-for-byte and were credited`.

Note: if you replay on a different OS or CPU architecture than the recording host (aarch64 macOS), Cerulion prints an advisory host-mismatch warning; the `obstacle_avoidance` graph still replays byte-for-byte.
