# Sample native Cerulion recording

`obstacle_avoidance.mcap` is a real, finalized native Cerulion deterministic MCAP recording (480 frames across 2 topics, 4.780 s span, 374,113 bytes) of the `obstacle_avoidance` starter graph.

It is not an arbitrary ROS 2 rosbag. Deterministic re-simulation (`cerulion bag play --resim all --verify`) relies on Cerulion's recorded scheduling trace, node state anchors, and wire schema hashes embedded in the MCAP container.

## CLI version note

The public `v2.2.0` release replays this sample without signing in. On both Ubuntu 24.04 x86_64 and Apple silicon macOS 26.6.2, `cerulion bag play --resim all --verify` printed `replay PASS` and exited 0. This recording uses scheduler-trace format version 13.

## How it was generated

```bash
cargo build --release -p cerulion_cli
export PATH="$PWD/target/release:$PATH"
cerulion workspace create safety_demo --starter obstacle_avoidance
cd safety_demo
cerulion node build laser_scanner --release
cerulion node build safety_controller --release
cerulion graph run obstacle_avoidance --release --record --network off
# Stop it with Ctrl+C after ~5 seconds so the recorder finalizes the bag.
```

## Replay against the starter workspace

From inside a built `safety_demo` workspace created with `cerulion workspace create safety_demo --starter obstacle_avoidance`:

The `BAG` path below is relative to a `safety_demo` workspace created inside a clone of this repository. If your workspace is elsewhere, point `BAG` at your copy of `obstacle_avoidance.mcap`.

```bash
BAG=../examples/obstacle_avoidance/samples/obstacle_avoidance.mcap
cerulion bag info "$BAG"
cerulion bag play "$BAG" --resim all --verify
```

Expected verdict: `replay PASS` (exit 0), with `2/2 topic(s) matched byte-for-byte and were credited`.

Note: this sample was recorded and verified on aarch64 macOS. Replaying on another OS or CPU architecture prints an advisory host-mismatch warning.
