# Record and replay a run

## Sub-features

Graph-owned recording, MCAP finalization, bag inventory, and byte-for-byte re-simulation.

## How to get to it (user POV)

Enable a bag with `graph run --record`. Stop gracefully, inspect the resulting file with `bag info`, then re-execute the graph with `bag play --resim all --verify`.

## Driving it with the CLI

Follow [live graph delivery](live-graph.md), but export `CERULION_RECORD_DISCOVERY=off` and add `--record="$proof_dir/bags" --record-env none` to the launch. Wait for delivered counts before stopping. Require exit 0 and the `recording written to` line. Use the one MCAP named in the log.

```bash
bags=("$proof_dir"/bags/*.mcap)
test "${#bags[@]}" -eq 1
test -s "${bags[0]}"
bag="${bags[0]}"
"$cli" bag info "$bag" >"$proof_dir/bag-info.log" 2>&1
"$cli" bag play "$bag" --resim all --verify >"$proof_dir/replay.log" 2>&1
```

Require a `/basic_timer/timer/count` channel with frames, replay exit 0, and `replay PASS` crediting the one data topic byte for byte. Keep the bag and both logs.

## Gotchas

Use the graph and node libraries from the recorded commit. The run carries its launch argument; leave `step:=5` out of the replay command. A raw MCAP read, partial playback, or a verdict with zero credited topics cannot prove replay identity. Re-simulation executes the node code. Only use a hardware-free graph for this local journey.
