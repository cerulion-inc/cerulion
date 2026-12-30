# Record and replay a run

## Sub-features

Graph-owned recording, MCAP finalization, bag inventory, and byte-for-byte re-simulation.

## How to get to it (user POV)

Enable a bag with `graph run --record`. Stop gracefully, inspect the file with `bag info`, then re-execute the graph with `bag play --resim all --verify`.

## Driving it with the CLI

The [shared runner](../../../../../tools/scripts/verify_cerulion.py) records the live timer journey. It requires the graph to report finalization, checks that the bag contains timer frames, and requires replay to credit one matching data topic and exit 0.

Check the MCAP, `bag-info.log`, and `replay.log`.

## Gotchas

Use the graph and libraries from the recorded commit. The bag carries the launch override. Re-simulation executes node code; run it only on a hardware-free graph in this journey.
