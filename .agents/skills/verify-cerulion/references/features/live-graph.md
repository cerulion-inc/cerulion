# Run a graph and read a topic

## Sub-features

Local graph startup, launch argument override, delivery to the printer and a separate local subscriber, and graceful stop.

## How to get to it (user POV)

From the timer workspace, start the graph with `graph run`. Use `topic list --local` and `topic echo --local` from that same directory.

## Driving it with the CLI

Build and validate the [timer libraries](workspace.md) first. Start with an empty local topic list. Choose `timeout` or `gtimeout` for `time_limit`. For the [recording journey](record-replay.md), add its recording flags to the launch line before starting.

```bash
time_limit=timeout
topic=/basic_timer/timer/count
"$cli" topic list --local >"$proof_dir/topics-before.log" 2>&1
if grep -Fq "$topic" "$proof_dir/topics-before.log"; then exit 1; fi
RUST_LOG=info "$cli" graph run basic_timer --single-process --network off step:=5 \
  >"$proof_dir/graph.log" 2>&1 &
graph_pid=$!
printf '%s\n' "$graph_pid" >"$proof_dir/graph.pid"
```

Within 15 seconds, require a `count received` line in `graph.log`. The recorded run prints `starting` before delivery is ready. If the process exits before readiness, record its exit as failure. Then observe values before sending TERM.

```bash
"$cli" topic list --local -t >"$proof_dir/topics-live.log" 2>&1
grep -F "$topic" "$proof_dir/topics-live.log"
echo_status=0
"$time_limit" --signal=TERM --kill-after=5s 3s \
  "$cli" topic echo --local "$topic" >"$proof_dir/echo.log" 2>&1 || echo_status=$?
printf '%s\n' "$echo_status" >"$proof_dir/echo.status"
test "$echo_status" -eq 124
```

Exit 124 means its observation window ended. Require decoded `data:` values and check several consecutive values differ by 5. Require the printer log to show delivered values too. A listed topic or publish counter alone does not prove delivery.

```bash
kill -TERM "$graph_pid"
graph_status=0
wait "$graph_pid" || graph_status=$?
printf '%s\n' "$graph_status" >"$proof_dir/graph.status"
test "$graph_status" -eq 0
"$cli" topic list --local >"$proof_dir/topics-after.log" 2>&1
if grep -Fq "$topic" "$proof_dir/topics-after.log"; then exit 1; fi
```

Require a normal exit with code 0. If shutdown hangs, use your runner's deadline and retain the graph log. Inspect and stop only owned PIDs before removing scratch data.

## Gotchas

This path uses one graph process plus a separate subscriber. For a partition change, repeat the affected journey without `--single-process`, capture the worker layout, and check that every worker exited. A local run cannot qualify remote forwarding.
