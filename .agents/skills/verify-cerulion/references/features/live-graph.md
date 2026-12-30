# Run a graph and read a topic

## Sub-features

Local graph startup, a launch argument override, and delivery to the printer and a separate subscriber.

## How to get to it (user POV)

From the timer workspace, start the graph with `graph run`. Use `topic list --local` and `topic echo --local` from that same directory.

## Driving it with the CLI

The [shared runner](../../../../../tools/scripts/verify_cerulion.py) starts the timer with `step:=5`. It waits for the printer to receive a value, checks the topic and its schema, and requires four consecutive decoded subscriber values spaced by five. It then stops the graph and requires a clean exit with the topic gone.

Check `graph.log`, `topics-live.log`, `echo.log`, and `topics-after.log`.

## Gotchas

The graph runs in one process. For partition changes, run the affected journey without `--single-process`, capture the worker layout, and check that every worker exits. The local journey cannot qualify remote forwarding.
