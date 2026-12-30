# Create and validate a workspace

## Sub-features

Workspace and graph creation, build and validation of declared node ports, and launch argument refusal.

## How to get to it (user POV)

Create a fresh workspace with `workspace create`, then create its graph. For delivery, use the checked-in timer workspace with two Rust node crates and a graph.

## Driving it with the CLI

The [shared runner](../../../../../tools/scripts/verify_cerulion.py) creates a scratch workspace and checks its manifest and graph. It then builds both timer node libraries, confirms the `std_msgs/Int32` connection, and requires an undeclared launch argument to exit 1 with a diagnostic naming the argument.

Check `workspace.log`, `graph-create.log`, `validate.log`, and `refusal.log` in the evidence directory.

## Gotchas

The example has its own lockfile. The runner builds with that lockfile and the same isolated target directory as the CLI. Graph validation checks metadata; use [live delivery](live-graph.md) for frame delivery.
