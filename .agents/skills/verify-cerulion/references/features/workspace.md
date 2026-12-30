# Create and validate a workspace

## Sub-features

Workspace and graph creation, build and validation of declared node ports, and launch argument refusal.

## How to get to it (user POV)

Create a fresh workspace with `workspace create`, then create its graph. For the timer journey, use the checked-in workspace with two Rust node crates and a graph.

## Driving it with the CLI

In the proof shell, run the creation steps under scratch. Capture their exit codes and these files as evidence.

```bash
(
  cd "$work"
  "$cli" workspace create authoring_probe
  cd authoring_probe
  "$cli" graph create probe --prefix probe
  test -s Cargo.toml
  test -s graphs/probe.yaml
  cat Cargo.toml graphs/probe.yaml
) >"$proof_dir/workspace.log" 2>&1
```

From `$work/examples/basic_timer`, build and validate the two pinned node crates. Keep the target directory from the launch step. The clean graph report must see both node libraries and the `std_msgs/Int32` connection.

```bash
cargo build --locked -p timer -p printer >"$proof_dir/node-build.log" 2>&1
case "$(uname -s)" in
  Darwin) dylib=dylib ;;
  Linux) dylib=so ;;
  *) exit 1 ;;
esac
shasum -a 256 "$CARGO_TARGET_DIR"/debug/lib{timer,printer}."$dylib" >"$proof_dir/nodes.sha256"
"$cli" graph validate basic_timer >"$proof_dir/validate.log" 2>&1
```

For an argument validation change, run `"$cli" graph run basic_timer --network off unknown:=5`. Require nonzero exit and a diagnostic naming `unknown`. Check no timer topic appeared via `"$cli" topic list --local`.

## Gotchas

The example has a separate lockfile. Build from inside it with `--locked`, using the same artifact directory as the CLI. This checks the graph against the node metadata. Use the [live journey](live-graph.md) to prove delivery.
