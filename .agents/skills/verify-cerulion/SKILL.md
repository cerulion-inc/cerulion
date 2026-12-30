---
name: verify-cerulion
description: Prove Cerulion CLI workspace, live graph delivery, topic inspection, recording, or replay behavior on the exact commit under review.
---

# Verify Cerulion

Produce Exact-Head Proof by driving the real CLI and checking the affected result. Build the CLI and any node libraries from the requested commit. A later commit invalidates the proof. For independent acceptance, run this in a separate review session. Release installs, connected robots, and deployed services need their own proof.

## Launch

Use a dedicated Bash shell on macOS or Linux without Cerulion or Cargo overrides. You need Rust, a C toolchain, `shasum`, and GNU `timeout` (or `gtimeout`). Start in the repository. Record the requested SHA and confirm it is the current head. Stage a copy of the committed sources so dirty files, ignored configs, and existing binaries cannot enter the build.

```bash
set -euo pipefail
repo=$(git rev-parse --show-toplevel)
proof_sha=$(git -C "$repo" rev-parse HEAD)
proof_dir=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-proof.XXXXXX")
work=$(mktemp -d /tmp/cer-proof.XXXXXX)
printf '%s\n' "$proof_dir"
printf '%s\n' "$proof_sha" >"$proof_dir/head.txt"
printf '%s\n' "$work" >"$proof_dir/scratch.txt"
git -C "$repo" archive "$proof_sha" | tar -xf - -C "$work"
cd "$work"
export CARGO_TARGET_DIR="$work/target"
export CARGO_BUILD_BUILD_DIR="$CARGO_TARGET_DIR"
cargo build --locked -p cerulion_cli --bin cerulion >"$proof_dir/build.log" 2>&1
cli="$CARGO_TARGET_DIR/debug/cerulion"
shasum -a 256 "$cli" >"$proof_dir/binary.sha256"
```

Isolate state and disable discovery and telemetry before launching the CLI. Use the same cwd for graph, observer, and replay. The root and prefix isolate iceoryx2's files and named segments respectively.

```bash
export CERULION_HOME="$work/state"
export CERULION_SHM_DIR="$work/shm"
export CERULION_NETWORK=off CERULION_NETD_NETWORK=off CERULION_TELEMETRY=off
unset CERULION_LOGIN_GATE
mkdir -p "$CERULION_HOME" "$CERULION_SHM_DIR"
cd "$work/examples/basic_timer"
mkdir -p config
shm_prefix="proof_${work##*.}_"
printf '[global]\nroot-path = "%s"\nprefix = "%s"\n' \
  "$work/iox2" "$shm_prefix" >config/iceoryx2.toml
```

## Doctor

```bash
"$cli" --version >"$proof_dir/version.txt"
"$cli" doctor --local --check iceoryx2.cwd-config --check limits.open-files --json \
  >"$proof_dir/doctor.json" 2>"$proof_dir/doctor.stderr"
```

Require exit 0 and check that the report names `$work/iox2` and `$shm_prefix`. A cwd-config warning is expected because other directories use another namespace. An unreadable config or a different root is a stop. A version string alone does not bind a build to a commit.

## Drive and capture

Use the [feature map](references/features/README.md). Keep each command, exit status, and observable result under `$proof_dir` with the build log, SHA, and checksum. For live delivery, record a subscriber result. For replay, record the bag inventory and verifier verdict. Report what the journey exercised and which required journeys did not run.

At the end, recheck the head and artifact checksums. If the journey built node libraries, run `shasum -a 256 -c "$proof_dir/nodes.sha256"` too. If the head moved, keep the evidence under its original SHA and rerun for the new head.

```bash
test "$(git -C "$repo" rev-parse HEAD)" = "$proof_sha"
shasum -a 256 -c "$proof_dir/binary.sha256"
```

## Cleanup

Stop and wait for the graph and observers before clearing state. Use the recorded PIDs for your run; never signal by name. On failure, retain logs and any partial bag with the failed verdict. Leave other runs alone and never use a machine-wide `cerulion clean`.

Leave the scratch directory before deleting it. Remove only the `$work` path printed in `scratch.txt`. Keep `$proof_dir` and confirm the proof files still open after cleanup. Keep this output outside Git.
