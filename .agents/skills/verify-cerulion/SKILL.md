---
name: verify-cerulion
description: Prove Cerulion CLI workspace, live graph delivery, topic inspection, recording, or replay behavior on the exact commit under review.
---

# Verify Cerulion

Produce Exact-Head Proof by driving the real CLI and checking the affected result. A later commit invalidates the proof. For independent acceptance, run this in a separate review session. Release installs, connected robots, and deployed services need their own proof.

## Run the timer journey

From the repository root on macOS or Linux, use Python 3.9 or later, Rust, and a C toolchain. Run without Cerulion or Cargo overrides.

```bash
python3 -B tools/scripts/verify_cerulion.py
```

The [runner](../../../tools/scripts/verify_cerulion.py) is also what CI executes. It archives the requested HEAD, builds the CLI and node libraries with the committed lockfiles, and checks the private shared-memory namespace with `doctor`. It runs the [three mapped journeys](references/features/README.md) with networking and telemetry off, checks the commit and artifact hashes again, then removes the scratch tree.

## Read the evidence

The runner prints its evidence directory. Use `--proof-parent DIR` to place it under an existing directory. Read `head.txt`, `commands.log`, `artifacts.sha256`, and the logs for the changed behavior. The MCAP stays with the evidence. A nonzero exit means there is no passing proof.

For behavior outside the timer journey, use the relevant feature reference or product guide. Build the affected artifacts from the commit under review, keep workspace state and transport private, and record the operation, result, and exit status. Keep evidence after stopping and reaping only the processes you started. If HEAD moved, repeat the affected journey at the new SHA.

When a mapped timer behavior changes, update its reference and the shared runner in the same change.
