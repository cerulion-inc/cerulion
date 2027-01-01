# Harness runtime rules

- Preserve the CLI lookup order: override, beside the binary, then the binary's checkout. Never search cwd. The packaged/checkout lookup must reject an untrusted world-writable location. Preserve the `rcp.sh` and `install.sh` markers.
- Packaged installs run from a writable copy under the selected home and never write beside the binary. Keep the CLI, launcher arguments, and launcher test in sync.
- Keep install and run-cell in their own process group with no stdin. Forward termination to that group. Make output absolute before switching directories; do not import the invoking directory. Only MCP may reach sim stdout.
- Treat `measured/` as immutable benchmark input. A source change requires new snapshot IDs. Keep data digest-pinned and fetched/build artifacts untracked. Use Bash 3.2-compatible scripts and standard-library Python tests with no simulator or network.

From the repository root, run `python3 -I -B tools/scripts/run_harness_tests.py`. For CLI changes also run `cargo test -p cerulion_cli_engine --lib harness_cmd` and `cargo test -p cerulion_cli --test login_gate_e2e_test -- --test-threads=1`. For live sim or benchmark verification, use [verify-harness](../.claude/skills/verify-harness/SKILL.md).
