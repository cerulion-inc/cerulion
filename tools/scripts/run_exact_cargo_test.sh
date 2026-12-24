#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-only
#
# Run a `cargo test` command and fail if the filter matches zero passing tests.
# `cargo test --exact <name>` exits 0 with "running 0 tests" when <name> does
# not exist; wrapping it here turns a stale filter name into a hard failure.

set -euo pipefail

if [[ $# -eq 0 ]]; then
  echo "usage: $0 <cargo test command...>" >&2
  exit 2
fi

log="$(mktemp)"
trap 'rm -f "$log"' EXIT

"$@" | tee "$log"

if ! grep -Eq '^test result: ok\. [1-9][0-9]* passed;' "$log"; then
  echo "error: test command matched zero passing tests: $*" >&2
  exit 1
fi
