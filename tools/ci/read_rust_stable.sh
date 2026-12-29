#!/usr/bin/env bash
# Print the shared CI Rust channel. Keep command substitution safe for rustup.
set -euo pipefail

pin_file="$(dirname "${BASH_SOURCE[0]}")/rust_stable.txt"
# Hosted macOS still has Bash 3, which does not have mapfile.
{
    IFS= read -r toolchain || [ -n "$toolchain" ]
    if IFS= read -r extra || [ -n "$extra" ]; then
        echo "Expected exactly one Rust channel in $pin_file" >&2
        exit 1
    fi
} < "$pin_file"
if [[ ! $toolchain =~ ^(stable|[0-9]+\.[0-9]+\.[0-9]+)$ ]]; then
    echo "Expected stable or a Rust release version in $pin_file" >&2
    exit 1
fi
printf '%s\n' "$toolchain"
