#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-only
"""Move the previous stable action steps to the local composite without reformatting YAML."""

import argparse
from pathlib import Path
import re


def migrate(source, version):
    action = re.compile(
        r"^(?P<indent> +)(?P<item>- )?uses: dtolnay/rust-toolchain@\S+[^\n]*\n"
        r"(?P<with> +)with:\n"
        r"(?P<pin> +)toolchain: ['\"]?(?:stable|" + re.escape(version) + r")[ '\"]*\n",
        re.MULTILINE,
    )

    def replace(match):
        next_line = source[match.end():].split("\n", 1)[0]
        # Keep with: only when components, targets, or another input follows.
        other_input = re.match(r"^" + match["pin"] + r"\w[\w-]*:", next_line)
        return (
            match["indent"] + (match["item"] or "") + "uses: ./.github/actions/setup-rust\n"
            + (match["with"] + "with:\n" if other_input else "")
        )

    return action.subn(replace, source)


def main():
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--from-version",
        default=(root / "tools/ci/rust_stable.txt").read_text().strip(),
        help="Old literal pin (defaults to the shared pin).",
    )
    args = parser.parse_args()
    for pattern in ("*.yml", "*.yaml"):
        for path in sorted((root / ".github/workflows").glob(pattern)):
            source, changes = migrate(path.read_text(), args.from_version)
            if changes:
                path.write_text(source)
                print(f"{path.name}: moved {changes} stable setup steps")


if __name__ == "__main__":
    main()
