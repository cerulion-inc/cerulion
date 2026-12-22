# SPDX-License-Identifier: AGPL-3.0-only
"""Compare a staged inventory with the trusted CI inventory before any job starts."""

import json
from pathlib import Path
import re


def _unique(fields):
    result = dict(fields)
    if len(result) != len(fields):
        raise ValueError("Duplicate JSON field")
    return result


def _requirements(path):
    doc = json.loads(Path(path).read_bytes(), object_pairs_hook=_unique)
    if (not isinstance(doc, dict) or set(doc) != {"version", "pairs"}
            or type(doc["version"]) is not int or doc["version"] != 2
            or not isinstance(doc["pairs"], list) or not doc["pairs"]):
        raise ValueError("Expected a nonempty version 2 fleet inventory")
    result = {}
    for row in doc["pairs"]:
        if not isinstance(row, dict) or set(row) - {"expected_decisions"} != {"unit", "model", "firmware", "expect"}:
            raise ValueError("Invalid fleet requirement")
        key = row["unit"], row["model"], row["firmware"]
        if any(not isinstance(x, str) or not re.fullmatch(r"[A-Za-z0-9_.-]{1,128}", x) for x in key):
            raise ValueError("Invalid unit, model or firmware")
        if key in result or row["expect"] not in ("pass", "refuse"):
            raise ValueError("Repeated or invalid requirement for " + "/".join(key))
        labels = row.get("expected_decisions")
        if "expected_decisions" in row:
            if (row["expect"] != "pass" or not isinstance(labels, list)
                    or not 1 <= len(labels) <= 64
                    or not all(isinstance(v, str) and re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,63}", v)
                               for v in labels)):
                raise ValueError("Invalid expected decisions for " + "/".join(key))
        result[key] = row["expect"] if labels is None else (row["expect"], tuple(labels))
    return result


def check_inventory(approved, staged):
    """Raise on missing, extra or changed expectations. Never infer approval from staged."""
    expected = _requirements(approved)
    actual = _requirements(staged)
    differences = [
        f"{'/'.join(key)}: expected {expected.get(key, 'absent')}, got {actual.get(key, 'absent')}"
        for key in sorted(expected.keys() | actual.keys())
        if expected.get(key) != actual.get(key)
    ]
    if differences:
        raise ValueError("Inventory differs from CI: " + "; ".join(differences))
