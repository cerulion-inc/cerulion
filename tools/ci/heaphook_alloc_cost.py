#!/usr/bin/env python3
"""Alternate before/after allocation cost on one runner."""
import os
import statistics
import subprocess
import sys

bench, before, after = sys.argv[1], sys.argv[2], sys.argv[3]
rounds = 7
cases = [("main", 64), ("main", 4096), ("worker", 64), ("worker", 4096)]

def run(hook, mode, size):
    env = os.environ.copy()
    env.pop("LD_PRELOAD", None)
    if hook:
        env["LD_PRELOAD"] = hook
    out = subprocess.check_output([bench, mode, str(size), "200000"], env=env, text=True)
    for line in out.splitlines():
        if line.startswith("ns_per_pair="):
            return float(line.split("=", 1)[1])
    raise SystemExit("missing ns_per_pair")

def summarize(values):
    values = sorted(values)
    med = statistics.median(values)
    return med, values[0], values[-1]

for mode, size in cases:
    bvals, avals = [], []
    for i in range(rounds):
        if i % 2 == 0:
            bvals.append(run(before, mode, size))
            avals.append(run(after, mode, size))
        else:
            avals.append(run(after, mode, size))
            bvals.append(run(before, mode, size))
    bm, blo, bhi = summarize(bvals)
    am, alo, ahi = summarize(avals)
    print(
        f"{mode} size={size} rounds={rounds} "
        f"before_median={bm:.2f} before_min={blo:.2f} before_max={bhi:.2f} "
        f"after_median={am:.2f} after_min={alo:.2f} after_max={ahi:.2f}"
    )
