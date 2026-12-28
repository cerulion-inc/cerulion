#!/usr/bin/env python3
"""Alternate base/after/published-2.2.0 allocation cost on one runner."""
import os
import statistics
import subprocess
import sys

if len(sys.argv) != 5:
    raise SystemExit("usage: heaphook_alloc_cost.py <bench> <base.so> <after.so> <pub220.so>")

bench, base_so, after_so, pub_so = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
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
    return statistics.median(values), values[0], values[-1]


hooks = [("base", base_so), ("after", after_so), ("pub220", pub_so)]

for mode, size in cases:
    vals = {name: [] for name, _ in hooks}
    for i in range(rounds):
        order = hooks[i % 3 :] + hooks[: i % 3]
        for name, so in order:
            vals[name].append(run(so, mode, size))
    bm, blo, bhi = summarize(vals["base"])
    am, alo, ahi = summarize(vals["after"])
    pm, plo, phi = summarize(vals["pub220"])
    print(
        f"{mode} size={size} rounds={rounds} "
        f"base_median={bm:.2f} base_min={blo:.2f} base_max={bhi:.2f} "
        f"after_median={am:.2f} after_min={alo:.2f} after_max={ahi:.2f} "
        f"pub220_median={pm:.2f} pub220_min={plo:.2f} pub220_max={phi:.2f}"
    )
