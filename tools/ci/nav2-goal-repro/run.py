#!/usr/bin/env python3
"""Run Nav2 action-goal first-reply repro matrix at ~1,000 and ~11,000 iox2 VMAs."""
import argparse
import json
import os
import re
import resource
import statistics
import subprocess
import sys
from pathlib import Path

soft, hard = resource.getrlimit(resource.RLIMIT_NOFILE)
target_nofile = min(hard, 65536)
if target_nofile > soft:
    resource.setrlimit(resource.RLIMIT_NOFILE, (target_nofile, hard))
ULIMIT_N = resource.getrlimit(resource.RLIMIT_NOFILE)[0]


def cpu_load_str() -> str:
    l1, l5, l15 = os.getloadavg()
    return f"loadavg={l1:.2f}/{l5:.2f}/{l15:.2f} cpus={os.cpu_count()}"


def make_env(rmw: str, lib_dir: str | None = None, extra: dict | None = None) -> dict:
    env = os.environ.copy()
    env["RMW_IMPLEMENTATION"] = rmw
    if lib_dir:
        env["LD_LIBRARY_PATH"] = f"{lib_dir}:{env.get('LD_LIBRARY_PATH', '')}"
    if extra:
        env.update(extra)
    return env


def parse_kv(line: str) -> dict:
    return dict(re.findall(r"(\w+)=([^\s]+)", line))


def parse_stderr_records(stderr: str) -> dict:
    recs = {
        "req_sent": [],
        "req_taken": [],
        "resp": [],
        "pub_open": [],
        "pub_fin": [],
        "shm": [],
        "wait_wake": [],
        "pub_created": 0,
        "notify_errs": [],
    }
    for line in stderr.splitlines():
        if "[REPRO_REQ_SENT]" in line:
            recs["req_sent"].append(parse_kv(line))
        elif "[REPRO_REQ_TAKEN]" in line:
            recs["req_taken"].append(parse_kv(line))
        elif "[REPRO_RESP]" in line:
            recs["resp"].append(parse_kv(line))
        elif "[REPRO_PUB_OPEN]" in line:
            recs["pub_open"].append(parse_kv(line))
        elif "[REPRO_PUB_FIN]" in line:
            recs["pub_fin"].append(parse_kv(line))
        elif "[REPRO_SHM]" in line:
            recs["shm"].append(parse_kv(line))
        elif "[REPRO_WAIT_WAKE]" in line:
            recs["wait_wake"].append(parse_kv(line))
        elif "[REPRO_PUB_CREATED]" in line:
            recs["pub_created"] += 1
        elif "[REPRO_NOTIFY_ERR]" in line:
            recs["notify_errs"].append(line)
    return recs


def run_composed(bin_path: str, out_dir: Path, label: str, env: dict,
                 nodes: int, bg_topics: int, clients: int, goals: int,
                 idle_ms: int, repeats: int, expect_timing: bool) -> dict:
    load_before = cpu_load_str()
    trials = []
    for r in range(repeats):
        p = subprocess.run(
            [bin_path, "--mode", "composed", "--nodes", str(nodes),
             "--bg-topics", str(bg_topics), "--clients", str(clients),
             "--goals", str(goals), "--idle-ms", str(idle_ms),
             "--timeout-ms", "5000"],
            env=env, text=True, capture_output=True, timeout=240,
        )
        (out_dir / f"{label}_t{r}.stderr.log").write_text(p.stderr)
        (out_dir / f"{label}_t{r}.stdout.log").write_text(p.stdout)
        if p.returncode != 0:
            raise RuntimeError(f"[{label} t{r}] exited {p.returncode}: {p.stderr[-500:]}")
        meta = {}
        goal_rows = []
        for line in p.stdout.splitlines():
            if line.startswith("META "):
                meta = parse_kv(line)
            elif line.startswith("GOAL "):
                kv = parse_kv(line)
                goal_rows.append({k: int(v) for k, v in kv.items()})
        recs = parse_stderr_records(p.stderr)
        if recs["notify_errs"]:
            raise RuntimeError(f"[{label} t{r}] notify error detected: {recs['notify_errs']}")
        if expect_timing and recs["pub_created"] == 0:
            raise RuntimeError(f"[{label} t{r}] expected [REPRO_PUB_CREATED] marker missing!")
        trials.append({"meta": meta, "goals": goal_rows, "recs": recs, "rc": p.returncode})
    return {
        "label": label,
        "kind": "composed",
        "load_before": load_before,
        "load_after": cpu_load_str(),
        "trials": trials,
    }


def run_first_calls(bin_path: str, out_dir: Path, label: str, env: dict,
                    nodes: int, bg_topics: int, repeats: int) -> dict:
    load_before = cpu_load_str()
    trials = []
    for r in range(repeats):
        p = subprocess.run(
            [bin_path, "--mode", "first-calls", "--nodes", str(nodes),
             "--bg-topics", str(bg_topics), "--timeout-ms", "5000"],
            env=env, text=True, capture_output=True, timeout=240,
        )
        (out_dir / f"{label}_t{r}.stderr.log").write_text(p.stderr)
        (out_dir / f"{label}_t{r}.stdout.log").write_text(p.stdout)
        if p.returncode != 0:
            raise RuntimeError(f"[{label} t{r}] exited {p.returncode}: {p.stderr[-500:]}")
        meta = {}
        calls = {}
        for line in p.stdout.splitlines():
            if line.startswith("META "):
                meta = parse_kv(line)
            elif line.startswith("FIRST_CALL "):
                kv = parse_kv(line)
                calls[kv["kind"]] = kv
        recs = parse_stderr_records(p.stderr)
        if recs["notify_errs"]:
            raise RuntimeError(f"[{label} t{r}] notify error detected: {recs['notify_errs']}")
        trials.append({"meta": meta, "calls": calls, "recs": recs, "rc": p.returncode})
    return {
        "label": label,
        "kind": "first-calls",
        "load_before": load_before,
        "load_after": cpu_load_str(),
        "trials": trials,
    }


def med_max(vals: list[int]) -> tuple[int, int]:
    if not vals:
        return (0, 0)
    return (int(statistics.median(vals)), max(vals))


def summarize_composed(res: dict) -> dict:
    g1_all, g1_proc_first, later_rtts = [], [], []
    over_20ms = 0
    never_ok = 0
    vmas_l, fds_l = [], []
    split_keys = [
        "open_svc_us", "data_pub_us", "notifier_us", "listener_us",
        "pub_create_us", "read_maps_us", "parse_us", "nohuge_us",
        "dontfork_us", "madvise_call_us", "write_us", "notify_us",
        "total_resp_us", "cli_wake_us", "srv_wake_us",
    ]
    split = {k: [] for k in split_keys}
    wake_counts = {"svc": {}, "cli": {}}
    slow_goals = []

    for ti, t in enumerate(res["trials"]):
        recs = t["recs"]
        for w in recs["wait_wake"]:
            role = w.get("role", "")
            src = w.get("wake", "unk")
            if role in wake_counts:
                wake_counts[role][src] = wake_counts[role].get(src, 0) + 1

        # Collect all lazy first replies in this trial
        for lr in [x for x in recs["resp"] if x.get("lazy") == "1"]:
            split["write_us"].append(int(lr["write_us"]))
            split["notify_us"].append(int(lr["notify_us"]))
            split["total_resp_us"].append(int(lr["total_us"]))
            resp_ns = int(lr["mono_ns"])
            cli_wakes = [int(w["mono_ns"]) for w in recs["wait_wake"]
                         if w.get("role") == "cli" and int(w["mono_ns"]) >= resp_ns]
            if cli_wakes:
                split["cli_wake_us"].append((cli_wakes[0] - resp_ns) // 1000)

        for po in recs["pub_open"]:
            if "send_goal/reply/" in po.get("topic", ""):
                split["open_svc_us"].append(int(po["open_svc_us"]))
        for pf in recs["pub_fin"]:
            if "send_goal/reply/" in pf.get("topic", ""):
                for k in ["data_pub_us", "notifier_us", "listener_us", "pub_create_us", "madvise_call_us"]:
                    if k in pf:
                        split[k].append(int(pf[k]))
        for sh in recs["shm"]:
            for k in ["read_maps_us", "parse_us", "nohuge_us", "dontfork_us"]:
                if k in sh:
                    split[k].append(int(sh[k]))
        if recs["req_sent"]:
            req_ns = int(recs["req_sent"][0]["mono_ns"])
            srv_wakes = [int(w["mono_ns"]) for w in recs["wait_wake"]
                         if w.get("role") == "svc" and int(w["mono_ns"]) >= req_ns]
            if srv_wakes:
                split["srv_wake_us"].append((srv_wakes[0] - req_ns) // 1000)

        for g in t["goals"]:
            if g.get("vmas"):
                vmas_l.append(g["vmas"])
            if g.get("fds"):
                fds_l.append(g["fds"])
            if g["ok"] == 0:
                never_ok += 1
            if g["g"] == 1:
                g1_all.append(g["rtt_us"])
                if g.get("c", 1) == 1:
                    g1_proc_first.append(g["rtt_us"])
                if g["rtt_us"] > 20000:
                    over_20ms += 1
                    slow_goals.append({"trial": ti, "c": g.get("c", 1), "rtt_us": g["rtt_us"]})
            else:
                later_rtts.append(g["rtt_us"])

    return {
        "label": res["label"],
        "n_first": len(g1_all),
        "vmas": int(statistics.median(vmas_l)) if vmas_l else 0,
        "fds": int(statistics.median(fds_l)) if fds_l else 0,
        "g1_med_us": med_max(g1_all)[0],
        "g1_max_us": med_max(g1_all)[1],
        "g1_proc_med_max": med_max(g1_proc_first),
        "later_med_us": med_max(later_rtts)[0],
        "later_max_us": med_max(later_rtts)[1],
        "over_20ms": over_20ms,
        "never_ok": never_ok,
        "split_med_max": {k: med_max(v) for k, v in split.items() if v},
        "wake_counts": wake_counts,
        "slow_goals_count": len(slow_goals),
        "load_before": res["load_before"],
        "load_after": res["load_after"],
    }


def summarize_first_calls(res: dict) -> dict:
    vmas_l, fds_l = [], []
    create_pub, first_pub_call, first_pub_deliv, first_req_send, first_req_rtt = [], [], [], [], []
    for t in res["trials"]:
        if "vmas" in t["meta"]:
            vmas_l.append(int(t["meta"]["vmas"]))
        if "fds" in t["meta"]:
            fds_l.append(int(t["meta"]["fds"]))
        c = t["calls"]
        if "create_publisher" in c:
            create_pub.append(int(c["create_publisher"]["dur_us"]))
        if "first_publish" in c:
            first_pub_call.append(int(c["first_publish"]["call_us"]))
            first_pub_deliv.append(int(c["first_publish"]["deliver_us"]))
        if "first_request" in c:
            first_req_send.append(int(c["first_request"]["send_us"]))
            first_req_rtt.append(int(c["first_request"]["rtt_us"]))
    return {
        "label": res["label"],
        "n": len(res["trials"]),
        "vmas": int(statistics.median(vmas_l)) if vmas_l else 0,
        "fds": int(statistics.median(fds_l)) if fds_l else 0,
        "create_publisher_us": med_max(create_pub),
        "first_publish_call_us": med_max(first_pub_call),
        "first_publish_deliver_us": med_max(first_pub_deliv),
        "first_request_send_us": med_max(first_req_send),
        "first_request_rtt_us": med_max(first_req_rtt),
        "load_before": res["load_before"],
        "load_after": res["load_after"],
    }


def require_lib(path_str: str, name: str) -> str:
    p = Path(path_str) / "librmw_cerulion.so" if path_str else Path("")
    if not path_str or not p.is_file():
        raise RuntimeError(f"REQUIRED library missing for {name}: {p}")
    return path_str


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bin_path")
    ap.add_argument("out_dir")
    ap.add_argument("--suite", choices=["11k", "1k-first", "smoke"], default="11k")
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    ros_distro = os.environ.get("ROS_DISTRO", "unknown")
    main_lib = os.environ.get("CERULION_MAIN_LIB", "")
    v220_inst_lib = os.environ.get("CERULION_V220_INST_LIB", "")
    v220_pub_lib = os.environ.get("CERULION_V220_PUB_LIB", "")

    print(f"=== Nav2 Goal-Timeout Repro suite={args.suite} distro={ros_distro} ulimit_n={ULIMIT_N} {cpu_load_str()} ===", flush=True)

    results_composed = []
    results_first = []
    not_run = []

    if args.suite == "smoke":
        r = run_composed(args.bin_path, out_dir, "fastdds_smoke", make_env("rmw_fastrtps_cpp"),
                         nodes=3, bg_topics=2, clients=2, goals=2, idle_ms=0, repeats=2, expect_timing=False)
        results_composed.append(summarize_composed(r))
        rf = run_first_calls(args.bin_path, out_dir, "first_calls_fastdds_smoke", make_env("rmw_fastrtps_cpp"),
                             nodes=3, bg_topics=2, repeats=2)
        results_first.append(summarize_first_calls(rf))
    elif args.suite == "11k":
        require_lib(main_lib, "CERULION_MAIN_LIB")
        require_lib(v220_inst_lib, "CERULION_V220_INST_LIB")

        # 20 fresh processes x 5 fresh clients = 100 fresh first replies at ~11,000 iox2 VMAs
        r = run_composed(args.bin_path, out_dir, "cer_main_11k",
                         make_env("rmw_cerulion", main_lib, {"CERULION_REPRO_TIMING": "1"}),
                         nodes=13, bg_topics=28, clients=5, goals=2, idle_ms=0, repeats=20, expect_timing=True)
        results_composed.append(summarize_composed(r))

        # skip_madvise at ~11,000 VMAs with SAME 100 fresh first replies (20x5)
        r = run_composed(args.bin_path, out_dir, "cer_main_11k_skip_madvise",
                         make_env("rmw_cerulion", main_lib, {"CERULION_REPRO_TIMING": "1", "CERULION_REPRO_SKIP_MADVISE": "1"}),
                         nodes=13, bg_topics=28, clients=5, goals=2, idle_ms=0, repeats=20, expect_timing=True)
        results_composed.append(summarize_composed(r))

        # Timing-overhead check without CERULION_REPRO_TIMING (5x5 = 25 fresh first replies)
        r = run_composed(args.bin_path, out_dir, "cer_main_11k_notiming",
                         make_env("rmw_cerulion", main_lib),
                         nodes=13, bg_topics=28, clients=5, goals=2, idle_ms=0, repeats=5, expect_timing=False)
        results_composed.append(summarize_composed(r))

        # Patched v2.2.0 at ~11,000 VMAs (20x5 = 100 fresh first replies)
        r = run_composed(args.bin_path, out_dir, "cer_220_inst_11k",
                         make_env("rmw_cerulion", v220_inst_lib, {"CERULION_REPRO_TIMING": "1"}),
                         nodes=13, bg_topics=28, clients=5, goals=2, idle_ms=0, repeats=20, expect_timing=True)
        results_composed.append(summarize_composed(r))

        # Public uninstrumented v2.2.0 (if staged for this distro; otherwise explicit NOT RUN)
        if v220_pub_lib and (Path(v220_pub_lib) / "librmw_cerulion.so").is_file():
            r = run_composed(args.bin_path, out_dir, "cer_220_pub_11k",
                             make_env("rmw_cerulion", v220_pub_lib),
                             nodes=13, bg_topics=28, clients=5, goals=2, idle_ms=0, repeats=5, expect_timing=False)
            results_composed.append(summarize_composed(r))
        else:
            not_run.append(f"cer_220_pub_11k: NOT RUN (public 2.2.0 librmw_cerulion.so not available for {ros_distro})")

        # Fast DDS control at ~11k equivalent topology
        r = run_composed(args.bin_path, out_dir, "fastdds_11k",
                         make_env("rmw_fastrtps_cpp"),
                         nodes=13, bg_topics=28, clients=5, goals=2, idle_ms=0, repeats=5, expect_timing=False)
        results_composed.append(summarize_composed(r))

    elif args.suite == "1k-first":
        require_lib(main_lib, "CERULION_MAIN_LIB")
        require_lib(v220_inst_lib, "CERULION_V220_INST_LIB")

        # ~1,000 VMAs: 20 fresh runs each
        r = run_composed(args.bin_path, out_dir, "cer_main_1k",
                         make_env("rmw_cerulion", main_lib, {"CERULION_REPRO_TIMING": "1"}),
                         nodes=6, bg_topics=6, clients=1, goals=3, idle_ms=0, repeats=20, expect_timing=True)
        results_composed.append(summarize_composed(r))

        r = run_composed(args.bin_path, out_dir, "cer_220_inst_1k",
                         make_env("rmw_cerulion", v220_inst_lib, {"CERULION_REPRO_TIMING": "1"}),
                         nodes=6, bg_topics=6, clients=1, goals=3, idle_ms=0, repeats=20, expect_timing=True)
        results_composed.append(summarize_composed(r))

        r = run_composed(args.bin_path, out_dir, "fastdds_1k",
                         make_env("rmw_fastrtps_cpp"),
                         nodes=6, bg_topics=6, clients=1, goals=3, idle_ms=0, repeats=5, expect_timing=False)
        results_composed.append(summarize_composed(r))

        # 9 s idle check at ~1,000 VMAs (checks guard_wait 20 ms ladder cap)
        r = run_composed(args.bin_path, out_dir, "cer_main_1k_idle9s",
                         make_env("rmw_cerulion", main_lib, {"CERULION_REPRO_TIMING": "1"}),
                         nodes=6, bg_topics=6, clients=1, goals=3, idle_ms=9000, repeats=5, expect_timing=True)
        results_composed.append(summarize_composed(r))

        # Other first-time calls at ~1k and ~11k VMAs (main + patched v2.2.0)
        for tag, n, bg, reps in [("1k", 6, 6, 20), ("11k", 13, 28, 10)]:
            rf = run_first_calls(args.bin_path, out_dir, f"first_calls_main_{tag}",
                                 make_env("rmw_cerulion", main_lib, {"CERULION_REPRO_TIMING": "1"}),
                                 nodes=n, bg_topics=bg, repeats=reps)
            results_first.append(summarize_first_calls(rf))
            rf2 = run_first_calls(args.bin_path, out_dir, f"first_calls_220_{tag}",
                                  make_env("rmw_cerulion", v220_inst_lib, {"CERULION_REPRO_TIMING": "1"}),
                                  nodes=n, bg_topics=bg, repeats=reps)
            results_first.append(summarize_first_calls(rf2))

    print("\n=== COMPOSED ACTION GOAL SUMMARY (us) ===")
    print(f"{'label':<28} {'n':>4} {'vmas':>6} {'fds':>6} {'g1_med':>8} {'g1_max':>8} {'>20m':>4} {'nev':>3} {'lat_med':>7} {'lat_max':>7}")
    for s in results_composed:
        print(f"{s['label']:<28} {s['n_first']:>4} {s['vmas']:>6} {s['fds']:>6} {s['g1_med_us']:>8} {s['g1_max_us']:>8} {s['over_20ms']:>4} {s['never_ok']:>3} {s['later_med_us']:>7} {s['later_max_us']:>7}")
        print(f"  cpu: before=({s['load_before']}) after=({s['load_after']})")

    if not_run:
        print("\n=== NOT RUN ===")
        for nr in not_run:
            print(" ", nr)

    print("\n=== FIRST-REPLY SPLIT (med / max us) ===")
    for s in results_composed:
        if s["split_med_max"]:
            parts = " ".join(f"{k}={v[0]}/{v[1]}" for k, v in s["split_med_max"].items())
            print(f"{s['label']:<28} {parts}")
            print(f"  wakes={s['wake_counts']}")

    if results_first:
        print("\n=== OTHER FIRST-TIME CALLS (med / max us) ===")
        for s in results_first:
            print(f"{s['label']:<26} n={s['n']:>2} vmas={s['vmas']:>6} fds={s['fds']:>6} "
                  f"create_pub={s['create_publisher_us']} "
                  f"pub_call={s['first_publish_call_us']} pub_deliv={s['first_publish_deliver_us']} "
                  f"req_send={s['first_request_send_us']} req_rtt={s['first_request_rtt_us']}")

    (out_dir / f"summary-{args.suite}.json").write_text(json.dumps({
        "suite": args.suite,
        "ros_distro": ros_distro,
        "ulimit_n": ULIMIT_N,
        "not_run": not_run,
        "composed": results_composed,
        "first_calls": results_first,
    }, indent=2))


if __name__ == "__main__":
    main()
