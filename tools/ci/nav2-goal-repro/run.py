#!/usr/bin/env python3
import json
import os
import re
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path

BIN = Path(sys.argv[1]).resolve()
OUT_DIR = Path(sys.argv[2]).resolve()
OUT_DIR.mkdir(parents=True, exist_ok=True)

CER_PREFIX = os.environ["CER_PREFIX"]
CER220_PREFIX = os.environ.get("CER220_PREFIX", "")

BASE_ENV = os.environ.copy()

def clean_shm():
    subprocess.run("rm -rf /tmp/iceoryx2 /dev/shm/iox2_* /dev/shm/cer_* 2>/dev/null || true", shell=True)

def make_env(rmw, extra=None, prefix=None):
    env = BASE_ENV.copy()
    env["RMW_IMPLEMENTATION"] = rmw
    if rmw == "rmw_cerulion":
        p = prefix or CER_PREFIX
        env["AMENT_PREFIX_PATH"] = f"{p}:{env.get('AMENT_PREFIX_PATH', '')}"
        env["LD_LIBRARY_PATH"] = f"{p}/lib:{env.get('LD_LIBRARY_PATH', '')}"
        env["CERULION_RMW_SLICE_CEILING"] = "rcl_interfaces/ParameterEvent:1048576,std_msgs/String:65536"
    if extra:
        env.update(extra)
    return env

def parse_repro_lines(stderr_text):
    open_us, pub_create_us, madv_call_us = [], [], []
    read_maps_us, nohuge_us, dontfork_us, shm_vmas = [], [], [], []
    req_zero_servers = 0
    resp_zero_recip = 0
    lazy_resp_us, warm_resp_us = [], []
    for line in stderr_text.splitlines():
        if "[REPRO_PUB_OPEN]" in line:
            m = re.search(r"open_svc_us=(\d+)", line)
            if m: open_us.append(int(m.group(1)))
        elif "[REPRO_PUB_FIN]" in line:
            m1 = re.search(r"pub_create_us=(\d+)", line)
            m2 = re.search(r"madvise_call_us=(\d+)", line)
            if m1: pub_create_us.append(int(m1.group(1)))
            if m2: madv_call_us.append(int(m2.group(1)))
        elif "[REPRO_SHM]" in line:
            m = re.search(r"vmas=(\d+).*read_maps_us=(\d+).*nohuge_us=(\d+).*dontfork_us=(\d+)", line)
            if m:
                shm_vmas.append(int(m.group(1)))
                read_maps_us.append(int(m.group(2)))
                nohuge_us.append(int(m.group(3)))
                dontfork_us.append(int(m.group(4)))
        elif "[REPRO_REQ_SENT]" in line:
            m = re.search(r"servers=(\d+)", line)
            if m and int(m.group(1)) == 0:
                req_zero_servers += 1
        elif "[REPRO_RESP]" in line:
            m = re.search(r"lazy=(\d+) lazy_pub_us=(\d+) total_us=(\d+) recipients=(\d+)", line)
            if m:
                if int(m.group(4)) == 0:
                    resp_zero_recip += 1
                if int(m.group(1)) == 1:
                    lazy_resp_us.append(int(m.group(3)))
                else:
                    warm_resp_us.append(int(m.group(3)))
    return {
        "open_svc_us": open_us,
        "pub_create_us": pub_create_us,
        "madvise_call_us": madv_call_us,
        "read_maps_us": read_maps_us,
        "nohuge_us": nohuge_us,
        "dontfork_us": dontfork_us,
        "shm_vmas": shm_vmas,
        "req_zero_servers": req_zero_servers,
        "resp_zero_recip": resp_zero_recip,
        "lazy_resp_us": lazy_resp_us,
        "warm_resp_us": warm_resp_us,
    }

def parse_goals(stdout_text, server_stdout=""):
    t1_map = {}
    for line in server_stdout.splitlines():
        if line.startswith("GOAL_T1 "):
            m = re.search(r"idx=(\d+) t1_ns=(\d+)", line)
            if m:
                t1_map[int(m.group(1))] = int(m.group(2))
    goals = []
    vmas, fds = None, None
    for line in stdout_text.splitlines():
        if line.startswith("CLIENT_READY "):
            m = re.search(r"vmas=(\d+) fds=(\d+)", line)
            if m:
                vmas, fds = int(m.group(1)), int(m.group(2))
        elif line.startswith("GOAL_RESULT "):
            m = re.search(
                r"idx=(\d+) t0_ns=(\d+) t1_ns=(\d+) t3_ns=(\d+) accept_us=(\d+) within_20ms=(\d+) accepted=(\d+) vmas=(\d+) fds=(\d+)",
                line,
            )
            if m:
                idx = int(m.group(1))
                t0 = int(m.group(2))
                t1 = int(m.group(3)) or t1_map.get(idx, 0)
                t3 = int(m.group(4))
                goals.append({
                    "idx": idx,
                    "t0_ns": t0,
                    "t1_ns": t1,
                    "t3_ns": t3,
                    "req_to_srv_us": (t1 - t0) // 1000 if (t1 and t0 and t1 >= t0) else None,
                    "srv_to_cli_us": (t3 - t1) // 1000 if (t3 and t1 and t3 >= t1) else None,
                    "accept_us": int(m.group(5)),
                    "within_20ms": int(m.group(6)) == 1,
                    "accepted": int(m.group(7)) == 1,
                    "vmas": int(m.group(8)),
                    "fds": int(m.group(9)),
                })
    return goals, vmas, fds

def run_separate(env, goals, log_prefix):
    clean_shm()
    srv = subprocess.Popen(
        [str(BIN), "--mode", "server"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True
    )
    try:
        # Wait for SERVER_READY without fixed sleep
        srv_lines = []
        deadline = time.monotonic() + 10.0
        ready = False
        while time.monotonic() < deadline:
            line = srv.stdout.readline()
            if not line:
                break
            srv_lines.append(line)
            if line.startswith("SERVER_READY"):
                ready = True
                break
        if not ready:
            raise RuntimeError("server did not become ready")

        cli = subprocess.run(
            [str(BIN), "--mode", "client", "--goals", str(goals)],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=60
        )
    finally:
        srv.send_signal(signal.SIGINT)
        try:
            srv_out_rest, srv_err = srv.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            srv.kill()
            srv_out_rest, srv_err = srv.communicate()
    srv_out = "".join(srv_lines) + srv_out_rest
    (OUT_DIR / f"{log_prefix}.cli.out").write_text(cli.stdout)
    (OUT_DIR / f"{log_prefix}.cli.err").write_text(cli.stderr)
    (OUT_DIR / f"{log_prefix}.srv.out").write_text(srv_out)
    (OUT_DIR / f"{log_prefix}.srv.err").write_text(srv_err)
    return parse_goals(cli.stdout, srv_out), parse_repro_lines(srv_err + "\n" + cli.stderr)

def run_container_once(env, nodes, goals, bg_topics, log_prefix):
    clean_shm()
    res = subprocess.run(
        [str(BIN), "--mode", "container", "--nodes", str(nodes), "--goals", str(goals), "--bg-topics", str(bg_topics)],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=90
    )
    (OUT_DIR / f"{log_prefix}.out").write_text(res.stdout)
    (OUT_DIR / f"{log_prefix}.err").write_text(res.stderr)
    return parse_goals(res.stdout), parse_repro_lines(res.stderr)

def stats_of(vals):
    if not vals:
        return {"n": 0, "med": None, "p95": None, "max": None}
    s = sorted(vals)
    p95 = s[min(len(s) - 1, int(0.95 * len(s)))]
    return {"n": len(s), "med": int(statistics.median(s)), "p95": p95, "max": s[-1]}

def run_case(name, rmw, mode, trials, nodes=2, goals=21, bg_topics=6, extra_env=None, prefix=None):
    print(f"=== Running {name} (rmw={rmw} mode={mode} nodes={nodes} trials={trials}) ===", flush=True)
    env = make_env(rmw, extra_env, prefix)
    g1_us, later_us = [], []
    g1_req2srv, g1_srv2cli = [], []
    g1_over20, later_over20 = 0, 0
    g1_never, later_never = 0, 0
    vmas_list, fds_list = [], []
    breakdown = {
        "open_svc_us": [], "pub_create_us": [], "madvise_call_us": [],
        "read_maps_us": [], "nohuge_us": [], "dontfork_us": [],
        "lazy_resp_us": [], "warm_resp_us": [],
        "req_zero_servers": 0, "resp_zero_recip": 0,
    }
    for t in range(trials):
        lp = f"{name}_t{t}"
        if mode == "separate":
            (glist, vmas, fds), br = run_separate(env, goals, lp)
        else:
            (glist, vmas, fds), br = run_container_once(env, nodes, goals, bg_topics, lp)
        if vmas is not None: vmas_list.append(vmas)
        if fds is not None: fds_list.append(fds)
        for k in ["open_svc_us", "pub_create_us", "madvise_call_us", "read_maps_us", "nohuge_us", "dontfork_us", "lazy_resp_us", "warm_resp_us"]:
            breakdown[k].extend(br[k])
        breakdown["req_zero_servers"] += br["req_zero_servers"]
        breakdown["resp_zero_recip"] += br["resp_zero_recip"]
        for g in glist:
            if g["idx"] == 1:
                if not g["accepted"]:
                    g1_never += 1
                else:
                    g1_us.append(g["accept_us"])
                    if not g["within_20ms"]:
                        g1_over20 += 1
                    if g["req_to_srv_us"] is not None: g1_req2srv.append(g["req_to_srv_us"])
                    if g["srv_to_cli_us"] is not None: g1_srv2cli.append(g["srv_to_cli_us"])
            else:
                if not g["accepted"]:
                    later_never += 1
                else:
                    later_us.append(g["accept_us"])
                    if not g["within_20ms"]:
                        later_over20 += 1

    row = {
        "name": name, "rmw": rmw, "mode": mode, "nodes": nodes, "trials": trials,
        "vmas_med": int(statistics.median(vmas_list)) if vmas_list else None,
        "fds_med": int(statistics.median(fds_list)) if fds_list else None,
        "g1_us": stats_of(g1_us),
        "g1_over20": g1_over20, "g1_never": g1_never,
        "g1_req2srv_us": stats_of(g1_req2srv),
        "g1_srv2cli_us": stats_of(g1_srv2cli),
        "later_us": stats_of(later_us),
        "later_over20": later_over20, "later_never": later_never,
        "breakdown": {
            k: stats_of(v) if isinstance(v, list) else v
            for k, v in breakdown.items()
        },
    }
    print(json.dumps(row), flush=True)
    return row

results = []
# 1. Fast DDS controls
results.append(run_case("fastdds_A_sep", "rmw_fastrtps_cpp", "separate", trials=10))
results.append(run_case("fastdds_B_n13", "rmw_fastrtps_cpp", "container", trials=10, nodes=13))

# 2. Cerulion main defaults (with timing on)
results.append(run_case("cer_main_A_sep", "rmw_cerulion", "separate", trials=10, extra_env={"CERULION_REPRO_TIMING": "1"}))
results.append(run_case("cer_main_B_n13", "rmw_cerulion", "container", trials=10, nodes=13, extra_env={"CERULION_REPRO_TIMING": "1"}))

# 3. Node-count / VMA sweep on Cerulion main
for n in [2, 6, 20]:
    results.append(run_case(f"cer_main_B_n{n}", "rmw_cerulion", "container", trials=5, nodes=n, extra_env={"CERULION_REPRO_TIMING": "1"}))

# 4. Cause-proving toggles on Cerulion main (Mode B, N=13, 10 trials each)
results.append(run_case("cer_main_B_n13_skip_madvise", "rmw_cerulion", "container", trials=10, nodes=13,
                        extra_env={"CERULION_REPRO_TIMING": "1", "CERULION_REPRO_SKIP_MADVISE": "1"}))
results.append(run_case("cer_main_B_n13_slice_64k", "rmw_cerulion", "container", trials=10, nodes=13,
                        extra_env={"CERULION_REPRO_TIMING": "1", "CERULION_REPRO_SVC_SLICE_LEN": "65536"}))
results.append(run_case("cer_main_B_n13_both_toggles", "rmw_cerulion", "container", trials=10, nodes=13,
                        extra_env={"CERULION_REPRO_TIMING": "1", "CERULION_REPRO_SKIP_MADVISE": "1", "CERULION_REPRO_SVC_SLICE_LEN": "65536"}))

# 5. Public 2.2.0 check if staged
if CER220_PREFIX and Path(CER220_PREFIX, "lib", "librmw_cerulion.so").exists():
    results.append(run_case("cer_220_B_n13", "rmw_cerulion", "container", trials=10, nodes=13, prefix=CER220_PREFIX))

(OUT_DIR / "summary.json").write_text(json.dumps(results, indent=2))
print("\n=== SUMMARY TABLE ===")
hdr = f"{'case':30} {'nodes':>5} {'vmas':>5} {'fds':>5} {'g1_med_us':>10} {'g1_max_us':>10} {'g1>20m':>6} {'g1_nev':>6} {'lat_med':>8} {'lat_max':>8} {'lat>20':>6}"
print(hdr)
for r in results:
    print(f"{r['name']:30} {r['nodes']:>5} {str(r['vmas_med']):>5} {str(r['fds_med']):>5} {str(r['g1_us']['med']):>10} {str(r['g1_us']['max']):>10} {r['g1_over20']:>6} {r['g1_never']:>6} {str(r['later_us']['med']):>8} {str(r['later_us']['max']):>8} {r['later_over20']:>6}")
