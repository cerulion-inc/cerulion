#!/usr/bin/env python3
"""Run Nav2 action-goal first-reply repro, disk/fsync experiment, strace proof, and leftover-file tests."""
import argparse
import json
import os
import re
import resource
import shutil
import signal
import statistics
import subprocess
import sys
import time
from pathlib import Path

soft, hard = resource.getrlimit(resource.RLIMIT_NOFILE)
target_nofile = min(hard, 65536)
if target_nofile > soft:
    resource.setrlimit(resource.RLIMIT_NOFILE, (target_nofile, hard))
ULIMIT_N = resource.getrlimit(resource.RLIMIT_NOFILE)[0]

IOX2_ROOT = Path("/tmp/iceoryx2")
IOX2_TMPFS_BACKING = Path("/dev/shm/iox2_root_tmpfs")


def cpu_load_str() -> str:
    l1, l5, l15 = os.getloadavg()
    return f"loadavg={l1:.2f}/{l5:.2f}/{l15:.2f} cpus={os.cpu_count()}"


def read_diskstats_summary() -> str:
    try:
        lines = Path("/proc/diskstats").read_text().splitlines()
        out = []
        for l in lines:
            parts = l.split()
            if len(parts) >= 14 and re.match(r"^(sd[a-z]|vd[a-z]|nvme\d+n\d+)$", parts[2]):
                # dev: writes_completed, write_ms, io_in_progress, io_ms
                out.append(f"{parts[2]}:w={parts[7]},wms={parts[10]},ioms={parts[12]}")
        return " ".join(out)
    except Exception:
        return ""


def findmnt_info(path: str) -> str:
    p = subprocess.run(["findmnt", "-T", path, "-o", "TARGET,SOURCE,FSTYPE,OPTIONS", "--noheadings"],
                       text=True, capture_output=True)
    return p.stdout.strip() or p.stderr.strip()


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
        "nofsync": None,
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
        elif "[NOFSYNC_STATS]" in line:
            recs["nofsync"] = parse_kv(line)
    return recs


def set_iox2_root(mode: str) -> None:
    if IOX2_ROOT.is_symlink():
        IOX2_ROOT.unlink()
    elif IOX2_ROOT.exists():
        shutil.rmtree(IOX2_ROOT, ignore_errors=True)
    if IOX2_TMPFS_BACKING.exists():
        shutil.rmtree(IOX2_TMPFS_BACKING, ignore_errors=True)
    if mode == "tmpfs":
        IOX2_TMPFS_BACKING.mkdir(parents=True, exist_ok=True)
        IOX2_ROOT.symlink_to(IOX2_TMPFS_BACKING)
    else:
        IOX2_ROOT.mkdir(parents=True, exist_ok=True)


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


def med_max(vals: list[int]) -> tuple[int, int]:
    return (int(statistics.median(vals)), max(vals)) if vals else (0, 0)


def summarize_composed(res: dict) -> dict:
    g1_all, g1_c1, g1_c25, later_rtts = [], [], [], []
    over_5ms = 0
    over_20ms = 0
    never_ok = 0
    vmas_l, fds_l = [], []
    for t in res["trials"]:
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
                    g1_c1.append(g["rtt_us"])
                else:
                    g1_c25.append(g["rtt_us"])
                if g["rtt_us"] > 5000:
                    over_5ms += 1
                if g["rtt_us"] > 20000:
                    over_20ms += 1
            else:
                later_rtts.append(g["rtt_us"])
    return {
        "label": res["label"],
        "n_first": len(g1_all),
        "vmas": int(statistics.median(vmas_l)) if vmas_l else 0,
        "fds": int(statistics.median(fds_l)) if fds_l else 0,
        "g1_med_us": med_max(g1_all)[0],
        "g1_max_us": med_max(g1_all)[1],
        "c1_med_max": med_max(g1_c1),
        "c25_med_max": med_max(g1_c25),
        "later_med_us": med_max(later_rtts)[0],
        "later_max_us": med_max(later_rtts)[1],
        "over_5ms": over_5ms,
        "over_20ms": over_20ms,
        "never_ok": never_ok,
        "load_before": res["load_before"],
        "load_after": res["load_after"],
    }


def require_lib(path_str: str, name: str) -> str:
    p = Path(path_str) / "librmw_cerulion.so" if path_str else Path("")
    if not path_str or not p.is_file():
        raise RuntimeError(f"REQUIRED library missing for {name}: {p}")
    return path_str


def run_disk_exp(bin_path: str, out_dir: Path, main_lib: str, nofsync_so: str, iters: int, shard: str) -> None:
    require_lib(main_lib, "CERULION_MAIN_LIB")
    if not Path(nofsync_so).is_file():
        raise RuntimeError(f"REQUIRED libnofsync.so missing: {nofsync_so}")

    # Record findmnt for both real dir and tmpfs symlink
    set_iox2_root("disk")
    mnt_disk = findmnt_info(str(IOX2_ROOT))
    set_iox2_root("tmpfs")
    mnt_tmpfs = findmnt_info(str(IOX2_ROOT) + "/")
    df_out = subprocess.run(["df", "-h", "/tmp", "/dev/shm"], text=True, capture_output=True).stdout.strip()
    print(f"=== DISK EXPERIMENT shard={shard} iters={iters}/arm ===")
    print(f"  findmnt disk:  {mnt_disk}")
    print(f"  findmnt tmpfs: {mnt_tmpfs}")
    print(f"  df:\n{df_out}", flush=True)

    arms = ["disk", "tmpfs", "disk_nofsync"]
    records = {a: [] for a in arms}

    for i in range(iters):
        # Rotate order slightly or keep strict interleaving on same machine
        for arm in arms:
            set_iox2_root("tmpfs" if arm == "tmpfs" else "disk")
            extra = {"CERULION_REPRO_TIMING": "1"}
            if arm == "disk_nofsync":
                extra["LD_PRELOAD"] = nofsync_so
            env = make_env("rmw_cerulion", main_lib, extra)
            load_b = cpu_load_str()
            ds_b = read_diskstats_summary()
            p = subprocess.run(
                [bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "6",
                 "--clients", "1", "--goals", "2", "--timeout-ms", "5000"],
                env=env, text=True, capture_output=True, timeout=60,
            )
            if p.returncode != 0:
                raise RuntimeError(f"[disk-exp {arm} i={i}] exited {p.returncode}: {p.stderr[-400:]}")
            recs = parse_stderr_records(p.stderr)
            if arm == "disk_nofsync":
                if not recs["nofsync"] or int(recs["nofsync"].get("fsync", "0")) <= 0:
                    raise RuntimeError(f"[disk-exp disk_nofsync i={i}] preload did NOT intercept fsync! stats={recs['nofsync']}")
            g1_rtt = None
            ok_all = True
            for l in p.stdout.splitlines():
                if l.startswith("GOAL "):
                    kv = {k: int(v) for k, v in parse_kv(l).items()}
                    if kv["ok"] == 0:
                        ok_all = False
                    if kv["g"] == 1:
                        g1_rtt = kv["rtt_us"]
            # Extract send_goal reply split
            open_us = data_us = not_us = lis_us = madv_us = total_resp_us = 0
            for po in recs["pub_open"]:
                if "send_goal/reply/" in po.get("topic", ""):
                    open_us = int(po["open_svc_us"])
            for pf in recs["pub_fin"]:
                if "send_goal/reply/" in pf.get("topic", ""):
                    data_us = int(pf["data_pub_us"])
                    not_us = int(pf["notifier_us"])
                    lis_us = int(pf["listener_us"])
                    madv_us = int(pf["madvise_call_us"])
            for lr in recs["resp"]:
                if lr.get("lazy") == "1":
                    total_resp_us = int(lr["total_us"])

            row = {
                "i": i,
                "g1_rtt_us": g1_rtt,
                "ok": ok_all,
                "open_svc_us": open_us,
                "data_pub_us": data_us,
                "notifier_us": not_us,
                "listener_us": lis_us,
                "madvise_call_us": madv_us,
                "total_resp_us": total_resp_us,
                "nofsync": recs["nofsync"],
                "load": load_b,
                "diskstats": ds_b,
            }
            records[arm].append(row)
            # Save full raw stderr for any trial > 10 ms (and first 3 trials per arm) to keep artifact compact
            if i < 3 or (g1_rtt is not None and g1_rtt > 10000) or max(data_us, not_us, lis_us) > 5000:
                (out_dir / f"diskexp_s{shard}_{arm}_i{i}.stderr.log").write_text(p.stderr)
                (out_dir / f"diskexp_s{shard}_{arm}_i{i}.stdout.log").write_text(p.stdout)

    summary = {"shard": shard, "iters": iters, "mnt_disk": mnt_disk, "mnt_tmpfs": mnt_tmpfs, "arms": {}}
    print("\n=== DISK EXP SUMMARY (us) ===")
    for arm in arms:
        rows = records[arm]
        g1s = [r["g1_rtt_us"] for r in rows if r["g1_rtt_us"] is not None]
        port_max = [max(r["open_svc_us"], r["data_pub_us"], r["notifier_us"], r["listener_us"]) for r in rows]
        s = {
            "n": len(g1s),
            "g1_med_max": med_max(g1s),
            "g1_gt5ms": sum(1 for x in g1s if x > 5000),
            "g1_gt10ms": sum(1 for x in g1s if x > 10000),
            "g1_gt20ms": sum(1 for x in g1s if x > 20000),
            "port_step_gt5ms": sum(1 for x in port_max if x > 5000),
            "port_step_gt20ms": sum(1 for x in port_max if x > 20000),
            "data_pub_med_max": med_max([r["data_pub_us"] for r in rows]),
            "notifier_med_max": med_max([r["notifier_us"] for r in rows]),
            "listener_med_max": med_max([r["listener_us"] for r in rows]),
            "open_svc_med_max": med_max([r["open_svc_us"] for r in rows]),
            "nofsync_sample": rows[0]["nofsync"] if rows else None,
        }
        summary["arms"][arm] = s
        print(f"  {arm:<14} n={s['n']:>3} g1={s['g1_med_max']} >5ms={s['g1_gt5ms']:>3} >10ms={s['g1_gt10ms']:>3} >20ms={s['g1_gt20ms']:>3} "
              f"port>5ms={s['port_step_gt5ms']:>3} port>20ms={s['port_step_gt20ms']:>3} "
              f"data={s['data_pub_med_max']} not={s['notifier_med_max']} lis={s['listener_med_max']}")
    (out_dir / f"diskexp-shard-{shard}.json").write_text(json.dumps({"summary": summary, "records": records}, indent=2))


def run_strace_proof(bin_path: str, out_dir: Path, main_lib: str, max_trials: int = 80, target_stalls: int = 3) -> None:
    require_lib(main_lib, "CERULION_MAIN_LIB")
    set_iox2_root("disk")
    print(f"=== STRACE PROOF (target={target_stalls} stalls >5ms on port steps, max_trials={max_trials}) ===")
    print("  findmnt:", findmnt_info(str(IOX2_ROOT)), flush=True)
    caught = []
    trace_expr = "openat,creat,unlink,unlinkat,chmod,fchmod,fsync,fdatasync,ftruncate,truncate,mmap,madvise,socket,bind"

    for i in range(max_trials):
        set_iox2_root("disk")
        strace_file = out_dir / f"strace_t{i}.log"
        env = make_env("rmw_cerulion", main_lib, {"CERULION_REPRO_TIMING": "1"})
        p = subprocess.run(
            ["strace", "-f", "-T", "-tt", "-y", "-e", f"trace={trace_expr}", "-o", str(strace_file),
             bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "6",
             "--clients", "1", "--goals", "2", "--timeout-ms", "5000"],
            env=env, text=True, capture_output=True, timeout=120,
        )
        recs = parse_stderr_records(p.stderr)
        open_us = data_us = not_us = lis_us = 0
        for po in recs["pub_open"]:
            if "send_goal/reply/" in po.get("topic", ""):
                open_us = int(po["open_svc_us"])
        for pf in recs["pub_fin"]:
            if "send_goal/reply/" in pf.get("topic", ""):
                data_us = int(pf["data_pub_us"])
                not_us = int(pf["notifier_us"])
                lis_us = int(pf["listener_us"])
        stalled = max(open_us, data_us, not_us, lis_us) > 5000

        # Parse slow syscalls (>5 ms) and fsync counts from strace
        slow_sys = []
        fsync_total = 0
        fsync_gt5ms = 0
        for line in strace_file.read_text(errors="replace").splitlines():
            if "fsync(" in line or "fdatasync(" in line:
                fsync_total += 1
            m = re.search(r"<(\d+\.\d+)>$", line)
            if m and float(m.group(1)) >= 0.005:
                slow_sys.append((float(m.group(1)), line))
                if "fsync(" in line or "fdatasync(" in line:
                    fsync_gt5ms += 1

        if stalled or slow_sys:
            (out_dir / f"strace_t{i}.stderr.log").write_text(p.stderr)
            (out_dir / f"strace_t{i}.stdout.log").write_text(p.stdout)
            slow_sys.sort(reverse=True)
            info = {
                "trial": i,
                "open_svc_us": open_us,
                "data_pub_us": data_us,
                "notifier_us": not_us,
                "listener_us": lis_us,
                "fsync_total": fsync_total,
                "fsync_gt5ms": fsync_gt5ms,
                "top_slow_syscalls": [l for _, l in slow_sys[:15]],
            }
            caught.append(info)
            print(f"  [CAUGHT t{i}] open={open_us} data={data_us} not={not_us} lis={lis_us} fsync_total={fsync_total} fsync>5ms={fsync_gt5ms}", flush=True)
            for l in info["top_slow_syscalls"][:6]:
                print("    ", l[:220], flush=True)
        else:
            # Remove unremarkable strace logs to save artifact space
            strace_file.unlink(missing_ok=True)

        if sum(1 for c in caught if max(c["open_svc_us"], c["data_pub_us"], c["notifier_us"], c["listener_us"]) > 5000) >= target_stalls:
            break

    (out_dir / "strace-proof.json").write_text(json.dumps(caught, indent=2))
    print(f"=== STRACE PROOF DONE: caught {len(caught)} interesting trials ===", flush=True)


def run_leftover_test(bin_path: str, out_dir: Path, main_lib: str, v220_lib: str) -> None:
    require_lib(main_lib, "CERULION_MAIN_LIB")
    require_lib(v220_lib, "CERULION_V220_INST_LIB")
    results = []

    for ver_label, lib_dir in [("main", main_lib), ("v2.2.0", v220_lib)]:
        print(f"\n=== LEFTOVER-FILE TEST ({ver_label}) ===", flush=True)
        set_iox2_root("disk")
        env = make_env("rmw_cerulion", lib_dir)
        # Start a short-lived process with 10s idle so all static storage files exist, then SIGKILL it to simulate power loss!
        proc = subprocess.Popen(
            [bin_path, "--mode", "composed", "--nodes", "2", "--bg-topics", "0",
             "--clients", "1", "--goals", "1", "--idle-ms", "15000", "--timeout-ms", "5000"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        time.sleep(2.5)
        proc.kill()
        proc.wait(timeout=5)

        # Snapshot all regular files under /tmp/iceoryx2
        all_files = sorted(p for p in IOX2_ROOT.rglob("*") if p.is_file())
        print(f"  Leftover files after SIGKILL ({len(all_files)}):")
        by_kind = {}
        for f in all_files:
            rel = str(f.relative_to(IOX2_ROOT))
            sz = f.stat().st_size
            mode = oct(f.stat().st_mode & 0o777)
            kind = "other"
            if "/port_tags/" in rel or rel.endswith(".port_tag") or "ports" in rel:
                kind = "port_tag"
            elif rel.endswith(".service") or "/services/" in rel:
                kind = "service_static_config"
            elif rel.endswith(".node") or "/nodes/" in rel:
                kind = "node_details"
            elif "service_tag" in rel:
                kind = "service_tag"
            # Distinguish non-empty vs empty files per kind
            key = f"{kind}({'nonempty' if sz > 0 else 'empty'})"
            if key not in by_kind:
                by_kind[key] = (f, rel, sz, mode)
                print(f"    sample [{key}]: {rel} size={sz} mode={mode}")

        # Save clean snapshot of entire /tmp/iceoryx2
        snap = Path("/tmp/iox2_leftover_snap")
        if snap.exists():
            shutil.rmtree(snap)
        shutil.copytree(IOX2_ROOT, snap, ignore=shutil.ignore_patterns("*.event"))

        for key, (orig_path, rel, orig_sz, orig_mode) in by_kind.items():
            for trunc_mode in ["zero", "half"]:
                if trunc_mode == "half" and orig_sz < 2:
                    continue
                # Restore snapshot
                shutil.rmtree(IOX2_ROOT, ignore_errors=True)
                shutil.copytree(snap, IOX2_ROOT, ignore=shutil.ignore_patterns("*.event"))
                target = IOX2_ROOT / rel
                st_mode = target.stat().st_mode & 0o777
                new_sz = 0 if trunc_mode == "zero" else orig_sz // 2
                # Temporarily add write perm if read-only, truncate, then restore exact final permissions!
                os.chmod(target, st_mode | 0o200)
                with open(target, "r+b") as fh:
                    fh.truncate(new_sz)
                os.chmod(target, st_mode)

                t0 = time.monotonic()
                try:
                    p = subprocess.run(
                        [bin_path, "--mode", "composed", "--nodes", "2", "--bg-topics", "0",
                         "--clients", "1", "--goals", "2", "--timeout-ms", "5000"],
                        env=env, text=True, capture_output=True, timeout=15,
                    )
                    dur_ms = int((time.monotonic() - t0) * 1000)
                    goals_ok = sum(1 for l in p.stdout.splitlines() if l.startswith("GOAL ") and "ok=1" in l)
                    status = "RECOVERED" if (p.returncode == 0 and goals_ok == 2) else f"ERROR(rc={p.returncode},goals_ok={goals_ok})"
                    err_excerpt = "\n".join(p.stderr.splitlines()[-10:])
                except subprocess.TimeoutExpired as e:
                    dur_ms = int((time.monotonic() - t0) * 1000)
                    status = "HUNG(>15s)"
                    err_excerpt = (e.stderr or "")[-400:] if isinstance(e.stderr, str) else ""

                rec = {
                    "version": ver_label,
                    "kind": key,
                    "file": rel,
                    "orig_size": orig_sz,
                    "trunc_mode": trunc_mode,
                    "new_size": new_sz,
                    "perm": orig_mode,
                    "status": status,
                    "dur_ms": dur_ms,
                    "err_excerpt": err_excerpt,
                }
                results.append(rec)
                print(f"  [{ver_label}] {key} trunc={trunc_mode}({orig_sz}->{new_sz}B perm={orig_mode}): {status} ({dur_ms}ms)", flush=True)
                if status != "RECOVERED":
                    print("    err:", err_excerpt.replace("\n", " | ")[:260], flush=True)

        shutil.rmtree(snap, ignore_errors=True)
        set_iox2_root("disk")

    (out_dir / "leftover-test.json").write_text(json.dumps(results, indent=2))




def run_fsync_match_11k(bin_path: str, out_dir: Path, main_lib: str,
                        fsync_trace_so: str, nofsync_so: str, iters: int, machine: str) -> None:
    require_lib(main_lib, "CERULION_MAIN_LIB")
    for name, sp in [("libfsync_trace.so", fsync_trace_so), ("libnofsync.so", nofsync_so)]:
        if not Path(sp).is_file():
            raise RuntimeError(f"REQUIRED {name} missing: {sp}")

    set_iox2_root("disk")
    mnt_disk = findmnt_info(str(IOX2_ROOT))
    set_iox2_root("tmpfs")
    mnt_tmpfs = findmnt_info(str(IOX2_ROOT) + "/")
    print(f"=== FSYNC-MATCH-11K machine={machine} iters={iters}x5=100/arm ===", flush=True)
    print(f"  findmnt disk:  {mnt_disk}", flush=True)
    print(f"  findmnt tmpfs: {mnt_tmpfs}", flush=True)

    arms = ["disk_traced", "disk_nolog", "disk_nofsync", "tmpfs"]
    meta_rows = []
    for i in range(iters):
        for arm in arms:
            set_iox2_root("tmpfs" if arm == "tmpfs" else "disk")
            if arm == "disk_nolog":
                extra = {"CERULION_REPRO_SKIP_MADVISE": "1"}
            else:
                extra = {"CERULION_REPRO_TIMING": "1", "CERULION_REPRO_SKIP_MADVISE": "1"}
            if arm == "disk_traced":
                extra["LD_PRELOAD"] = fsync_trace_so
            elif arm == "disk_nofsync":
                extra["LD_PRELOAD"] = nofsync_so
            env = make_env("rmw_cerulion", main_lib, extra)
            load_b = cpu_load_str()
            p = subprocess.run(
                [bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "207",
                 "--clients", "5", "--goals", "2", "--timeout-ms", "5000"],
                env=env, text=True, capture_output=True, timeout=180,
            )
            (out_dir / f"m{machine}_{arm}_t{i}.stdout.log").write_text(p.stdout)
            (out_dir / f"m{machine}_{arm}_t{i}.stderr.log").write_text(p.stderr)
            if p.returncode != 0:
                raise RuntimeError(f"[fsync-match {arm} t{i}] exited {p.returncode}: {p.stderr[-500:]}")
            if arm == "disk_traced" and "[FSYNC_TRACE_SUMMARY]" not in p.stderr:
                raise RuntimeError(f"[fsync-match disk_traced t{i}] missing [FSYNC_TRACE_SUMMARY]!")
            if arm == "disk_nofsync" and "[NOFSYNC_STATS]" not in p.stderr:
                raise RuntimeError(f"[fsync-match disk_nofsync t{i}] missing [NOFSYNC_STATS]!")
            meta_rows.append({"machine": machine, "arm": arm, "t": i, "load": load_b})
        if (i + 1) % 5 == 0:
            print(f"  completed {i + 1}/{iters} interleaved iterations ({cpu_load_str()})", flush=True)
    (out_dir / f"fsync-match-m{machine}-meta.json").write_text(json.dumps({
        "machine": machine, "iters": iters, "mnt_disk": mnt_disk, "mnt_tmpfs": mnt_tmpfs, "rows": meta_rows
    }, indent=2))


def run_leftover_service(bin_path: str, out_dir: Path, main_lib: str, v220_lib: str,
                         cli_main: str, cli_v220: str) -> None:
    require_lib(main_lib, "CERULION_MAIN_LIB")
    require_lib(v220_lib, "CERULION_V220_INST_LIB")
    results = []

    for ver_label, lib_dir, cli_bin in [("main", main_lib, cli_main), ("v2.2.0", v220_lib, cli_v220)]:
        print(f"\n=== LEFTOVER .SERVICE TEST ({ver_label}, cli={cli_bin}) ===", flush=True)
        set_iox2_root("disk")
        env = make_env("rmw_cerulion", lib_dir)
        proc = subprocess.Popen(
            [bin_path, "--mode", "composed", "--nodes", "2", "--bg-topics", "0",
             "--clients", "1", "--goals", "1", "--idle-ms", "15000", "--timeout-ms", "5000"],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        time.sleep(2.5)
        proc.kill()
        proc.wait(timeout=5)

        svc_files = sorted((IOX2_ROOT / "services").glob("*.service"))
        if not svc_files:
            raise RuntimeError(f"No .service files found under {IOX2_ROOT}/services!")
        # Pick the PublishSubscribe .service file that repro_bin ALWAYS opens on startup (/rosout or /parameter_events or send_goal)
        chosen = None
        for sf in svc_files:
            raw_b = sf.read_bytes()
            if b"rosout" in raw_b or b"parameter_events" in raw_b or b"compute_path_to_pose" in raw_b:
                if b"PublishSubscribe" in raw_b:
                    chosen = sf
                    break
        if chosen is None:
            # Fallback: largest .service file (PublishSubscribe > Event)
            chosen = max(svc_files, key=lambda f: f.stat().st_size)
        target_rel = str(chosen.relative_to(IOX2_ROOT))
        orig_sz = chosen.stat().st_size
        orig_mode = oct(chosen.stat().st_mode & 0o777)
        print(f"  [{ver_label}] selected {target_rel} ({orig_sz} B, {orig_mode})", flush=True)

        snap = Path("/tmp/iox2_leftover_svc_snap")
        if snap.exists():
            shutil.rmtree(snap)
        shutil.copytree(IOX2_ROOT, snap, ignore=shutil.ignore_patterns("*.event"))

        for trunc_mode in ["zero", "half"]:
            shutil.rmtree(IOX2_ROOT, ignore_errors=True)
            shutil.copytree(snap, IOX2_ROOT, ignore=shutil.ignore_patterns("*.event"))
            target = IOX2_ROOT / target_rel
            st_mode = target.stat().st_mode & 0o777
            new_sz = 0 if trunc_mode == "zero" else orig_sz // 2
            os.chmod(target, st_mode | 0o200)
            with open(target, "r+b") as fh:
                fh.truncate(new_sz)
            os.chmod(target, st_mode)

            # 1. Run 3 consecutive fresh starts WITHOUT deleting the file
            starts = []
            for s_idx in range(3):
                p = subprocess.run(
                    [bin_path, "--mode", "composed", "--nodes", "2", "--bg-topics", "0",
                     "--clients", "1", "--goals", "2", "--timeout-ms", "5000"],
                    env=env, text=True, capture_output=True, timeout=15,
                )
                goals_ok = sum(1 for l in p.stdout.splitlines() if l.startswith("GOAL ") and "ok=1" in l)
                uncaught = "terminate called after throwing an instance of 'rclcpp::exceptions::RCLError'" in p.stderr
                starts.append({"start": s_idx + 1, "rc": p.returncode, "goals_ok": goals_ok, "uncaught_rclcpp": uncaught, "stderr_tail": p.stderr[-600:]})
                print(f"  [{ver_label} {trunc_mode}] start {s_idx+1}: rc={p.returncode} goals_ok={goals_ok} uncaught_rclcpp={uncaught}", flush=True)

            # 2. Run cerulion clean and check if it recovers!
            clean_res = None
            after_clean = None
            if cli_bin and Path(cli_bin).is_file():
                cp = subprocess.run([cli_bin, "clean"], env=env, text=True, capture_output=True, timeout=15)
                clean_res = {"rc": cp.returncode, "stdout": cp.stdout[-400:], "stderr": cp.stderr[-400:], "target_still_exists": target.exists()}
                print(f"  [{ver_label} {trunc_mode}] cerulion clean: rc={cp.returncode} target_exists_after={target.exists()} out={cp.stdout.strip()[:120]}", flush=True)
                p2 = subprocess.run(
                    [bin_path, "--mode", "composed", "--nodes", "2", "--bg-topics", "0",
                     "--clients", "1", "--goals", "2", "--timeout-ms", "5000"],
                    env=env, text=True, capture_output=True, timeout=15,
                )
                g_ok = sum(1 for l in p2.stdout.splitlines() if l.startswith("GOAL ") and "ok=1" in l)
                after_clean = {"rc": p2.returncode, "goals_ok": g_ok, "recovered": (p2.returncode == 0 and g_ok == 2), "stderr_tail": p2.stderr[-400:]}
                print(f"  [{ver_label} {trunc_mode}] after cerulion clean: rc={p2.returncode} goals_ok={g_ok} recovered={after_clean['recovered']}", flush=True)

            results.append({
                "version": ver_label, "file": target_rel, "orig_size": orig_sz, "new_size": new_sz,
                "perm": orig_mode, "trunc_mode": trunc_mode, "starts": starts,
                "cerulion_clean": clean_res, "after_clean": after_clean,
            })

        shutil.rmtree(snap, ignore_errors=True)
        set_iox2_root("disk")

    (out_dir / "leftover-service.json").write_text(json.dumps(results, indent=2))




def run_fix_11k(bin_path: str, out_dir: Path, main_lib: str, fix_lib: str,
                nofsync_so: str, iters: int, machine: str) -> None:
    require_lib(main_lib, "CERULION_MAIN_LIB")
    require_lib(fix_lib, "CERULION_EXTRA_LIB")
    if not Path(nofsync_so).is_file():
        raise RuntimeError(f"REQUIRED libnofsync.so missing: {nofsync_so}")

    print(f"=== FIX-11K machine={machine} iters={iters}x5={iters*5}/arm (main, main_skip, fix, fix_nofsync) ===", flush=True)
    arms = [
        ("main", main_lib, {}),
        ("main_skip", main_lib, {"CERULION_REPRO_SKIP_MADVISE": "1"}),
        ("fix", fix_lib, {}),
        ("fix_nofsync", fix_lib, {"LD_PRELOAD": nofsync_so}),
    ]
    for i in range(iters):
        for label, lib_dir, extra in arms:
            set_iox2_root("disk")
            env = make_env("rmw_cerulion", lib_dir, extra)
            p = subprocess.run(
                [bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "207",
                 "--clients", "5", "--goals", "2", "--timeout-ms", "5000"],
                env=env, text=True, capture_output=True, timeout=180,
            )
            (out_dir / f"fix_m{machine}_{label}_t{i}.stdout.log").write_text(p.stdout)
            (out_dir / f"fix_m{machine}_{label}_t{i}.stderr.log").write_text(p.stderr)
            if p.returncode != 0:
                raise RuntimeError(f"[fix-11k {label} t{i}] exited {p.returncode}: {p.stderr[-500:]}")
            if label == "fix_nofsync" and "[NOFSYNC_STATS]" not in p.stderr:
                raise RuntimeError(f"[fix-11k fix_nofsync t{i}] missing [NOFSYNC_STATS]!")
        if (i + 1) % 4 == 0:
            print(f"  fix-11k completed {i + 1}/{iters} interleaved iterations ({cpu_load_str()})", flush=True)


def run_fix_verify(bin_path: str, out_dir: Path, fix_lib: str, machine: str) -> None:
    require_lib(fix_lib, "CERULION_EXTRA_LIB")
    print(f"=== FIX-VERIFY machine={machine} (strace /proc/self/maps + madvise + live /proc/pid/smaps nh/dc) ===", flush=True)

    # 1. Two untimed strace runs: count openat(/proc/self/maps) and madvise(MADV_NOHUGEPAGE / MADV_DONTDUMP)
    strace_summary = []
    for k in range(2):
        set_iox2_root("disk")
        env = make_env("rmw_cerulion", fix_lib)
        st_out = out_dir / f"fix_verify_m{machine}_strace_{k}.log"
        p = subprocess.run(
            ["strace", "-f", "-e", "trace=openat,madvise", "-o", str(st_out),
             bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "207",
             "--clients", "5", "--goals", "2", "--timeout-ms", "5000"],
            env=env, text=True, capture_output=True, timeout=180,
        )
        if p.returncode != 0:
            raise RuntimeError(f"[fix-verify strace {k}] rc={p.returncode}: {p.stderr[-400:]}")
        txt = st_out.read_text(errors="replace")
        maps_opens = sum(1 for l in txt.splitlines() if '"/proc/self/maps"' in l)
        madv_nh = sum(1 for l in txt.splitlines() if "madvise(" in l and "MADV_NOHUGEPAGE" in l)
        madv_dd = sum(1 for l in txt.splitlines() if "madvise(" in l and "MADV_DONTDUMP" in l)
        madv_all = sum(1 for l in txt.splitlines() if "madvise(" in l)
        row = {"run": k, "maps_opens": maps_opens, "madvise_total": madv_all,
               "madvise_nohugepage": madv_nh, "madvise_dontdump": madv_dd}
        strace_summary.append(row)
        print(f"  strace[{k}]: {row}", flush=True)
        # Keep only summary + first 100 matching lines to keep artifact small
        interesting = [l for l in txt.splitlines() if '"/proc/self/maps"' in l or "MADV_NOHUGEPAGE" in l or "MADV_DONTDUMP" in l]
        (out_dir / f"fix_verify_m{machine}_strace_{k}_excerpt.log").write_text("\n".join(interesting[:200]))
        st_out.unlink(missing_ok=True)

    # 2. Live /proc/<pid>/smaps check on iox2_ mappings for VmFlags nh and dc
    set_iox2_root("disk")
    env = make_env("rmw_cerulion", fix_lib)
    proc = subprocess.Popen(
        [bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "207",
         "--clients", "5", "--goals", "2", "--idle-ms", "8000", "--timeout-ms", "5000"],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )
    time.sleep(5.0)
    smaps_txt = Path(f"/proc/{proc.pid}/smaps").read_text(errors="replace")
    out_s, err_s = proc.communicate(timeout=60)
    total_iox2 = 0
    with_nh = 0
    with_dc = 0
    with_both = 0
    missing_examples = []
    cur_path = None
    for line in smaps_txt.splitlines():
        if "iox2_" in line and "-" in line.split()[0]:
            cur_path = line.strip()
        elif cur_path is not None and line.startswith("VmFlags:"):
            flags = set(line.split()[1:])
            total_iox2 += 1
            has_nh = "nh" in flags
            has_dc = "dc" in flags
            if has_nh: with_nh += 1
            if has_dc: with_dc += 1
            if has_nh and has_dc: with_both += 1
            elif len(missing_examples) < 15:
                missing_examples.append({"vma": cur_path, "flags": sorted(flags)})
            cur_path = None
    smaps_res = {
        "total_iox2_vmas": total_iox2, "with_nh": with_nh, "with_dc": with_dc,
        "with_both_nh_and_dc": with_both, "missing_examples": missing_examples,
        "proc_rc": proc.returncode,
    }
    print(f"  smaps: total={total_iox2} nh={with_nh} dc={with_dc} both={with_both}", flush=True)
    (out_dir / f"fix_verify_m{machine}.json").write_text(json.dumps({
        "machine": machine, "strace": strace_summary, "smaps": smaps_res
    }, indent=2))




def run_fix_schedstat(bin_path: str, out_dir: Path, fix_lib: str, nofsync_so: str, iters: int) -> None:
    require_lib(fix_lib, "CERULION_EXTRA_LIB")
    if not Path(nofsync_so).is_file():
        raise RuntimeError(f"REQUIRED libnofsync.so missing: {nofsync_so}")

    def safe_cmd(cmd):
        try:
            r = subprocess.run(cmd, text=True, capture_output=True, timeout=5)
            return r.stdout.strip()
        except Exception as e:
            return f"err:{e}"

    cpu_model = ""
    for l in Path("/proc/cpuinfo").read_text(errors="replace").splitlines():
        if l.startswith("model name"):
            cpu_model = l.split(":", 1)[1].strip()
            break
    host_info = {
        "cpu_model": cpu_model,
        "nproc": os.cpu_count(),
        "clk_tck": os.sysconf("SC_CLK_TCK"),
        "findmnt_tmp": findmnt_info("/tmp"),
        "lsblk": safe_cmd(["lsblk", "-o", "NAME,TYPE,SIZE,ROTA,MODEL,MOUNTPOINT"]),
        "sched_schedstats": Path("/proc/sys/kernel/sched_schedstats").read_text().strip() if Path("/proc/sys/kernel/sched_schedstats").exists() else "missing",
        "psi_cpu_exists": Path("/proc/pressure/cpu").exists(),
        "psi_io_exists": Path("/proc/pressure/io").exists(),
    }
    (out_dir / "host_info.json").write_text(json.dumps(host_info, indent=2))
    print(f"=== FIX-SCHEDSTAT iters={iters}x5={iters*5}/arm (fix vs fix_nofsync) ===", flush=True)
    print(f"  cpu={cpu_model} nproc={host_info['nproc']} sched_schedstats={host_info['sched_schedstats']} psi_cpu={host_info['psi_cpu_exists']} psi_io={host_info['psi_io_exists']}", flush=True)

    arms = [
        ("fix", fix_lib, {}),
        ("fix_nofsync", fix_lib, {"LD_PRELOAD": nofsync_so}),
    ]
    for i in range(iters):
        for label, lib_dir, extra in arms:
            set_iox2_root("disk")
            env = make_env("rmw_cerulion", lib_dir, extra)
            p = subprocess.run(
                [bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "207",
                 "--clients", "5", "--goals", "2", "--timeout-ms", "5000"],
                env=env, text=True, capture_output=True, timeout=180,
            )
            (out_dir / f"sched_{label}_t{i}.stdout.log").write_text(p.stdout)
            (out_dir / f"sched_{label}_t{i}.stderr.log").write_text(p.stderr)
            if p.returncode != 0:
                raise RuntimeError(f"[fix-schedstat {label} t{i}] exited {p.returncode}: {p.stderr[-500:]}")
            if label == "fix_nofsync" and "[NOFSYNC_STATS]" not in p.stderr:
                raise RuntimeError(f"[fix-schedstat fix_nofsync t{i}] missing [NOFSYNC_STATS]!")
        if (i + 1) % 5 == 0:
            print(f"  completed {i + 1}/{iters} interleaved iterations ({cpu_load_str()})", flush=True)




def _run_one_traced(bin_path: str, env: dict, out_dir: Path, tag: str, attach_strace: bool) -> dict:
    ready_f = Path(f"/dev/shm/repro_ready_{os.getpid()}.txt")
    go_f = Path(f"/dev/shm/repro_go_{os.getpid()}.txt")
    strace_f = Path(f"/dev/shm/repro_strace_{os.getpid()}.log")
    for fp in (ready_f, go_f, strace_f):
        fp.unlink(missing_ok=True)

    cmd = [bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "207",
           "--clients", "5", "--goals", "2", "--timeout-ms", "5000"]
    if attach_strace:
        cmd += ["--ready-file", str(ready_f), "--go-file", str(go_f)]

    proc = subprocess.Popen(cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    st_proc = None
    if attach_strace:
        t_wait = time.monotonic()
        while not ready_f.exists() and proc.poll() is None and (time.monotonic() - t_wait) < 60.0:
            time.sleep(0.02)
        if ready_f.exists() and proc.poll() is None:
            tids = ready_f.read_text().strip().split()
            if len(tids) == 2:
                st_proc = subprocess.Popen(
                    ["strace", "-ttt", "-T", "-yy", "-p", tids[0], "-p", tids[1], "-o", str(strace_f)],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
                time.sleep(0.15)
        go_f.write_text("go\n")

    out_s, err_s = proc.communicate(timeout=180)
    if st_proc is not None:
        try:
            st_proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            st_proc.terminate()
            st_proc.wait(timeout=3)

    (out_dir / f"{tag}.stdout.log").write_text(out_s)
    (out_dir / f"{tag}.stderr.log").write_text(err_s)

    # Save strace log if ANY first reply (g=1) > 20ms OR if tag ends with _t0 (baseline)
    has_slow = False
    for line in out_s.splitlines():
        if line.startswith("GOAL ") and " g=1 " in line:
            for tok in line.split():
                if tok.startswith("rtt_us=") and int(tok.split("=")[1]) > 20000:
                    has_slow = True
                    break
    if attach_strace and strace_f.exists() and (has_slow or tag.endswith("_t0")):
        shutil.copy2(strace_f, out_dir / f"{tag}.strace.log")
    for fp in (ready_f, go_f, strace_f):
        fp.unlink(missing_ok=True)
    if proc.returncode != 0:
        raise RuntimeError(f"[trace-11k {tag}] exited {proc.returncode}: {err_s[-400:]}")
    return {"tag": tag, "has_slow": has_slow}


def run_trace_11k(bin_path: str, out_dir: Path, fix_lib: str, nofsync_so: str,
                  iters: int, bg_iters: int, ctrl_iters: int, machine: str) -> None:
    require_lib(fix_lib, "CERULION_EXTRA_LIB")
    if not Path(nofsync_so).is_file():
        raise RuntimeError(f"REQUIRED libnofsync.so missing: {nofsync_so}")

    def safe_cmd(cmd):
        try:
            return subprocess.run(cmd, text=True, capture_output=True, timeout=5).stdout.strip()
        except Exception as e:
            return f"err:{e}"

    cpu_model = ""
    for l in Path("/proc/cpuinfo").read_text(errors="replace").splitlines():
        if l.startswith("model name"):
            cpu_model = l.split(":", 1)[1].strip()
            break
    host_info = {
        "machine": machine,
        "cpu_model": cpu_model,
        "nproc": os.cpu_count(),
        "clk_tck": os.sysconf("SC_CLK_TCK"),
        "findmnt_tmp": findmnt_info("/tmp"),
        "lsblk": safe_cmd(["lsblk", "-o", "NAME,TYPE,SIZE,ROTA,MODEL,MOUNTPOINT"]),
        "sched_schedstats": Path("/proc/sys/kernel/sched_schedstats").read_text().strip() if Path("/proc/sys/kernel/sched_schedstats").exists() else "missing",
        "psi_cpu_exists": Path("/proc/pressure/cpu").exists(),
        "psi_io_exists": Path("/proc/pressure/io").exists(),
    }
    (out_dir / f"host_info_m{machine}.json").write_text(json.dumps(host_info, indent=2))
    print(f"=== TRACE-11K m{machine}: noload={iters}x5 ctrl={ctrl_iters}x5 bgload={bg_iters}x5 ===", flush=True)
    print(f"  cpu={cpu_model} sched_schedstats={host_info['sched_schedstats']}", flush=True)

    ros_tmpfs = Path("/dev/shm/ros_log_tmpfs")
    ros_tmpfs.mkdir(parents=True, exist_ok=True)

    noload_arms = [
        ("fix", {}),
        ("fix_nofsync", {"LD_PRELOAD": nofsync_so}),
        ("fix_tmpfs_log", {"ROS_LOG_DIR": str(ros_tmpfs)}),
        ("fix_nofsync_tmpfs_log", {"LD_PRELOAD": nofsync_so, "ROS_LOG_DIR": str(ros_tmpfs)}),
    ]

    # Phase 1: No-load interleaved (strace attached after setup, before goal 1)
    for i in range(iters):
        for label, extra in noload_arms:
            set_iox2_root("disk")
            env = make_env("rmw_cerulion", fix_lib, extra)
            _run_one_traced(bin_path, env, out_dir, f"noload_m{machine}_{label}_t{i}", attach_strace=True)
        if (i + 1) % 5 == 0:
            print(f"  noload {i+1}/{iters} ({cpu_load_str()})", flush=True)

    # Phase 2: Small untraced control (no strace)
    for i in range(ctrl_iters):
        for label, extra in [("fix_untraced", {}), ("fix_nofsync_untraced", {"LD_PRELOAD": nofsync_so})]:
            set_iox2_root("disk")
            env = make_env("rmw_cerulion", fix_lib, extra)
            _run_one_traced(bin_path, env, out_dir, f"ctrl_m{machine}_{label}_t{i}", attach_strace=False)
    print(f"  untraced control done ({ctrl_iters}x5/arm)", flush=True)

    # Phase 3: Background disk write+fsync stress test (separate from no-load!)
    bg_script = "import os, time\nf=open('/tmp/bg_fsync_stress.dat','wb'); buf=b'x'*4096\nwhile True:\n f.seek(0); f.write(buf); f.flush(); os.fsync(f.fileno()); time.sleep(0.005)\n"
    bg_proc = subprocess.Popen(["python3", "-c", bg_script])
    try:
        for i in range(bg_iters):
            for label, extra in noload_arms:
                set_iox2_root("disk")
                env = make_env("rmw_cerulion", fix_lib, extra)
                _run_one_traced(bin_path, env, out_dir, f"bgload_m{machine}_{label}_t{i}", attach_strace=True)
            print(f"  bgload {i+1}/{bg_iters} ({cpu_load_str()})", flush=True)
    finally:
        bg_proc.terminate()
        try:
            bg_proc.wait(timeout=3)
        except Exception:
            bg_proc.kill()
        Path("/tmp/bg_fsync_stress.dat").unlink(missing_ok=True)




def run_skip_empty(bin_path: str, out_dir: Path, fix_lib: str, skip_lib: str,
                   nofsync_so: str, pairs: int, nofsync_procs: int, machine: str) -> None:
    """Untraced: fix alternating with fix_skip_empty (pairs x 5 first replies each),
    then fix_nofsync (nofsync_procs x 5). Same program/disk as fix-11k in run 51026717261."""
    require_lib(fix_lib, "CERULION_EXTRA_LIB")
    require_lib(skip_lib, "CERULION_SKIP_EMPTY_LIB")
    if not Path(nofsync_so).is_file():
        raise RuntimeError(f"REQUIRED libnofsync.so missing: {nofsync_so}")

    def safe_cmd(cmd):
        try:
            return subprocess.run(cmd, text=True, capture_output=True, timeout=5).stdout.strip()
        except Exception as e:
            return f"err:{e}"

    cpu_model = ""
    for l in Path("/proc/cpuinfo").read_text(errors="replace").splitlines():
        if l.startswith("model name"):
            cpu_model = l.split(":", 1)[1].strip()
            break
    host = {
        "machine": machine, "cpu_model": cpu_model, "nproc": os.cpu_count(),
        "findmnt_tmp": findmnt_info("/tmp"),
        "lsblk": safe_cmd(["lsblk", "-o", "NAME,TYPE,SIZE,ROTA,MODEL,MOUNTPOINT"]),
        "runner_name": os.environ.get("RUNNER_NAME", ""),
        "pairs": pairs, "nofsync_procs": nofsync_procs,
    }
    (out_dir / f"host_info_m{machine}.json").write_text(json.dumps(host, indent=2))
    print(f"=== SKIP-EMPTY m{machine}: pairs={pairs} nofsync_procs={nofsync_procs} cpu={cpu_model} ===", flush=True)

    manifest = []

    def one(label: str, lib: str, extra: dict, t: int) -> None:
        set_iox2_root("disk")
        env = make_env("rmw_cerulion", lib, extra)
        t_start = time.time()
        rc = None
        timed_out = False
        try:
            p = subprocess.run(
                [bin_path, "--mode", "composed", "--nodes", "6", "--bg-topics", "207",
                 "--clients", "5", "--goals", "2", "--timeout-ms", "5000"],
                env=env, text=True, capture_output=True, timeout=180,
            )
            out_s, err_s, rc = p.stdout, p.stderr, p.returncode
        except subprocess.TimeoutExpired as e:
            timed_out = True
            out_s = e.stdout.decode(errors="replace") if isinstance(e.stdout, bytes) else (e.stdout or "")
            err_s = e.stderr.decode(errors="replace") if isinstance(e.stderr, bytes) else (e.stderr or "")
        tag = f"m{machine}_{label}_t{t}"
        (out_dir / f"{tag}.stdout.log").write_text(out_s)
        (out_dir / f"{tag}.stderr.log").write_text(err_s)
        g1 = sum(1 for l in out_s.splitlines() if l.startswith("GOAL ") and " g=1 " in l)
        manifest.append({"machine": machine, "label": label, "t": t, "rc": rc, "timed_out": timed_out,
                         "g1_lines": g1, "wall_s": round(time.time() - t_start, 2),
                         "nofsync_stats": "[NOFSYNC_STATS]" in err_s, "started": t_start})
        (out_dir / f"manifest_m{machine}.json").write_text(json.dumps(manifest, indent=1))

    for i in range(pairs):
        one("fix", fix_lib, {}, i)
        one("fix_skip_empty", skip_lib, {}, i)
        if (i + 1) % 10 == 0:
            print(f"  pairs {i + 1}/{pairs} ({cpu_load_str()})", flush=True)
    for j in range(nofsync_procs):
        one("fix_nofsync", fix_lib, {"LD_PRELOAD": nofsync_so}, j)
    print(f"  done m{machine}: {len(manifest)} processes", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bin_path")
    ap.add_argument("out_dir")
    ap.add_argument("--suite", choices=["11k-check", "11k", "disk-exp", "strace-proof", "leftover-test", "fsync-match-11k", "fix-11k", "fix-verify", "fix-schedstat", "trace-11k", "skip-empty", "leftover-service", "smoke"], default="11k")
    ap.add_argument("--iters", type=int, default=100)
    ap.add_argument("--shard", default="0")
    ap.add_argument("--machine", default="0")
    ap.add_argument("--pairs", type=int, default=25)
    ap.add_argument("--nofsync-procs", type=int, default=5)
    ap.add_argument("--bg-iters", type=int, default=5)
    ap.add_argument("--ctrl-iters", type=int, default=4)
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    ros_distro = os.environ.get("ROS_DISTRO", "unknown")
    main_lib = os.environ.get("CERULION_MAIN_LIB", "")
    v220_inst_lib = os.environ.get("CERULION_V220_INST_LIB", "")
    v220_pub_lib = os.environ.get("CERULION_V220_PUB_LIB", "")
    extra_lib = os.environ.get("CERULION_EXTRA_LIB", "")
    extra_label = os.environ.get("CERULION_EXTRA_LABEL", "cer_extra_11k")
    nofsync_so = os.environ.get("NOFSYNC_SO", "/tmp/libnofsync.so")

    print(f"=== Nav2 Repro suite={args.suite} distro={ros_distro} ulimit_n={ULIMIT_N} {cpu_load_str()} ===", flush=True)

    if args.suite == "skip-empty":
        run_skip_empty(args.bin_path, out_dir, os.environ.get("CERULION_EXTRA_LIB", ""),
                       os.environ.get("CERULION_SKIP_EMPTY_LIB", ""), nofsync_so,
                       args.pairs, args.nofsync_procs, args.machine)
        return
    if args.suite == "trace-11k":
        run_trace_11k(args.bin_path, out_dir, os.environ.get("CERULION_EXTRA_LIB", ""), nofsync_so,
                      args.iters, args.bg_iters, args.ctrl_iters, args.machine)
        return
    if args.suite == "fix-schedstat":
        run_fix_schedstat(args.bin_path, out_dir, os.environ.get("CERULION_EXTRA_LIB", ""), nofsync_so, args.iters)
        return
    if args.suite == "fix-11k":
        run_fix_11k(args.bin_path, out_dir, main_lib, os.environ.get("CERULION_EXTRA_LIB", ""),
                    nofsync_so, args.iters, args.machine)
        return
    if args.suite == "fix-verify":
        run_fix_verify(args.bin_path, out_dir, os.environ.get("CERULION_EXTRA_LIB", ""), args.machine)
        return
    if args.suite == "fsync-match-11k":
        run_fsync_match_11k(args.bin_path, out_dir, main_lib,
                            os.environ.get("FSYNC_TRACE_SO", "/tmp/libfsync_trace.so"),
                            nofsync_so, args.iters, args.machine)
        return
    if args.suite == "leftover-service":
        run_leftover_service(args.bin_path, out_dir, main_lib, v220_inst_lib,
                             os.environ.get("CERULION_CLI_MAIN", ""),
                             os.environ.get("CERULION_CLI_V220", ""))
        return
    if args.suite == "disk-exp":
        run_disk_exp(args.bin_path, out_dir, main_lib, nofsync_so, args.iters, args.shard)
        return
    if args.suite == "strace-proof":
        run_strace_proof(args.bin_path, out_dir, main_lib)
        return
    if args.suite == "leftover-test":
        run_leftover_test(args.bin_path, out_dir, main_lib, v220_inst_lib)
        return

    if args.suite == "11k-check":
        require_lib(main_lib, "CERULION_MAIN_LIB")
        r = run_composed(args.bin_path, out_dir, "check_11k",
                         make_env("rmw_cerulion", main_lib, {"CERULION_REPRO_TIMING": "1"}),
                         nodes=6, bg_topics=207, clients=1, goals=2, idle_ms=0, repeats=1, expect_timing=True)
        s = summarize_composed(r)
        print(f"11k-check: vmas={s['vmas']} fds={s['fds']} g1={s['g1_med_us']}us never_ok={s['never_ok']}", flush=True)
        if not (10500 <= s["vmas"] <= 11700):
            raise RuntimeError(f"11k-check FAILED: vmas={s['vmas']} outside [10500, 11700]!")
        if s["never_ok"] > 0:
            raise RuntimeError(f"11k-check FAILED: never_ok={s['never_ok']}!")
        return

    results_composed = []
    not_run = []

    if args.suite == "smoke":
        r = run_composed(args.bin_path, out_dir, "fastdds_smoke", make_env("rmw_fastrtps_cpp"),
                         nodes=3, bg_topics=2, clients=2, goals=2, idle_ms=0, repeats=2, expect_timing=False)
        results_composed.append(summarize_composed(r))
    elif args.suite == "11k":
        require_lib(main_lib, "CERULION_MAIN_LIB")
        require_lib(v220_inst_lib, "CERULION_V220_INST_LIB")

        # 6 nodes x 225 bg topics reaches Nav2's ~11,000 mapping count (not Nav2's node layout)
        for label, lib, extra_env, reps, expect_t in [
            ("cer_main_11k", main_lib, {"CERULION_REPRO_TIMING": "1"}, 20, True),
            ("cer_main_11k_skip_madvise", main_lib, {"CERULION_REPRO_TIMING": "1", "CERULION_REPRO_SKIP_MADVISE": "1"}, 20, True),
            ("cer_main_11k_notiming", main_lib, None, 5, False),
            ("cer_220_inst_11k", v220_inst_lib, {"CERULION_REPRO_TIMING": "1"}, 20, True),
        ]:
            r = run_composed(args.bin_path, out_dir, label,
                             make_env("rmw_cerulion", lib, extra_env),
                             nodes=6, bg_topics=207, clients=5, goals=2, idle_ms=0, repeats=reps, expect_timing=expect_t)
            results_composed.append(summarize_composed(r))

        if extra_lib and (Path(extra_lib) / "librmw_cerulion.so").is_file():
            r = run_composed(args.bin_path, out_dir, extra_label,
                             make_env("rmw_cerulion", extra_lib, {"CERULION_REPRO_TIMING": "1"}),
                             nodes=6, bg_topics=207, clients=5, goals=2, idle_ms=0, repeats=20, expect_timing=True)
            results_composed.append(summarize_composed(r))

        if v220_pub_lib and (Path(v220_pub_lib) / "librmw_cerulion.so").is_file():
            r = run_composed(args.bin_path, out_dir, "cer_220_pub_11k",
                             make_env("rmw_cerulion", v220_pub_lib),
                             nodes=6, bg_topics=207, clients=5, goals=2, idle_ms=0, repeats=5, expect_timing=False)
            results_composed.append(summarize_composed(r))
        else:
            not_run.append(f"cer_220_pub_11k: NOT RUN (public 2.2.0 not staged for {ros_distro})")

        r = run_composed(args.bin_path, out_dir, "fastdds_11k",
                         make_env("rmw_fastrtps_cpp"),
                         nodes=6, bg_topics=207, clients=5, goals=2, idle_ms=0, repeats=5, expect_timing=False)
        results_composed.append(summarize_composed(r))

    print("\n=== COMPOSED SUMMARY (us) ===")
    print(f"{'label':<28} {'n':>4} {'vmas':>6} {'fds':>6} {'g1_med':>8} {'g1_max':>8} {'>20m':>4} {'nev':>3} {'c1':>14} {'c2-5':>14}")
    for s in results_composed:
        print(f"{s['label']:<28} {s['n_first']:>4} {s['vmas']:>6} {s['fds']:>6} {s['g1_med_us']:>8} {s['g1_max_us']:>8} {s['over_20ms']:>4} {s['never_ok']:>3} {str(s['c1_med_max']):>14} {str(s['c25_med_max']):>14}")
    if not_run:
        print("\n=== NOT RUN ===")
        for nr in not_run:
            print(" ", nr)
    (out_dir / f"summary-{args.suite}.json").write_text(json.dumps({"composed": results_composed, "not_run": not_run}, indent=2))


if __name__ == "__main__":
    main()
