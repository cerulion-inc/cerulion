#!/usr/bin/env bash

set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends ros-jazzy-ros-gz-sim
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
which gz
gz sim --version
world=$(find /opt/ros/jazzy /usr -name empty.sdf 2>/dev/null | head -n 1 || true)
echo "world=${world:-none}"
if [ -z "$world" ]; then
  echo "empty world not found"
  exit 1
fi
# Finds a descendant of $1 (never $1/timeout or env) from /proc,
# preferring the process that has gz-sim mapped.
find_server_pid() {
  root="$1"
  desc=$(awk -v r="$root" "{
    s = \$0;
    sub(/^[^)]*\) /, \"\", s);
    split(s, f, \" \");
    p = FILENAME;
    sub(/^\/proc\//, \"\", p);
    sub(/\/stat$/, \"\", p);
    ppid[p] = f[2];
    pids[p] = 1;
  } END {
    seen[r] = 1;
    changed = 1;
    while (changed) {
      changed = 0;
      for (p in pids) {
        if (!(p in seen) && (ppid[p] in seen)) {
          seen[p] = 1;
          print p;
          changed = 1;
        }
      }
    }
  }" /proc/[0-9]*/stat 2>/dev/null || true)
  fallback=""
  for pid in $desc; do
    [ -r "/proc/$pid/comm" ] || continue
    comm=$(tr -d "\n" < "/proc/$pid/comm" 2>/dev/null || true)
    if [ "$comm" = "timeout" ] || [ "$comm" = "env" ]; then continue; fi
    if grep -qs "gz-sim" "/proc/$pid/maps" 2>/dev/null; then
      echo "$pid"
      return 0
    fi
    fallback="$pid"
  done
  if [ -n "$fallback" ]; then echo "$fallback"; fi
}
# Runs one attempt and records its own result line. The hook is
# preloaded only into the target, through env, so timeout itself
# never loads it. Output goes to files under /evidence; nothing is piped.
run_one() {
  label="$1"; lib="$2"; hook="$3"; kind="$4"; attempt="$5"; shift 5
  run_id="${HOST_ARCH}_${lib}_${kind}_${attempt}"
  out="/evidence/${run_id}.stdout"
  err="/evidence/${run_id}.stderr"
  maps_file="/evidence/${run_id}.maps"
  ld_prefix="/evidence/${run_id}.lddebug"
  rm -f "$out" "$err" "$maps_file" "${ld_prefix}".*
  # The kernel ring buffer drops old lines, so a line count
  # can shift. Compare kernel timestamps instead.
  kbefore=0
  if [ "$klog" = yes ]; then kbefore=$(dmesg 2>/dev/null | tail -n 1 | cut -d"]" -f1 | tr -d "[ "); fi
  hook_mapped=no; probe_method=none; target_pid=none; target_proc=none
  set +e
  if [ "$kind" = server ]; then
    probe_method=proc_maps
    if [ -n "$hook" ]; then
      timeout --signal=TERM --kill-after=5 8 env LD_PRELOAD="$hook" "$@" >"$out" 2>"$err" </dev/null &
    else
      timeout --signal=TERM --kill-after=5 8 "$@" >"$out" 2>"$err" </dev/null &
    fi
    tpid=$!
    spid=""
    for _poll in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
      if ! kill -0 "$tpid" 2>/dev/null; then break; fi
      cand=$(find_server_pid "$tpid")
      if [ -n "$cand" ] && grep -qs "gz-sim" "/proc/$cand/maps" 2>/dev/null; then
        spid="$cand"
        break
      fi
      sleep 0.25
    done
    if [ -z "$spid" ] && kill -0 "$tpid" 2>/dev/null; then
      spid=$(find_server_pid "$tpid")
    fi
    if [ -n "$spid" ] && [ -r "/proc/$spid/maps" ]; then
      target_pid="$spid"
      target_proc=$(tr -d "\n" < "/proc/$spid/comm" 2>/dev/null | tr " " "_" || echo unknown)
      cat "/proc/$spid/maps" > "$maps_file" 2>/dev/null || true
      if [ -n "$hook" ]; then
        if grep -qsF "$hook" "$maps_file"; then hook_mapped=yes; fi
      else
        if grep -qsE "/hooks/|libcerulion_heaphook" "$maps_file"; then hook_mapped=yes; fi
      fi
    fi
    wait "$tpid"
    rc=$?
  else
    probe_method=ld_debug_files
    if [ -n "$hook" ]; then
      timeout --signal=TERM --kill-after=5 8 env LD_DEBUG=files LD_DEBUG_OUTPUT="$ld_prefix" LD_PRELOAD="$hook" "$@" >"$out" 2>"$err" </dev/null
    else
      timeout --signal=TERM --kill-after=5 8 env LD_DEBUG=files LD_DEBUG_OUTPUT="$ld_prefix" "$@" >"$out" 2>"$err" </dev/null
    fi
    rc=$?
    ld_file=$(grep -l "gz-sim" "${ld_prefix}".* 2>/dev/null | head -n 1 || true)
    if [ -z "$ld_file" ]; then
      for f in "${ld_prefix}".*; do if [ -r "$f" ]; then ld_file="$f"; break; fi; done
    fi
    if [ -n "$ld_file" ] && [ -r "$ld_file" ]; then
      target_pid="${ld_file##*.}"
      target_proc=$(awk "/needed by/{gsub(/\[0\]/, \"\"); print \$NF; exit}" "$ld_file" 2>/dev/null | xargs -r basename 2>/dev/null || echo unknown)
      if [ -z "$target_proc" ]; then target_proc=unknown; fi
      if [ -n "$hook" ]; then
        if grep -qsF "$hook" "$ld_file"; then hook_mapped=yes; fi
      else
        if grep -qsE "/hooks/|libcerulion_heaphook" "$ld_file"; then hook_mapped=yes; fi
      fi
    fi
  fi
  set -e
  timed_out=no; signal=none; started=n/a
  if [ "$rc" -eq 124 ] || [ "$rc" -eq 137 ]; then
    timed_out=yes
  elif [ "$rc" -gt 128 ] && [ "$rc" -lt 192 ]; then
    signal=$((rc - 128))
  fi
  if [ "$kind" = server ]; then
    started=no
    if grep -qs "Gazebo Sim Server" "$out" "$err"; then started=yes; fi
  fi
  verdict=fail
  if [ "$lib" = old ] && [ "$HOST_ARCH" != x86_64 ]; then
    verdict=recorded
  elif [ "$lib" = old ]; then
    # Published 2.2.0 on x86_64 must die of SIGSEGV specifically.
    if [ "$rc" -eq 139 ] && [ "$timed_out" = no ]; then verdict=pass; fi
  elif [ "$kind" = version ]; then
    if [ "$rc" -eq 0 ] && [ "$timed_out" = no ]; then
      if [ "$lib" = new ] && [ "$hook_mapped" = yes ]; then verdict=pass; fi
      if [ "$lib" = none ] && [ "$hook_mapped" = no ]; then verdict=pass; fi
    fi
  else
    # The server keeps running, so it must still be up at the
    # timeout, must show that it started, and must match hook_mapped.
    if [ "$rc" -eq 124 ] && [ "$started" = yes ]; then
      if [ "$lib" = new ] && [ "$hook_mapped" = yes ]; then verdict=pass; fi
      if [ "$lib" = none ] && [ "$hook_mapped" = no ]; then verdict=pass; fi
    fi
  fi
  echo "RUN arch=$HOST_ARCH library=$lib command=$kind attempt=$attempt exit=$rc signal=$signal timed_out=$timed_out server_started=$started hook_mapped=$hook_mapped probe_method=$probe_method target_pid=$target_pid target_proc=$target_proc verdict=$verdict"
  # Name the process that took the signal, from the kernel
  # log. GNU timeout re-raises a child signal on itself, so
  # the shell "Segmentation fault" line names timeout even
  # when the target crashed. The kernel "segfault at" line
  # names the process that faulted; timeout can add a
  # "potentially unexpected fatal signal" line of its own.
  if [ "$signal" != none ]; then
    if [ "$klog" = yes ]; then
      crashes=$(dmesg 2>/dev/null | awk -v b="$kbefore" "{ t = \$1; gsub(/[\[\]]/, \"\", t); if (t + 0 > b + 0) print }" | grep -E "segfault at|fatal signal" || true)
      if [ -n "$crashes" ]; then
        while IFS= read -r line; do echo "  kernel: $line"; done <<< "$crashes"
      else
        echo "  kernel: no crash line recorded"
      fi
    else
      echo "  kernel: log not readable here, crashing process not named"
    fi
  fi
  if [ "$verdict" = fail ]; then
    fail=1
    echo "  stdout tail:"; tail -n 15 "$out" || true
    echo "  stderr tail:"; tail -n 15 "$err" || true
  fi
}
run_5() {
  label="$1"; lib="$2"; hook="$3"; kind="$4"; shift 4
  i=1
  while [ "$i" -le 5 ]; do
    run_one "$label" "$lib" "$hook" "$kind" "$i" "$@"
    i=$((i + 1))
  done
}
fail=0
klog=no
if dmesg >/dev/null 2>&1; then klog=yes; fi
echo "kernel log readable=$klog"
# Controls: timeout, env and a trivial target must run fine with
# each hook preloaded into the target only.
for lib in old new; do
  hook="/hooks/$lib.so"
  set +e
  timeout 8 env LD_PRELOAD="$hook" true; rc_true=$?
  timeout 8 env LD_PRELOAD="$hook" env true; rc_env=$?
  env LD_PRELOAD="$hook" true; rc_envtrue=$?
  set -e
  echo "CONTROL arch=$HOST_ARCH library=$lib command=[timeout 8 env LD_PRELOAD=<hook> true] exit=$rc_true"
  echo "CONTROL arch=$HOST_ARCH library=$lib command=[timeout 8 env LD_PRELOAD=<hook> env true] exit=$rc_env"
  echo "CONTROL arch=$HOST_ARCH library=$lib command=[env LD_PRELOAD=<hook> true] exit=$rc_envtrue"
  if [ "$rc_true" -ne 0 ] || [ "$rc_env" -ne 0 ] || [ "$rc_envtrue" -ne 0 ]; then
    echo "control failed: timeout/env/true do not run cleanly with the $lib hook"
    fail=1
  fi
done
run_5 version-nohook none "" version gz sim --version
run_5 version-old old /hooks/old.so version gz sim --version
run_5 version-new new /hooks/new.so version gz sim --version
run_5 empty-nohook none "" server gz sim -s -r -v 3 "$world"
run_5 empty-old old /hooks/old.so server gz sim -s -r -v 3 "$world"
run_5 empty-new new /hooks/new.so server gz sim -s -r -v 3 "$world"
chmod -R a+rX /evidence || true
exit "$fail"
            
