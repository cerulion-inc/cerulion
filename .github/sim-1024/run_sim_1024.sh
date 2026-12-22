#!/usr/bin/env bash
# Combined build (47b66b38) Nav2 TB3 simulation runs at hard+soft ulimit -n 1024 with normal cerulion preload ON.
# Usage:
#   run_sim_1024.sh preflight <logs_dir>
#   run_sim_1024.sh main5 <humble|jazzy> <logs_dir>
#   run_sim_1024.sh late_peer <humble|jazzy> <logs_dir>
set -uo pipefail
MODE="${1:?mode (preflight|main5|late_peer)}"

cleanup_all() {
  local pat='component_container_isolated|gzserver|gz sim|ruby.*gz|ros2 launch|parameter_bridge|robot_state_publisher|spawn_entity|rviz2|v220_peer|probe_pe_slots|Xvfb|nav2_bringup'
  local pid exe cmd
  for pid in $(pgrep -f "$pat" 2>/dev/null || true); do
    [ "$pid" = "$$" ] && continue
    [ "$pid" = "$PPID" ] && continue
    cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)
    case "$cmd" in *run_sim_1024.sh*|*pgrep*) continue ;; esac
    exe=$(readlink "/proc/$pid/exe" 2>/dev/null || true)
    case "$exe" in *pgrep) continue ;; esac
    kill -9 "$pid" 2>/dev/null || true
  done
  sleep 1
  rm -rf /dev/shm/iox2* /dev/shm/cer_* /tmp/iceoryx2 2>/dev/null || true
}

list_leftover_ros_procs() {
  local pat='component_container_isolated|gzserver|gz sim|ruby.*gz|ros2 launch|parameter_bridge|robot_state_publisher|spawn_entity|rviz2|v220_peer|probe_pe_slots|nav2_bringup'
  local pid cmd
  for pid in $(pgrep -f "$pat" 2>/dev/null || true); do
    [ "$pid" = "$$" ] && continue
    [ "$pid" = "$PPID" ] && continue
    cmd=$(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null || true)
    [ -z "$cmd" ] && continue
    case "$cmd" in *run_sim_1024.sh*|*pgrep*) continue ;; esac
    printf '  pid=%s cmd=%s\n' "$pid" "$cmd"
  done
}

verify_clean_state() {
  local label="$1" out="$2"
  local shm_left iox_left leftovers ros_left
  shm_left=$(ls -A /dev/shm 2>/dev/null | grep -E '^(iox2|cer_)' | wc -l || true)
  iox_left=$( [ -d /tmp/iceoryx2 ] && find /tmp/iceoryx2 -mindepth 1 2>/dev/null | wc -l || echo 0 )
  leftovers=$(list_leftover_ros_procs)
  if [ -n "$leftovers" ]; then
    ros_left=$(printf '%s\n' "$leftovers" | wc -l)
  else
    ros_left=0
  fi
  echo "clean_check[$label]: shm_left=$shm_left tmp_iceoryx2_left=$iox_left ros_procs_left=$ros_left" | tee -a "$out"
  if [ "$shm_left" -ne 0 ] || [ "$iox_left" -ne 0 ] || [ "$ros_left" -ne 0 ]; then
    echo "FATAL: dirty state before $label" | tee -a "$out"
    if [ -n "$leftovers" ]; then
      echo "leftover processes:" | tee -a "$out"
      printf '%s\n' "$leftovers" | tee -a "$out"
    fi
    return 1
  fi
  return 0
}

read_pe_max_subscribers() {
  local svc_dir="${1:-/tmp/iceoryx2/services}"
  local val=""
  if [ -d "$svc_dir" ]; then
    local sf
    sf=$(grep -rl '/parameter_events/data' "$svc_dir" 2>/dev/null | head -n 1 || true)
    if [ -n "$sf" ]; then
      val=$(grep -E 'max_subscribers' "$sf" | head -n 1 | grep -oE '[0-9]+' || true)
    fi
  fi
  echo "${val:-NONE}"
}

if [ "$MODE" = "preflight" ]; then
  LOGS="$(realpath -m "${2:?logs}")"
  mkdir -p "$LOGS"
  OUT="$LOGS/preflight.txt"
  : > "$OUT"
  cleanup_all
  echo "=== 1. clean state must pass ===" | tee -a "$OUT"
  verify_clean_state "clean_baseline" "$OUT" || exit 1

  echo "=== 2. deliberate leftover process must be caught and printed ===" | tee -a "$OUT"
  bash -c 'exec -a component_container_isolated sleep 60' &
  sleep 0.5
  if verify_clean_state "deliberate_leftover" "$OUT"; then
    echo "FATAL: verify_clean_state missed deliberate leftover!" | tee -a "$OUT"
    exit 1
  fi
  echo "OK: deliberate leftover caught as expected" | tee -a "$OUT"

  echo "=== 3. cleanup_all must clear leftover and pass ===" | tee -a "$OUT"
  cleanup_all
  verify_clean_state "after_cleanup" "$OUT" || exit 1

  echo "=== 4. read_pe_max_subscribers on iceoryx2 service file format ===" | tee -a "$OUT"
  mkdir -p /tmp/iceoryx2/services
  cat > /tmp/iceoryx2/services/test.service <<'EOF'
service_name = "/parameter_events/data"
max_subscribers = 32
EOF
  got=$(read_pe_max_subscribers /tmp/iceoryx2/services)
  echo "slot_reader_got=$got" | tee -a "$OUT"
  rm -rf /tmp/iceoryx2
  [ "$got" = "32" ] || { echo "FATAL: slot reader returned $got" | tee -a "$OUT"; exit 1; }
  echo "PREFLIGHT_OK" | tee -a "$OUT"
  exit 0
fi

DISTRO="${2:?distro}"
LOGS="$(realpath -m "${3:?logs}")"
TARGET_RUNS="${TARGET_RUNS:-5}"
MAX_REPLACEMENTS="${MAX_REPLACEMENTS:-3}"
mkdir -p "$LOGS"

unset CERULION_RMW_SLICE_CEILING CERULION_ROS2_PRELOAD || true
export TURTLEBOT3_MODEL=waffle
export LIBGL_ALWAYS_SOFTWARE=1
if [ "$DISTRO" = "humble" ]; then
  export GAZEBO_MODEL_PATH="/opt/ros/humble/share/turtlebot3_gazebo/models"
else
  export GZ_SIM_RESOURCE_PATH="/opt/ros/jazzy/share/nav2_minimal_tb3_sim/models:/opt/ros/jazzy/share"
fi

CERULION_BIN="/tmp/prefix_fix/bin/cerulion"
SUM="$LOGS/summary-${MODE}.txt"
: > "$SUM"
{
  echo "mode=$MODE distro=$DISTRO arch=$(uname -m)"
  echo "container default ulimit_n soft=$(ulimit -Sn) hard=$(ulimit -Hn)"
  echo "vm.max_map_count=$(cat /proc/sys/vm/max_map_count 2>/dev/null)"
  df -k /dev/shm | tail -n 1
} | tee -a "$SUM"

LD_LIBRARY_PATH_ORIG="${LD_LIBRARY_PATH:-}"
AMENT_PREFIX_PATH_ORIG="${AMENT_PREFIX_PATH:-}"

set_v220_env() {
  export RMW_IMPLEMENTATION=rmw_cerulion
  export LD_LIBRARY_PATH="/tmp/prefix_220/lib:${LD_LIBRARY_PATH_ORIG:-}"
  export AMENT_PREFIX_PATH="/tmp/prefix_220:${AMENT_PREFIX_PATH_ORIG:-}"
  unset LD_PRELOAD CERULION_ROS2_PRELOAD || true
}

prove_prelaunch_32_slots() {
  local tag="$1" out="$LOGS/${tag}_slot_probe.txt"
  : > "$out"
  cleanup_all
  verify_clean_state "${tag}_before_probe" "$out" || return 1
  (
    export RMW_IMPLEMENTATION=rmw_cerulion
    export LD_LIBRARY_PATH="/tmp/prefix_fix/bin:${LD_LIBRARY_PATH_ORIG:-}"
    export AMENT_PREFIX_PATH="/tmp/prefix_fix:${AMENT_PREFIX_PATH_ORIG:-}"
    export LD_PRELOAD="/tmp/prefix_fix/bin/libcerulion_heaphook.so"
    exec python3 /tmp/probe_pe_slots.py
  ) > "$LOGS/${tag}_probe_proc.log" 2>&1 &
  local ppid=$!
  local w=0 slots="NONE"
  while [ "$w" -lt 30 ]; do
    slots=$(read_pe_max_subscribers)
    if [ "$slots" != "NONE" ]; then
      grep -rl '/parameter_events/data' /tmp/iceoryx2/services 2>/dev/null | head -n 1 | xargs -r grep -E 'service_name|max_subscribers' >> "$out" || true
      break
    fi
    sleep 0.5
    w=$((w + 1))
  done
  kill -TERM "$ppid" 2>/dev/null || true
  wait "$ppid" 2>/dev/null || true
  echo "prelaunch_probe[$tag]: /parameter_events max_subscribers=$slots" | tee -a "$out" >> "$SUM"
  cleanup_all
  verify_clean_state "${tag}_after_probe" "$out" || return 1
  if [ "$slots" != "32" ]; then
    echo "FATAL: prelaunch /parameter_events max_subscribers=$slots (expected 32)" | tee -a "$out" >> "$SUM"
    return 1
  fi
  return 0
}

find_gz_pid() {
  local p
  p=$(pgrep -f 'gzserver' | head -n 1 || true)
  if [ -z "$p" ]; then
    for cand in $(pgrep -f 'gz sim|ruby.*gz' 2>/dev/null || true); do
      if grep -qs 'gz-sim' "/proc/$cand/maps" 2>/dev/null; then
        p="$cand"
        break
      fi
    done
  fi
  echo "$p"
}

record_proc_proof() {
  local label="$1" pid="$2" out="$3"
  {
    echo "--- $label pid=${pid:-NONE} ---"
    if [ -n "$pid" ] && [ -d "/proc/$pid" ]; then
      echo "cmdline: $(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null | cut -c1-200)"
      echo "open_fds: $(ls /proc/$pid/fd 2>/dev/null | wc -l)"
      echo "limits: $(grep 'Max open files' /proc/$pid/limits 2>/dev/null)"
      echo "environ_LD_PRELOAD: $(tr '\0' '\n' < /proc/$pid/environ 2>/dev/null | grep '^LD_PRELOAD=' || echo '<unset>')"
      echo "maps_heaphook: $(grep -m2 'libcerulion_heaphook' /proc/$pid/maps 2>/dev/null || echo '<not mapped>')"
      echo "maps_rmw: $(grep -m1 'librmw_cerulion' /proc/$pid/maps 2>/dev/null || echo '<not mapped>')"
    fi
  } >> "$out"
}

warmup_sim() {
  if [ "$DISTRO" != "humble" ]; then
    echo "warm-up: skipped on $DISTRO" | tee -a "$SUM"
    return 0
  fi
  local log="$LOGS/warmup_sim.log"
  local t0=$SECONDS
  cleanup_all
  (
    unset RMW_IMPLEMENTATION LD_PRELOAD || true
    exec gzserver -s libgazebo_ros_init.so -s libgazebo_ros_factory.so /opt/ros/humble/share/nav2_bringup/worlds/world_only.model
  ) > "$log" 2>&1 &
  local spid=$!
  local ready=no w=0
  while [ "$w" -lt 90 ]; do
    if (unset RMW_IMPLEMENTATION LD_PRELOAD; timeout 5 ros2 service list 2>/dev/null | grep -qx /spawn_entity); then ready=yes; break; fi
    sleep 1
    w=$((w + 1))
  done
  kill -INT "$spid" 2>/dev/null || true
  sleep 3
  cleanup_all
  echo "warm-up: simulator only, stock RMW, ready=$ready after $((SECONDS - t0)) s" | tee -a "$SUM"
}

is_gz_xacro_race() {
  local L="$1"
  local unable_line gz_line xacro_line
  unable_line=$(grep -n -m1 "Unable to find or download file" "$L" | cut -d: -f1)
  gz_line=$(grep -n -m1 -E "\[ERROR\] \[gz-[0-9]+\]: process has died" "$L" | cut -d: -f1)
  xacro_line=$(grep -n -m1 -E "\[INFO\] \[xacro-[0-9]+\]: process has finished cleanly" "$L" | cut -d: -f1)
  if [ -n "$unable_line" ] && [ -n "$gz_line" ] && [ -n "$xacro_line" ] && [ "$gz_line" -lt "$xacro_line" ]; then
    return 0
  fi
  return 1
}

run_one() {
  local tag="$1" with_late_peer="${2:-no}"
  local launch_log="$LOGS/${tag}_launch.log"
  local goal_log="$LOGS/${tag}_goal.log"
  local misses_log="$LOGS/${tag}_guard_wake_misses.txt"
  local proof_log="$LOGS/${tag}_proc_proof.txt"
  local nav2_peak_file="$LOGS/${tag}_nav2_peak_fds.txt"
  local gz_peak_file="$LOGS/${tag}_gz_peak_fds.txt"
  local live_slots_file="$LOGS/${tag}_live_slots.txt"
  local v220_log="$LOGS/${tag}_v220.log"
  : > "$misses_log"
  : > "$proof_log"
  echo "0" > "$nav2_peak_file"
  echo "0" > "$gz_peak_file"
  echo "NONE" > "$live_slots_file"

  prove_prelaunch_32_slots "$tag" || return 2

  (
    ulimit -S -n 1024
    ulimit -H -n 1024
    export CERULION_GUARD_WAKE_MISSES_OUT="$misses_log"
    if [ "${ENABLE_ACK_TRACE:-0}" = "1" ]; then
      mkdir -p "$LOGS/${tag}_traces"
      export CERULION_ACK_TRACE_DIR="$LOGS/${tag}_traces"
    fi
    unset CERULION_ROS2_PRELOAD CERULION_RMW_SLICE_CEILING || true
    echo "launch ulimit_n soft=$(ulimit -Sn) hard=$(ulimit -Hn)"
    exec xvfb-run -a "$CERULION_BIN" ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=True
  ) > "$launch_log" 2>&1 &
  local lpid=$!

  (
    npeak=0
    gpeak=0
    proof_done=0
    slots_done=0
    while true; do
      npid=$(pgrep -f component_container_isolated | head -n 1 || true)
      if [ -n "$npid" ] && [ -d "/proc/$npid/fd" ]; then
        cur=$(ls "/proc/$npid/fd" 2>/dev/null | wc -l)
        if [ "$cur" -gt "$npeak" ]; then
          npeak="$cur"
          echo "$npeak" > "$nav2_peak_file"
        fi
        if [ "$slots_done" -eq 0 ]; then
          ls_val=$(read_pe_max_subscribers)
          if [ "$ls_val" != "NONE" ]; then
            echo "$ls_val" > "$live_slots_file"
            slots_done=1
          fi
        fi
      fi
      gpid=$(find_gz_pid)
      if [ -n "$gpid" ] && [ -d "/proc/$gpid/fd" ]; then
        gcur=$(ls "/proc/$gpid/fd" 2>/dev/null | wc -l)
        if [ "$gcur" -gt "$gpeak" ]; then
          gpeak="$gcur"
          echo "$gpeak" > "$gz_peak_file"
        fi
      fi
      if [ "$proof_done" -eq 0 ] && [ -n "$npid" ] && [ -n "$gpid" ]; then
        record_proc_proof "nav2_container" "$npid" "$proof_log"
        record_proc_proof "gzserver" "$gpid" "$proof_log"
        record_proc_proof "rviz2" "$(pgrep -f rviz2 | head -n 1 || true)" "$proof_log"
        proof_done=1
      fi
      sleep 1
    done
  ) &
  local samp_pid=$!

  local peer_pid=""
  if [ "$with_late_peer" = "yes" ]; then
    (
      w=0
      while [ "$w" -lt 90 ]; do
        if grep -q "Managed nodes are active" "$launch_log" 2>/dev/null; then
          break
        fi
        sleep 1
        w=$((w + 1))
      done
      echo "starting v220_peer after ${w}s (nav2 active)" >> "$v220_log"
      set_v220_env
      exec python3 /tmp/v220_peer.py
    ) >> "$v220_log" 2>&1 &
    peer_pid=$!
  fi

  (
    ulimit -S -n 1024
    ulimit -H -n 1024
    export CERULION_GUARD_WAKE_MISSES_OUT="$misses_log"
    if [ "${ENABLE_ACK_TRACE:-0}" = "1" ]; then
      mkdir -p "$LOGS/${tag}_traces"
      export CERULION_ACK_TRACE_DIR="$LOGS/${tag}_traces"
    fi
    unset CERULION_ROS2_PRELOAD CERULION_RMW_SLICE_CEILING || true
    export RMW_IMPLEMENTATION=rmw_cerulion
    export LD_LIBRARY_PATH="/tmp/prefix_fix/bin:${LD_LIBRARY_PATH_ORIG:-}"
    export AMENT_PREFIX_PATH="/tmp/prefix_fix:${AMENT_PREFIX_PATH_ORIG:-}"
    export LD_PRELOAD="/tmp/prefix_fix/bin/libcerulion_heaphook.so"
    timeout 300 python3 /tmp/nav2_goal_runner.py "${tag}"
  ) > "$goal_log" 2>&1 || true

  if [ ! -s "$proof_log" ]; then
    record_proc_proof "nav2_container" "$(pgrep -f component_container_isolated | head -n 1 || true)" "$proof_log"
    record_proc_proof "gzserver" "$(find_gz_pid)" "$proof_log"
    record_proc_proof "rviz2" "$(pgrep -f rviz2 | head -n 1 || true)" "$proof_log"
  fi
  if [ "$with_late_peer" = "yes" ] && [ -n "$peer_pid" ]; then
    record_proc_proof "v220_peer" "$peer_pid" "$proof_log"
  fi

  kill "$samp_pid" 2>/dev/null || true
  if [ "${ENABLE_ACK_TRACE:-0}" = "1" ]; then
    npid=$(pgrep -f component_container_isolated | head -n 1 || true)
    if [ -n "$npid" ]; then
      kill -INT "$npid" 2>/dev/null || true
      for _w in $(seq 1 60); do
        ls "$LOGS/${tag}_traces/trace-${npid}-"*.tsv >/dev/null 2>&1 && break
        sleep 0.1
      done
    fi
  fi
  kill -INT "$lpid" ${peer_pid:+"$peer_pid"} 2>/dev/null || true
  sleep 4
  cleanup_all
  return 0
}

summarize_run() {
  local tag="$1"
  local L="$LOGS/${tag}_launch.log"
  local G="$LOGS/${tag}_goal.log"
  local M="$LOGS/${tag}_guard_wake_misses.txt"
  local P="$LOGS/${tag}_proc_proof.txt"
  local nav2_peak gz_peak live_slots nodes_loaded failed_load slot_errs died_before emfile acks goal_to misses nav2_lim gz_lim
  nav2_peak=$(cat "$LOGS/${tag}_nav2_peak_fds.txt" 2>/dev/null || echo 0)
  gz_peak=$(cat "$LOGS/${tag}_gz_peak_fds.txt" 2>/dev/null || echo 0)
  live_slots=$(cat "$LOGS/${tag}_live_slots.txt" 2>/dev/null || echo NONE)
  nodes_loaded=$(grep -c -E "Found class:|Loaded node" "$L" || true)
  failed_load=$(grep -c "Failed to load node" "$L" || true)
  slot_errs=$(grep -c -E "ExceedsMaxSupportedSubscribers|subscriber slots are attached" "$L" || true)
  local shutline
  shutline=$(grep -n -m1 -E "user interrupted|signal_handler" "$L" | cut -d: -f1 || true)
  if [ -n "$shutline" ]; then
    died_before=$(head -n "$shutline" "$L" | grep -c "process has died" || true)
  else
    died_before=$(grep -c "process has died" "$L" || true)
  fi
  emfile=$(grep -ci -E "Too many open files|EMFILE" "$L" || true)
  acks=$(grep -c 'acknowledge goal request' "$L" || true)
  goal_to=$(grep -c -E 'GOAL_TIMEOUT|status=TIMEOUT|status=NO_ODOM' "$G" || true)
  misses=$(grep -c 'event=miss' "$M" || true)
  nav2_lim=$(awk '/--- nav2_container/{f=1} f && /limits:/{print $0; exit}' "$P" 2>/dev/null || echo "none")
  gz_lim=$(awk '/--- gzserver/{f=1} f && /limits:/{print $0; exit}' "$P" 2>/dev/null || echo "none")
  local line
  line=$(grep '^GOAL_RESULT ' "$G" | tail -n 1 || true)
  [ -z "$line" ] && line="GOAL_RESULT run=${tag} status=NO_OUTPUT"
  echo "$line live_pe_slots=$live_slots nodes_loaded=$nodes_loaded failed_load=$failed_load slot_errs=$slot_errs died_before_shut=$died_before emfile=$emfile nav2_peak_fds=$nav2_peak gz_peak_fds=$gz_peak goal_timeouts=$goal_to ack_timeouts=$acks missed_wakes=$misses"
  echo "  nav2_limits: $nav2_lim | gz_limits: $gz_lim" >> "$SUM"
}

if [ "$MODE" = "main5" ]; then
  # Confirm ZERO v2.2.0 files/binaries on the machine before the 5 counted runs
  if [ -e /tmp/prefix_220 ] || [ -e /tmp/wt_220 ] || [ -e /tmp/v220_peer.py ]; then
    echo "FATAL: v2.2.0 files present before main 5 runs!" | tee -a "$SUM"
    exit 1
  fi
  echo "v220_absence_check=CLEAN (no /tmp/prefix_220, /tmp/wt_220, or /tmp/v220_peer.py)" | tee -a "$SUM"

  warmup_sim
  : > "$LOGS/valid_results.txt"
  : > "$LOGS/replaced_runs.txt"
  : > "$LOGS/all_attempts.txt"

  valid=0
  replacements=0
  attempt=0

  while [ "$valid" -lt "$TARGET_RUNS" ]; do
    attempt=$((attempt + 1))
    tag="run_attempt${attempt}"
    rc=0
    run_one "$tag" no || rc=$?
    if [ "$rc" -eq 2 ]; then
      echo "FATAL: prelaunch 32-slot probe failed on $tag" | tee -a "$SUM"
      exit 1
    fi
    L="$LOGS/${tag}_launch.log"
    G="$LOGS/${tag}_goal.log"
    live_slots=$(cat "$LOGS/${tag}_live_slots.txt" 2>/dev/null || echo NONE)
    failed_load=$(grep -c "Failed to load node" "$L" || true)
    summary=$(summarize_run "$tag")
    if is_gz_xacro_race "$L" && [ "$replacements" -lt "$MAX_REPLACEMENTS" ]; then
      replacements=$((replacements + 1))
      echo "REPLACED attempt=$attempt $summary" | tee -a "$LOGS/replaced_runs.txt" >> "$LOGS/all_attempts.txt"
      continue
    fi
    valid=$((valid + 1))
    echo "VALID idx=$valid attempt=$attempt $summary" | tee -a "$LOGS/valid_results.txt" >> "$LOGS/all_attempts.txt"
    if [ "$live_slots" != "32" ]; then
      echo "FATAL: live /parameter_events max_subscribers=$live_slots (expected 32) on $tag" | tee -a "$SUM"
      exit 1
    fi
    if [ "$valid" -eq 1 ]; then
      if ! grep -q "status=SUCCEEDED" "$G" || [ "$failed_load" -ne 0 ]; then
        echo "FATAL: first valid run failed gate (failed_load=$failed_load, $summary); stopping before remaining 4" | tee -a "$SUM"
        exit 1
      fi
    fi
  done

  ok=$(grep -c "status=SUCCEEDED" "$LOGS/valid_results.txt" || true)
  {
    echo "##### MAIN 5 SUMMARY ($DISTRO, 47b66b38, hard+soft ulimit -n 1024, preload ON, NO 2.2.0 files/peer)"
    echo "report: $ok of $TARGET_RUNS valid runs SUCCEEDED, plus $replacements replaced (attempts=$attempt)"
    cat "$LOGS/valid_results.txt"
    echo "--- replaced ---"
    cat "$LOGS/replaced_runs.txt"
    echo "--- sample proc proof (first valid attempt) ---"
    cat "$LOGS/run_attempt1_proc_proof.txt" 2>/dev/null || true
  } | tee -a "$SUM"

  if [ "$ok" -ne "$TARGET_RUNS" ]; then
    echo "FAIL: only $ok of $TARGET_RUNS main runs SUCCEEDED" | tee -a "$SUM"
    exit 1
  fi
  exit 0
fi

if [ "$MODE" = "late_peer" ]; then
  echo "##### SEPARATE LATE-PEER RUN ($DISTRO, v2.2.0 built AFTER main 5, started after Nav2 active)" | tee -a "$SUM"
  run_one "late_peer_run" yes || true
  peer_summary=$(summarize_run "late_peer_run")
  peer_started=$(grep -c "v220_peer started" "$LOGS/late_peer_run_v220.log" || true)
  peer_errs=$(grep -ci -E "error|exception|ExceedsMaxSupportedSubscribers|Traceback" "$LOGS/late_peer_run_v220.log" || true)
  {
    echo "LATE_PEER $peer_summary peer_started=$peer_started peer_errs=$peer_errs"
    echo "--- late_peer v220 log ---"
    cat "$LOGS/late_peer_run_v220.log" 2>/dev/null || true
  } | tee -a "$SUM"
  exit 0
fi
