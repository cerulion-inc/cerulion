#!/usr/bin/env bash
# Combined build Nav2 TB3 simulation runs at hard+soft ulimit -n 1024 with normal cerulion preload ON.
# Usage: run_nav2_1024.sh <humble|jazzy> <logs_dir> [count]
set -uo pipefail
DISTRO="${1:?distro}"
LOGS="$(realpath -m "${2:?logs}")"
TARGET_RUNS="${3:-5}"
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
SUM="$LOGS/summary-nav2.txt"
: > "$SUM"
{
  echo "distro=$DISTRO target_runs=$TARGET_RUNS max_replacements=$MAX_REPLACEMENTS arch=$(uname -m)"
  echo "container default ulimit_n soft=$(ulimit -Sn) hard=$(ulimit -Hn)"
  echo "vm.max_map_count=$(cat /proc/sys/vm/max_map_count 2>/dev/null)"
  df -k /dev/shm | tail -n 1
  ls -la /tmp/prefix_fix/bin/
} | tee -a "$SUM"

LD_LIBRARY_PATH_ORIG="${LD_LIBRARY_PATH:-}"
AMENT_PREFIX_PATH_ORIG="${AMENT_PREFIX_PATH:-}"

set_v220_env() {
  export RMW_IMPLEMENTATION=rmw_cerulion
  export LD_LIBRARY_PATH="/tmp/prefix_220/lib:${LD_LIBRARY_PATH_ORIG:-}"
  export AMENT_PREFIX_PATH="/tmp/prefix_220:${AMENT_PREFIX_PATH_ORIG:-}"
  unset LD_PRELOAD CERULION_ROS2_PRELOAD || true
}

cleanup_all() {
  local pat='nav2_|/opt/ros/[^ ]*/lib/|gzserver|gz sim|ruby.*gz|ros2 launch|parameter_bridge|component_container|robot_state_publisher|spawn_entity|rviz2|v220_peer|Xvfb'
  local pid exe
  for pid in $(pgrep -f "$pat" 2>/dev/null); do
    [ "$pid" = "$$" ] && continue
    exe=$(readlink "/proc/$pid/exe" 2>/dev/null || true)
    case "$exe" in *bash|*pkill|*pgrep) continue ;; esac
    kill -9 "$pid" 2>/dev/null || true
  done
  sleep 1
  rm -rf /dev/shm/iox2* /dev/shm/cer_* /tmp/iceoryx2 2>/dev/null || true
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
      echo "maps_heaphook: $(grep -m3 'libcerulion_heaphook' /proc/$pid/maps 2>/dev/null || echo '<not mapped>')"
      echo "maps_rmw: $(grep -m1 'librmw_cerulion' /proc/$pid/maps 2>/dev/null || echo '<not mapped>')"
    fi
  } >> "$out"
}

snapshot_procs() {
  local out="$1"
  {
    echo "time=$(date -u +%H:%M:%S)"
    printf '%-8s %-8s %-8s %-8s %-10s %-10s %s\n' pid ppid fds maps threads rss_kb cmd
    for p in /proc/[0-9]*; do
      local pid="${p#/proc/}"
      local cmd
      cmd=$(tr '\0' ' ' < "$p/cmdline" 2>/dev/null | cut -c1-220)
      [ -z "$cmd" ] && continue
      case "$cmd" in
        *ros2*|*gz*|*nav2*|*component_container*|*rviz2*|*v220_peer*|*amcl*|*planner*|*controller*|*bt_navigator*|*map_server*|*lifecycle*|*robot_state*|*parameter_bridge*|*spawn*|*goal_runner*) ;;
        *) continue ;;
      esac
      local fds maps threads ppid rss lim
      fds=$(ls "$p/fd" 2>/dev/null | wc -l)
      maps=$(wc -l < "$p/maps" 2>/dev/null)
      threads=$(awk '/^Threads:/{print $2}' "$p/status" 2>/dev/null)
      ppid=$(awk '/^PPid:/{print $2}' "$p/status" 2>/dev/null)
      rss=$(awk '/^VmRSS:/{print $2}' "$p/status" 2>/dev/null)
      lim=$(awk '/Max open files/{print $4"/"$5}' "$p/limits" 2>/dev/null)
      printf '%-8s %-8s %-8s %-8s %-10s %-10s ulimit=%s %s\n' "$pid" "$ppid" "$fds" "$maps" "$threads" "$rss" "$lim" "$cmd"
    done
  } > "$out"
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
  local tag="$1"
  local launch_log="$LOGS/${tag}_launch.log"
  local goal_log="$LOGS/${tag}_goal.log"
  local v220_log="$LOGS/${tag}_v220.log"
  local misses_log="$LOGS/${tag}_guard_wake_misses.txt"
  local proof_log="$LOGS/${tag}_proc_proof.txt"
  local peak_file="$LOGS/${tag}_peak_fds.txt"
  : > "$misses_log"
  : > "$proof_log"
  echo "0" > "$peak_file"

  cleanup_all

  # Start a real 2.2.0 peer process alongside
  (
    set_v220_env
    exec python3 /tmp/v220_peer.py
  ) > "$v220_log" 2>&1 &
  local peer_pid=$!
  sleep 2

  # Launch Nav2 + Gazebo + RViz via cerulion (normal allocator preload ON, no override) at hard+soft ulimit -n 1024
  (
    ulimit -S -n 1024
    ulimit -H -n 1024
    export CERULION_GUARD_WAKE_MISSES_OUT="$misses_log"
    unset CERULION_ROS2_PRELOAD CERULION_RMW_SLICE_CEILING || true
    echo "launch ulimit_n soft=$(ulimit -Sn) hard=$(ulimit -Hn)"
    exec xvfb-run -a "$CERULION_BIN" ros2 launch nav2_bringup tb3_simulation_launch.py headless:=True use_rviz:=True
  ) > "$launch_log" 2>&1 &
  local lpid=$!

  # Sampler: poll peak FDs of Nav2 container during goal + record live /proc/<pid>/limits & preload proof
  (
    peak=0
    proof_done=0
    while true; do
      npid=$(pgrep -f component_container_isolated | head -n 1 || true)
      if [ -n "$npid" ] && [ -d "/proc/$npid/fd" ]; then
        cur=$(ls "/proc/$npid/fd" 2>/dev/null | wc -l)
        if [ "$cur" -gt "$peak" ]; then
          peak="$cur"
          echo "$peak" > "$peak_file"
        fi
        if [ "$proof_done" -eq 0 ]; then
          gpid=$(find_gz_pid)
          if [ -n "$gpid" ]; then
            record_proc_proof "nav2_container" "$npid" "$proof_log"
            record_proc_proof "gzserver" "$gpid" "$proof_log"
            rpid=$(pgrep -f rviz2 | head -n 1 || true)
            record_proc_proof "rviz2" "$rpid" "$proof_log"
            record_proc_proof "v220_peer" "$peer_pid" "$proof_log"
            proof_done=1
          fi
        fi
      fi
      sleep 1
    done
  ) &
  local samp_pid=$!

  # Run goal driver via cerulion (same normal preload)
  (
    ulimit -S -n 1024
    ulimit -H -n 1024
    export CERULION_GUARD_WAKE_MISSES_OUT="$misses_log"
    unset CERULION_ROS2_PRELOAD CERULION_RMW_SLICE_CEILING || true
    timeout 300 "$CERULION_BIN" ros2 --version >/dev/null 2>&1 || true
    export RMW_IMPLEMENTATION=rmw_cerulion
    export LD_LIBRARY_PATH="/tmp/prefix_fix/bin:${LD_LIBRARY_PATH_ORIG:-}"
    export AMENT_PREFIX_PATH="/tmp/prefix_fix:${AMENT_PREFIX_PATH_ORIG:-}"
    export LD_PRELOAD="/tmp/prefix_fix/bin/libcerulion_heaphook.so"
    timeout 300 python3 /tmp/nav2_goal_runner.py "${tag}"
  ) > "$goal_log" 2>&1 || true

  # Ensure proof recorded even if gz exited early
  if [ ! -s "$proof_log" ]; then
    record_proc_proof "nav2_container" "$(pgrep -f component_container_isolated | head -n 1 || true)" "$proof_log"
    record_proc_proof "gzserver" "$(find_gz_pid)" "$proof_log"
    record_proc_proof "rviz2" "$(pgrep -f rviz2 | head -n 1 || true)" "$proof_log"
    record_proc_proof "v220_peer" "$peer_pid" "$proof_log"
  fi

  snapshot_procs "$LOGS/${tag}_procs_before_shutdown.txt"
  kill "$samp_pid" 2>/dev/null || true
  kill -INT "$lpid" "$peer_pid" 2>/dev/null || true
  sleep 4
  cleanup_all
}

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
  run_one "$tag"
  L="$LOGS/${tag}_launch.log"
  G="$LOGS/${tag}_goal.log"
  M="$LOGS/${tag}_guard_wake_misses.txt"
  peak=$(cat "$LOGS/${tag}_peak_fds.txt" 2>/dev/null || echo 0)
  acks=$(grep -c 'acknowledge goal request' "$L" || true)
  misses=$(grep -c 'event=miss' "$M" || true)
  destroy_lines=$(grep -c 'event=destroy_wait_set' "$M" || true)
  line=$(grep '^GOAL_RESULT ' "$G" | tail -n 1 || true)
  [ -z "$line" ] && line="GOAL_RESULT run=${tag} status=NO_OUTPUT"
  if is_gz_xacro_race "$L" && [ "$replacements" -lt "$MAX_REPLACEMENTS" ]; then
    replacements=$((replacements + 1))
    echo "REPLACED attempt=$attempt $line peak_fds=$peak ack_timeouts=$acks missed_wakes=$misses" | tee -a "$LOGS/replaced_runs.txt" >> "$LOGS/all_attempts.txt"
    continue
  fi
  valid=$((valid + 1))
  echo "VALID idx=$valid attempt=$attempt $line peak_fds=$peak ack_timeouts=$acks missed_wakes=$misses destroy_events=$destroy_lines" | tee -a "$LOGS/valid_results.txt" >> "$LOGS/all_attempts.txt"
done

ok=$(grep -c "status=SUCCEEDED" "$LOGS/valid_results.txt" || true)
{
  echo "##### DISTRO SUMMARY ($DISTRO, hard+soft ulimit -n 1024, preload ON)"
  echo "report: $ok of $TARGET_RUNS valid runs succeeded, plus $replacements replaced (attempts=$attempt)"
  cat "$LOGS/valid_results.txt"
  echo "--- replaced ---"
  cat "$LOGS/replaced_runs.txt"
  echo "--- sample proc proof (first valid attempt) ---"
  cat "$LOGS/run_attempt1_proc_proof.txt" 2>/dev/null || true
} | tee -a "$SUM"
exit 0
