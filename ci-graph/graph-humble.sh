#!/usr/bin/env bash
# Runs INSIDE ros:humble-ros-base (Ubuntu 22.04) with ros-humble-demo-nodes-cpp installed.
# /artifacts holds: before/ (31153d44), after/ (new local commit), jazzy/, humble/, ws/.
set -u
A=/artifacts
OUT=$A/out
mkdir -p "$OUT"
stamp() { grep -ao 'distro=[a-z:-]* bindings=[a-z]*' "$1" | sort -u | head -n 1; }

maps_for_ros2_children() {
  local pid exe lib
  for pid in $(pgrep -f 'demo_nodes_cpp/(talker|listener)' || true); do
    exe=$(readlink "/proc/$pid/exe" 2>/dev/null || echo "?")
    case "$exe" in *demo_nodes_cpp*) ;; *) continue ;; esac
    echo "--- pid=$pid exe=$exe ---"
    echo "cmdline: $(tr '\0' ' ' < "/proc/$pid/cmdline")"
    for lib in $(grep -a 'librmw_cerulion\|libcerulion_heaphook\|librmw_fastrtps\|librmw_cyclonedds' "/proc/$pid/maps" \
      | awk '{print $6}' | sort -u); do
      echo "mapped: $lib -> $(readlink -f "$lib") sha256=$(sha256sum "$lib" | cut -d' ' -f1) stamp=$(stamp "$lib")"
    done
    echo "RMW_IMPLEMENTATION in environ: $(tr '\0' '\n' < "/proc/$pid/environ" | grep '^RMW_IMPLEMENTATION=' || echo '<unset>')"
    echo "LD_LIBRARY_PATH in environ: $(tr '\0' '\n' < "/proc/$pid/environ" | grep '^LD_LIBRARY_PATH=' || echo '<unset>')"
  done
}

# Run command directly (no timeout wrapper masking its exit code).
run_case() {
  local label="$1" secs="$2"; shift 2
  echo "===== $label ====="
  echo "CMD: $*"
  local s e rc wd_pid sampler wd_flag
  wd_flag="$OUT/$label.watchdog"
  echo "none" > "$wd_flag"
  s=$(date +%s.%N)
  (
    cd "$WS" || exit 99
    exec "$@"
  ) > "$OUT/$label.stdout" 2> "$OUT/$label.stderr" &
  local runner=$!
  (
    sleep "$secs"
    if kill -0 "$runner" 2>/dev/null; then
      echo "INT" > "$wd_flag"
      kill -INT "$runner" 2>/dev/null || true
      sleep 15
      if kill -0 "$runner" 2>/dev/null; then
        echo "KILL" > "$wd_flag"
        kill -KILL "$runner" 2>/dev/null || true
      fi
    fi
  ) &
  wd_pid=$!
  (
    while kill -0 "$runner" 2>/dev/null; do
      maps_for_ros2_children
      sleep 1
    done
  ) > "$OUT/$label.maps" 2>&1 &
  sampler=$!
  wait "$runner"
  rc=$?
  e=$(date +%s.%N)
  kill "$wd_pid" 2>/dev/null || true
  wait "$wd_pid" 2>/dev/null || true
  wait "$sampler" 2>/dev/null || true
  echo "--- stdout ---"; cat "$OUT/$label.stdout"
  echo "--- stderr ---"; cat "$OUT/$label.stderr"
  echo "CERULION_EXIT=$rc ELAPSED=$(awk -v a="$s" -v b="$e" 'BEGIN{printf "%.2f", b-a}')s WATCHDOG_SIGNAL=$(cat "$wd_flag") (budget ${secs}s)"
  echo "--- listener received lines (I heard) ---"
  grep -h 'I heard' "$OUT/$label.stdout" "$OUT/$label.stderr" || echo '<none>'
  echo "LISTENER_HEARD_LINES=$(cat "$OUT/$label.stdout" "$OUT/$label.stderr" | grep -c 'I heard')"
  echo "TALKER_PUBLISHING_LINES=$(cat "$OUT/$label.stdout" "$OUT/$label.stderr" | grep -c 'Publishing:')"
  echo "--- ROS 2 children: loaded libraries from /proc/PID/maps ---"
  if [ -s "$OUT/$label.maps" ]; then sort -u "$OUT/$label.maps"; else echo '<no demo_nodes_cpp process seen>'; fi
  echo "--- processes after the run ---"
  pgrep -af 'cerulion|demo_nodes_cpp|ros2 ' | grep -v pgrep || echo '<no cerulion, ros2 or demo_nodes_cpp process left>'
  echo
}

set +u; source /opt/ros/humble/setup.bash; set -u
export HOME=/root
mkdir -p /root
unset CERULION_LIB_DIR

echo "===== environment ====="
. /etc/os-release; echo "OS: $PRETTY_NAME"
echo "ROS_DISTRO=$ROS_DISTRO ROS_VERSION=$ROS_VERSION AMENT_PREFIX_PATH=$AMENT_PREFIX_PATH"
dpkg-query -W ros-humble-demo-nodes-cpp

install -d /usr/bin /usr/lib/cerulion/rmw/humble /opt/jazzy-lib
install -m 0755 "$A/before/cerulion" /usr/bin/cerulion
install -m 0755 "$A/before/libcerulion_heaphook.so" /usr/bin/libcerulion_heaphook.so
install -m 0755 "$A/jazzy/librmw_cerulion.so" /opt/jazzy-lib/librmw_cerulion.so
install -m 0755 "$A/before/libcerulion_heaphook.so" /opt/jazzy-lib/libcerulion_heaphook.so
export PATH=/usr/bin:$PATH
sha256sum "$A/before/cerulion" "$A/after/cerulion" "$A/before/libcerulion_heaphook.so" "$A/jazzy/librmw_cerulion.so" "$A/humble/librmw_cerulion.so"
echo "jazzy lib stamp:  $(stamp "$A/jazzy/librmw_cerulion.so")"
echo "humble lib stamp: $(stamp "$A/humble/librmw_cerulion.so")"

WS=/root/ws
rm -rf "$WS"; cp -a "$A/ws" "$WS"
echo "--- graph file graphs/talk_listen.yaml ---"
cat "$WS/graphs/talk_listen.yaml"

echo "===== PART 1: ITEM 5 (head 31153d44) ====="
echo "===== control: stock RMW talker + listener ====="
setsid ros2 run demo_nodes_cpp listener > "$OUT/ctl.listener" 2>&1 &
ctl_listener=$!
timeout -k 5 8 ros2 run demo_nodes_cpp talker > "$OUT/ctl.talker" 2>&1
kill -INT -- "-$ctl_listener" 2>/dev/null || true
wait "$ctl_listener" 2>/dev/null || true
sleep 1
pgrep -af 'demo_nodes_cpp' | grep -v pgrep && pkill -KILL -f demo_nodes_cpp || echo '<no control demo_nodes_cpp process left>'
echo "CONTROL_LISTENER_HEARD_LINES=$(grep -c "I heard" "$OUT/ctl.listener")"

echo "===== Case A (31153d44): humble library in /usr/lib/cerulion/rmw/humble/ ====="
rm -f /usr/bin/librmw_cerulion.so
install -m 0755 "$A/humble/librmw_cerulion.so" /usr/lib/cerulion/rmw/humble/librmw_cerulion.so
run_case "A-humble-deb-layout" 18 cerulion graph run talk_listen --network off

echo "===== Case B (31153d44): only jazzy library in /usr/bin, CERULION_LIB_DIR unset ====="
rm -f /usr/lib/cerulion/rmw/humble/librmw_cerulion.so
install -m 0755 "$A/jazzy/librmw_cerulion.so" /usr/bin/librmw_cerulion.so
run_case "B-jazzy-only" 20 cerulion graph run talk_listen --network off

echo "===== Case C1 (31153d44): CERULION_LIB_DIR=/opt/jazzy-lib, default peer-loss ====="
run_case "C1-lib-dir-jazzy-default" 10 env CERULION_LIB_DIR=/opt/jazzy-lib cerulion graph run talk_listen --network off

echo "===== Case C2 (31153d44): CERULION_LIB_DIR=/opt/jazzy-lib, --peer-loss fail ====="
run_case "C2-lib-dir-jazzy-peer-loss-fail" 20 env CERULION_LIB_DIR=/opt/jazzy-lib cerulion graph run talk_listen --network off --peer-loss fail

echo "===== PART 2: ITEM 1 BEFORE (31153d44) vs AFTER (new commit), ROS_DISTRO unset, AMENT_PREFIX_PATH=/opt/ros/humble ====="
run_case "item1-before-ros2-run" 12 env -u ROS_DISTRO cerulion ros2 run demo_nodes_cpp talker
run_case "item1-before-ros2-launch" 12 env -u ROS_DISTRO cerulion ros2 launch demo_nodes_cpp talker_listener.launch.py
run_case "item1-before-graph-run" 10 env -u ROS_DISTRO cerulion graph run talk_listen --network off
run_case "item1-before-doctor" 20 env -u ROS_DISTRO cerulion doctor --local --check ros.rmw

install -m 0755 "$A/after/cerulion" /usr/bin/cerulion
run_case "item1-after-ros2-run" 12 env -u ROS_DISTRO cerulion ros2 run demo_nodes_cpp talker
run_case "item1-after-ros2-launch" 12 env -u ROS_DISTRO cerulion ros2 launch demo_nodes_cpp talker_listener.launch.py
run_case "item1-after-graph-run" 12 env -u ROS_DISTRO cerulion graph run talk_listen --network off
run_case "item1-after-doctor" 20 env -u ROS_DISTRO cerulion doctor --local --check ros.rmw
run_case "item1-after-doctor-with-libdir" 20 env -u ROS_DISTRO CERULION_LIB_DIR=/opt/jazzy-lib cerulion doctor --local --check ros.rmw

echo "===== done ====="
