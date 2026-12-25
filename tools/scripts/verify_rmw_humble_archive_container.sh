#!/usr/bin/env bash
# verify_rmw_humble_archive_container.sh: the container half of
# verify_rmw_humble_archive.sh.
#
# Runs as root INSIDE ros:humble-ros-base (Ubuntu 22.04 with
# ros-humble-ros-base and nothing of Cerulion), with the two release archives
# and their .sha256 files mounted read-only at /in and an output directory at
# /out.
#
#   1. Print /etc/os-release, the glibc version and the architecture, and
#      require Ubuntu 22.04 on the architecture TARGET names.
#   2. Check each archive against its .sha256 file, unpack both, and require
#      the Humble archive to hold what the Lyrical rmw archive holds: the
#      library, the heap hook and the license files.
#   3. Put the CLI from the Linux archive on PATH and run cerulion --version.
#   4. Control: with the CLI's own directory (the bundled Jazzy library),
#      cerulion ros2 run demo_nodes_cpp talker must be refused by the
#      library's load-time distro guard, naming baked_ros_distro=jazzy and
#      runtime_ros_distro=humble. A non-zero exit alone does not pass.
#   5. With CERULION_LIB_DIR naming the unpacked Humble archive, run
#      cerulion ros2 run demo_nodes_cpp talker and listener: the listener
#      must hear the talker, the staged ament prefix must link the Humble
#      archive's library, and stock rclpy under that staged environment must
#      report rmw_cerulion.
#   6. With CERULION_HEAPHOOK_DEBUG=1, the talker must print
#      "cerulion heap hook loaded: abi vN won_malloc=1". The CLI skips a
#      missing hook silently, so the same assertion is then run against a
#      copy of the Humble archive without libcerulion_heaphook.so and must
#      fail there; if it passes without the hook, this check fails.
#   7. demo_nodes_py talker and listener: the rclpy listener must hear the
#      rclpy talker.
#   8. Record /chatter with cerulion bag record while the C++ talker runs,
#      stop the talker, play the bag back to the C++ listener, and require
#      the recorded, played and heard counts to be equal and non-zero.
#   9. cerulion ros2 run --record-deliveries while the single-threaded C++
#      listener hears the talker, then --replay-deliveries on that log with
#      no talker running. The verdict file must say identical with
#      log_complete true and units_recorded == units_served > 0, and the
#      replayed listener must print what it heard.
#  10. A planner-only Nav2 setup of four processes: map_server,
#      planner_server, a lifecycle manager and a static map -> base_link
#      transform, each under cerulion ros2 run. The lifecycle manager must
#      report the managed nodes active, and ros2 action send_goal
#      /compute_path_to_pose on rmw_cerulion must be accepted, finish
#      SUCCEEDED and return a path with poses. This does not start the
#      nav2_bringup stack, Gazebo, or a navigation goal.
#
# Env:
#   MAIN_ARCHIVE    file name under /in of cerulion-VERSION-TARGET.tar.gz
#   HUMBLE_ARCHIVE  file name under /in of cerulion-rmw-humble-VERSION-TARGET.tar.gz
#   TARGET          x86_64-unknown-linux-gnu or aarch64-unknown-linux-gnu
set -euo pipefail

# The login gate is on in every build, and this script runs the shipped CLI
# inside a container, where a workflow env: cannot reach.
export CERULION_LOGIN_GATE=off

in=/in
out=/out
stage=setup
talker_pid=
listener_pid=
nav2_pids=()
listener_deadline=60
identity_deadline=60
stop_grace=10

die() {
    printf 'verify_rmw_humble_archive_container: stage %s: %s\n' "$stage" "$*" >&2
    exit 1
}

hook_line='^cerulion heap hook loaded: abi v[0-9][0-9]* won_malloc=1$'

start_ros2() {
    start_log=$1
    shift
    setsid cerulion ros2 run "$@" > "$start_log" 2>&1 &
    started_pid=$!
    start_tries=0
    # Allow a delayed setsid; stop polling as soon as the group is ready.
    while :; do
        start_pgid=$(ps -o pgid= -p "$started_pid" 2>/dev/null | tr -d ' ' || true)
        [ "$start_pgid" != "$started_pid" ] || break
        if [ -z "$start_pgid" ]; then
            return 0
        fi
        if [ "$start_tries" -ge 600 ]; then
            kill -TERM "$started_pid" 2>/dev/null || true
            sleep 0.1
            kill -KILL "$started_pid" 2>/dev/null || true
            wait "$started_pid" 2>/dev/null || true
            die "launcher $started_pid never became its own process group leader"
        fi
        sleep 0.1
        start_tries=$((start_tries + 1))
    done
}

group_alive() {
    kill -0 -- "-$1" 2>/dev/null
}

stop_ros2() {
    stop_pid=$1
    [ -n "$stop_pid" ] || return 0
    for stop_signal in INT TERM KILL; do
        group_alive "$stop_pid" || break
        kill "-$stop_signal" -- "-$stop_pid" 2>/dev/null || true
        stop_waited=0
        while group_alive "$stop_pid" && [ "$stop_waited" -lt "$stop_grace" ]; do
            sleep 1
            stop_waited=$((stop_waited + 1))
        done
    done
    wait "$stop_pid" 2>/dev/null || true
    if group_alive "$stop_pid"; then
        die "process group $stop_pid survived SIGKILL"
    fi
}

wait_for_line() {
    wait_file=$1
    wait_pattern=$2
    wait_deadline=$3
    wait_elapsed=0
    while [ "$wait_elapsed" -lt "$wait_deadline" ]; do
        if grep -q -- "$wait_pattern" "$wait_file" 2>/dev/null; then
            return 0
        fi
        sleep 1
        wait_elapsed=$((wait_elapsed + 1))
    done
    return 1
}

# read_verdict_field FILE FIELD: print a top-level scalar field from a JSON
# verdict file (booleans as true/false, strings unquoted). Returns non-zero if
# the file is missing, unreadable, invalid JSON, or lacks FIELD.
read_verdict_field() {
    python3 - "$1" "$2" <<'PY'
import json
import sys

path, field = sys.argv[1], sys.argv[2]
try:
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
except (OSError, ValueError):
    sys.exit(1)
if not isinstance(data, dict) or field not in data:
    sys.exit(1)
val = data[field]
if isinstance(val, bool):
    print("true" if val else "false")
elif isinstance(val, (str, int, float)):
    print(val)
else:
    sys.exit(1)
PY
}

# wait_for_final_verdict FILE DEADLINE: wait up to DEADLINE seconds for FILE to
# hold a JSON object whose "verdict" string is non-empty and not "running".
wait_for_final_verdict() {
    verdict_file=$1
    verdict_deadline=$2
    verdict_elapsed=0
    last_verdict=""
    while [ "$verdict_elapsed" -lt "$verdict_deadline" ]; do
        if [ -f "$verdict_file" ]; then
            if cur=$(read_verdict_field "$verdict_file" verdict 2>/dev/null); then
                last_verdict=$cur
                if [ -n "$cur" ] && [ "$cur" != running ]; then
                    return 0
                fi
            fi
        fi
        sleep 1
        verdict_elapsed=$((verdict_elapsed + 1))
    done
    if [ -f "$verdict_file" ]; then
        if cur=$(read_verdict_field "$verdict_file" verdict 2>/dev/null); then
            last_verdict=$cur
            if [ -n "$cur" ] && [ "$cur" != running ]; then
                return 0
            fi
        fi
    fi
    if [ -n "$last_verdict" ]; then
        printf 'wait_for_final_verdict: %s stayed on verdict "%s" after %ss\n' \
            "$verdict_file" "$last_verdict" "$verdict_deadline" >&2
    elif [ -f "$verdict_file" ]; then
        printf 'wait_for_final_verdict: %s had no valid JSON verdict after %ss\n' \
            "$verdict_file" "$verdict_deadline" >&2
    else
        printf 'wait_for_final_verdict: %s did not appear within %ss\n' \
            "$verdict_file" "$verdict_deadline" >&2
    fi
    return 1
}

# check_hook_loaded LIB_DIR LAUNCHER_LOG TALKER_LOG: run the talker through
# cerulion ros2 run with LIB_DIR and CERULION_HEAPHOOK_DEBUG=1. A ros2 run
# --prefix wrapper records the talker's own PID before exec and redirects only
# the talker's stdout/stderr into TALKER_LOG, so the Python launcher's own
# breadcrumb stays in LAUNCHER_LOG. Pass only if the running talker publishes,
# maps LIB_DIR/libcerulion_heaphook.so in /proc/<pid>/maps, and prints the
# hook's load line with won_malloc=1 in TALKER_LOG.
check_hook_loaded() {
    hook_dir=$1
    hook_log=$2
    talker_log=$3
    proc_root=${CERULION_PROC_ROOT:-/proc}
    hook_deadline=${CERULION_HOOK_DEADLINE:-15}
    expected_hook="$hook_dir/libcerulion_heaphook.so"
    if [ -e "$expected_hook" ]; then
        expected_hook=$(readlink -f "$expected_hook")
    fi

    hook_tmp=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-hook-check.XXXXXX")
    talker_pid_file="$hook_tmp/talker.pid"
    talker_wrap="$hook_tmp/wrap.sh"
    cat > "$talker_wrap" <<'EOF'
#!/bin/sh
printf '%s\n' "$$" > "$CERULION_TALKER_PID_FILE"
exec "$@" > "$CERULION_TALKER_LOG" 2>&1
EOF
    chmod 0755 "$talker_wrap"
    : > "$talker_log"

    CERULION_LIB_DIR="$hook_dir" \
    CERULION_HEAPHOOK_DEBUG=1 \
    CERULION_TALKER_PID_FILE="$talker_pid_file" \
    CERULION_TALKER_LOG="$talker_log" \
        start_ros2 "$hook_log" --prefix "sh $talker_wrap" demo_nodes_cpp talker
    hook_launcher_pid=$started_pid
    talker_pid=$hook_launcher_pid

    check_rc=0
    node_pid=""
    if ! wait_for_line "$talker_log" 'Publishing:' "$hook_deadline"; then
        printf 'hook check: the talker did not publish within %ss\n' "$hook_deadline"
        check_rc=1
    fi

    if [ "$check_rc" -eq 0 ]; then
        if [ -s "$talker_pid_file" ]; then
            node_pid=$(tr -d ' \t\r\n' < "$talker_pid_file")
        fi
        case "$node_pid" in
            '' | *[!0-9]*)
                printf 'hook check: invalid or missing talker pid (%s)\n' "${node_pid:-empty}"
                check_rc=1
                ;;
        esac
    fi

    if [ "$check_rc" -eq 0 ] && [ "$node_pid" = "$hook_launcher_pid" ]; then
        printf 'hook check: resolved pid %s is the launcher, not the talker\n' "$node_pid"
        check_rc=1
    fi

    if [ "$check_rc" -eq 0 ]; then
        if ! kill -0 "$node_pid" 2>/dev/null; then
            printf 'hook check: talker pid %s exited before %s/%s/maps could be read\n' \
                "$node_pid" "$proc_root" "$node_pid"
            check_rc=1
        fi
    fi

    if [ "$check_rc" -eq 0 ]; then
        maps_file="$proc_root/$node_pid/maps"
        if [ ! -r "$maps_file" ]; then
            printf 'hook check: cannot read %s\n' "$maps_file"
            check_rc=1
        elif ! grep -Fq "$expected_hook" "$maps_file"; then
            printf 'hook check: talker pid %s does not map %s in %s\n' \
                "$node_pid" "$expected_hook" "$maps_file"
            check_rc=1
        fi
        if ! grep -Eq "$hook_line" "$talker_log"; then
            printf 'hook check: talker pid %s log has no "cerulion heap hook loaded ... won_malloc=1" line\n' \
                "$node_pid"
            check_rc=1
        elif grep -q 'won_malloc=0' "$talker_log"; then
            printf 'hook check: talker pid %s log reported won_malloc=0\n' "$node_pid"
            check_rc=1
        fi
    fi

    stop_ros2 "$hook_launcher_pid"
    talker_pid=
    rm -rf "$hook_tmp"
    return "$check_rc"
}

if [ "${BASH_SOURCE[0]}" != "$0" ]; then
    return 0
fi

main_archive=${MAIN_ARCHIVE:?MAIN_ARCHIVE must name the Linux archive}
humble_archive=${HUMBLE_ARCHIVE:?HUMBLE_ARCHIVE must name the Humble rmw archive}
target=${TARGET:?TARGET must name the Linux target}
case "$target" in
    x86_64-unknown-linux-gnu) want_machine=x86_64 ;;
    aarch64-unknown-linux-gnu) want_machine=aarch64 ;;
    *) die "unsupported TARGET: $target" ;;
esac

# Step 1: show the platform instead of assuming it.
stage="1 platform"
{
    printf '== /etc/os-release ==\n'
    cat /etc/os-release
    printf '== glibc ==\n'
    ldd --version || true
    printf '== uname -m ==\n'
    uname -m
} | tee "$out/platform.txt"
# shellcheck disable=SC1091
. /etc/os-release
if [ "${ID:-}" != ubuntu ] || [ "${VERSION_ID:-}" != "22.04" ]; then
    die "the container is ${ID:-unknown} ${VERSION_ID:-unknown}, not Ubuntu 22.04"
fi
[ "$(uname -m)" = "$want_machine" ] ||
    die "the container runs on $(uname -m), but TARGET $target needs $want_machine"
glibc_version=$(ldd --version 2>&1 | sed -n 1p | grep -oE '[0-9]+\.[0-9]+$' || true)
[ -n "$glibc_version" ] || die "could not read the glibc version from ldd --version"
printf 'platform: Ubuntu %s, glibc %s, %s\n' "$VERSION_ID" "$glibc_version" "$(uname -m)" |
    tee -a "$out/platform.txt"

# Step 2: the exact archives, checked against their shipped checksums.
stage="2 archives"
for archive in "$main_archive" "$humble_archive"; do
    [ -f "$in/$archive" ] || die "missing $in/$archive"
    [ -f "$in/$archive.sha256" ] || die "missing $in/$archive.sha256"
    (cd "$in" && sha256sum -c "$archive.sha256") | tee -a "$out/checksums.txt" ||
        die "$archive does not match $archive.sha256"
done

work=/tmp/cerulion-humble-verify
rm -rf "$work"
mkdir -p "$work/main" "$work/humble"
tar xzf "$in/$main_archive" -C "$work/main"
tar xzf "$in/$humble_archive" -C "$work/humble"
main_stem=${main_archive%.tar.gz}
humble_stem=${humble_archive%.tar.gz}
main_dir="$work/main/$main_stem"
humble_dir="$work/humble/$humble_stem"
[ -d "$main_dir" ] || die "$main_archive does not unpack to $main_stem/"
[ -d "$humble_dir" ] || die "$humble_archive does not unpack to $humble_stem/"

tar tzf "$in/$humble_archive" | tee "$out/humble-archive-contents.txt"
expected_members=$(printf '%s\n' \
    "$humble_stem/" \
    "$humble_stem/LICENSE" \
    "$humble_stem/LICENSE-BSD-3-CLAUSE" \
    "$humble_stem/NOTICE" \
    "$humble_stem/README.md" \
    "$humble_stem/THIRD-PARTY-LICENSES.md" \
    "$humble_stem/libcerulion_heaphook.so" \
    "$humble_stem/librmw_cerulion.so" | sort)
actual_members=$(tar tzf "$in/$humble_archive" | sort)
[ "$actual_members" = "$expected_members" ] ||
    die "$humble_archive does not hold exactly the library, the heap hook, the README and the license files"
for f in cerulion librmw_cerulion.so libcerulion_heaphook.so; do
    [ -f "$main_dir/$f" ] || die "$main_archive does not carry $f"
done
# The two libraries must differ, or the control in step 4 would test the
# Humble library against itself.
if cmp -s "$main_dir/librmw_cerulion.so" "$humble_dir/librmw_cerulion.so"; then
    die "the Humble archive carries the same librmw_cerulion.so as the Linux archive"
fi
humble_sha=$(sha256sum "$humble_dir/librmw_cerulion.so" | cut -d' ' -f1)
readelf -h "$humble_dir/librmw_cerulion.so" | grep -E '^ *(Class|Type|Machine):' |
    tee "$out/humble-library-header.txt"
machine=$(sed -n 's/^ *Machine: *//p' "$out/humble-library-header.txt")
case "$want_machine" in
    x86_64) want_elf_machine='Advanced Micro Devices X86-64' ;;
    aarch64) want_elf_machine='AArch64' ;;
esac
[ "$machine" = "$want_elf_machine" ] || die "the Humble library is not built for $want_machine"

export DEBIAN_FRONTEND=noninteractive
apt-get update
# procps: ps for the process-group assertion. demo_nodes_cpp: the talker and
# the listener.
# demo_nodes_py: the rclpy talker and listener.
# nav2 packages and tf2_ros: the Nav2 planning goal.
apt-get install -y --no-install-recommends ros-humble-demo-nodes-cpp ros-humble-demo-nodes-py procps \
    ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager ros-humble-nav2-planner \
    ros-humble-nav2-navfn-planner ros-humble-tf2-ros
rm -rf /var/lib/apt/lists/*

# Step 3: the shipped CLI.
stage="3 cli"
# Run the CLI from the unpacked Linux archive, where the bundled Jazzy
# library and the heap hook sit beside it, the layout the CLI resolves.
chmod 0755 "$main_dir/cerulion"
export PATH="$main_dir:$PATH"
[ "$(command -v cerulion)" = "$main_dir/cerulion" ] ||
    die "cerulion on PATH is $(command -v cerulion), not $main_dir/cerulion"
cerulion --version | tee "$out/cerulion-version.txt"

set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u
[ "${ROS_DISTRO:-}" = humble ] || die "expected ROS_DISTRO=humble, got '${ROS_DISTRO:-}'"

cleanup() {
    cleanup_status=$?
    trap - EXIT
    for pid in "$listener_pid" "$talker_pid"; do
        [ -n "$pid" ] || continue
        stop_ros2 "$pid" || cleanup_status=1
    done
    for pid in "${nav2_pids[@]}"; do
        stop_ros2 "$pid" || cleanup_status=1
    done
    exit "$cleanup_status"
}
trap cleanup EXIT

# Step 4: the bundled Jazzy library must be refused on Humble, by name.
stage="4 jazzy library refused on humble"
rm -rf "${HOME:-/root}/.cerulion/ros2"
unset CERULION_LIB_DIR || true
set +e
timeout 90 cerulion ros2 run demo_nodes_cpp talker > "$out/jazzy-control.log" 2>&1
control_status=$?
set -e
# Stop anything the refused launch left behind.
pkill -INT -f 'demo_nodes_cpp/talker' 2>/dev/null || true
sleep 2
pkill -KILL -f 'demo_nodes_cpp/talker' 2>/dev/null || true
cat "$out/jazzy-control.log"
[ "$control_status" -ne 0 ] ||
    die "the bundled Jazzy library was not refused on Humble (exit 0)"
grep -q 'baked_ros_distro=jazzy' "$out/jazzy-control.log" ||
    die "the refusal of the bundled Jazzy library does not name baked_ros_distro=jazzy"
grep -q 'runtime_ros_distro=humble' "$out/jazzy-control.log" ||
    die "the refusal of the bundled Jazzy library does not name runtime_ros_distro=humble"
if grep -q 'Publishing:' "$out/jazzy-control.log"; then
    die "the bundled Jazzy library published on Humble"
fi
printf 'bundled Jazzy library refused on Humble (exit %s, baked_ros_distro=jazzy runtime_ros_distro=humble)\n' \
    "$control_status" | tee "$out/jazzy-control-result.txt"

# Step 5: the Humble archive through the CLI.
stage="5 humble talker and listener"
rm -rf "${HOME:-/root}/.cerulion/ros2"
export CERULION_LIB_DIR="$humble_dir"
start_ros2 "$out/talker.log" demo_nodes_cpp talker
talker_pid=$started_pid
sleep 3
start_ros2 "$out/listener.log" demo_nodes_cpp listener
listener_pid=$started_pid
if ! wait_for_line "$out/listener.log" 'I heard: \[Hello World: ' "$listener_deadline"; then
    printf '== talker.log ==\n' >&2
    cat "$out/talker.log" >&2
    printf '== listener.log ==\n' >&2
    cat "$out/listener.log" >&2
    die "the listener did not hear the talker over the Humble archive within ${listener_deadline}s"
fi
printf 'listener heard the talker over the Humble archive\n'

stage="5b staged library is the Humble archive's"
set -- "${HOME:-/root}"/.cerulion/ros2/prefix-*
if [ "$#" -ne 1 ] || [ ! -d "$1" ]; then
    die "expected exactly one staged ament prefix under ~/.cerulion/ros2, found $#"
fi
staged_prefix=$1
staged_lib="$staged_prefix/lib/librmw_cerulion.so"
[ -e "$staged_lib" ] || die "the staged prefix does not link a library: $staged_prefix"
staged_sha=$(sha256sum "$staged_lib" | cut -d' ' -f1)
printf 'staged %s -> %s\nsha256 %s\nexpected %s\n' "$staged_lib" \
    "$(readlink -f "$staged_lib")" "$staged_sha" "$humble_sha" | tee "$out/staged-library.txt"
[ "$staged_sha" = "$humble_sha" ] ||
    die "the CLI staged a library that is not the Humble archive's librmw_cerulion.so"

stage="5c rclpy identity under the staged environment"
export RMW_IMPLEMENTATION=rmw_cerulion
export LD_LIBRARY_PATH="$humble_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export AMENT_PREFIX_PATH="$staged_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
if ! timeout "$identity_deadline" python3 - > "$out/rmw-identity.txt" 2>&1 <<'PY'
import rclpy
from rclpy.utilities import get_rmw_implementation_identifier
rclpy.init()
try:
    print(get_rmw_implementation_identifier())
finally:
    rclpy.shutdown()
PY
then
    cat "$out/rmw-identity.txt" >&2
    die "rclpy did not report an rmw identity within ${identity_deadline}s"
fi
grep -qx 'rmw_cerulion' "$out/rmw-identity.txt" || {
    cat "$out/rmw-identity.txt" >&2
    die "rclpy loaded a different rmw than rmw_cerulion"
}
printf 'rclpy reports rmw_cerulion\n'

stage="5d stop"
stop_ros2 "$listener_pid"
listener_pid=
stop_ros2 "$talker_pid"
talker_pid=

dump() {
    for dump_file in "$@"; do
        printf '== %s ==\n' "$dump_file" >&2
        cat "$dump_file" >&2 2>/dev/null || true
    done
}

# Step 6: the heap hook from the Humble archive is loaded.
stage="6 heap hook loaded"
hook="$humble_dir/libcerulion_heaphook.so"
[ -f "$hook" ] || die "the Humble archive does not carry libcerulion_heaphook.so"

if ! check_hook_loaded "$humble_dir" "$out/heaphook.log" "$out/heaphook.talker.log" \
    > "$out/heaphook-result.txt"; then
    cat "$out/heaphook-result.txt" >&2
    dump "$out/heaphook.log" "$out/heaphook.talker.log"
    die "the heap hook from the Humble archive was not reported loaded"
fi
cat "$out/heaphook-result.txt"
grep -F 'auto-injecting the Cerulion heap hook' "$out/heaphook.log" |
    grep -F "$hook" > /dev/null ||
    die "the CLI did not preload the heap hook from the Humble archive"
grep -E "$hook_line" "$out/heaphook.talker.log" | sort -u | tee -a "$out/heaphook-result.txt"

# Negative control: the same assertion must fail without the hook.
stage="6b heap hook check fails without the hook"
nohook_dir="$work/humble-no-hook/$humble_stem"
rm -rf "$work/humble-no-hook"
mkdir -p "$work/humble-no-hook"
cp -a "$humble_dir" "$nohook_dir"
rm -f "$nohook_dir/libcerulion_heaphook.so"
[ ! -e "$nohook_dir/libcerulion_heaphook.so" ] || die "could not remove the hook from $nohook_dir"
rm -rf "${HOME:-/root}/.cerulion/ros2"
set +e
check_hook_loaded "$nohook_dir" "$out/heaphook-removed.log" "$out/heaphook-removed.talker.log" \
    > "$out/heaphook-removed-result.txt"
nohook_check=$?
set -e
cat "$out/heaphook-removed-result.txt"
if grep -q 'heap hook loaded' "$out/heaphook-removed.log" "$out/heaphook-removed.talker.log"; then
    dump "$out/heaphook-removed.log" "$out/heaphook-removed.talker.log"
    die "the hook reported loaded with libcerulion_heaphook.so removed from the Humble archive"
fi
if [ "$nohook_check" -eq 0 ]; then
    dump "$out/heaphook-removed.log" "$out/heaphook-removed.talker.log"
    die "the heap hook check passed with libcerulion_heaphook.so removed"
fi
grep -q 'Publishing:' "$out/heaphook-removed.talker.log" || {
    dump "$out/heaphook-removed.log" "$out/heaphook-removed.talker.log"
    die "without the hook the talker did not run, so the negative control proves nothing about the hook"
}
printf 'heap hook check fails as required with libcerulion_heaphook.so removed (the talker still ran)\n' |
    tee -a "$out/heaphook-removed-result.txt"
export CERULION_LIB_DIR="$humble_dir"
rm -rf "${HOME:-/root}/.cerulion/ros2"

# Step 7: the rclpy talker and listener.
stage="7 rclpy talker and listener"
start_ros2 "$out/py-talker.log" demo_nodes_py talker
talker_pid=$started_pid
sleep 3
start_ros2 "$out/py-listener.log" demo_nodes_py listener
listener_pid=$started_pid
if ! wait_for_line "$out/py-listener.log" 'I heard: \[Hello World: ' "$listener_deadline"; then
    dump "$out/py-talker.log" "$out/py-listener.log"
    die "the rclpy listener did not hear the rclpy talker within ${listener_deadline}s"
fi
printf 'rclpy listener heard the rclpy talker over the Humble archive\n'
stop_ros2 "$listener_pid"
listener_pid=
stop_ros2 "$talker_pid"
talker_pid=

# Step 8: record /chatter, play it back, compare counts.
stage="8 record and play back"
rm -rf "${HOME:-/root}/.cerulion/ros2"
bag="$work/chatter.mcap"
rm -f "$bag"
start_ros2 "$out/bag-talker.log" demo_nodes_cpp talker
talker_pid=$started_pid
if ! wait_for_line "$out/bag-talker.log" 'Publishing:' 30; then
    dump "$out/bag-talker.log"
    die "the talker did not publish before recording"
fi
set +e
timeout 60 cerulion bag record /chatter -o "$bag" --duration 5 > "$out/bag-record.log" 2>&1
record_status=$?
set -e
[ "$record_status" -eq 0 ] || {
    dump "$out/bag-record.log"
    die "cerulion bag record exited $record_status"
}
recorded=$(sed -n 's/^total: \([0-9][0-9]*\) frame(s).*/\1/p' "$out/bag-record.log" | tail -n 1)
stop_ros2 "$talker_pid"
talker_pid=
[ -n "$recorded" ] && [ "$recorded" -gt 0 ] || {
    dump "$out/bag-record.log"
    die "cerulion bag record recorded no /chatter frames"
}
start_ros2 "$out/bag-play-listener.log" demo_nodes_cpp listener
listener_pid=$started_pid
sleep 4
set +e
timeout 60 cerulion bag play "$bag" > "$out/bag-play.log" 2>&1
play_status=$?
set -e
sleep 2
stop_ros2 "$listener_pid"
listener_pid=
[ "$play_status" -eq 0 ] || {
    dump "$out/bag-play.log"
    die "cerulion bag play exited $play_status"
}
played=$(sed -n 's/^total published: \([0-9][0-9]*\).*/\1/p' "$out/bag-play.log" | tail -n 1)
heard=$(grep -c 'I heard: \[Hello World: ' "$out/bag-play-listener.log" || true)
printf 'recorded %s, played %s, heard by the listener %s\n' "$recorded" "${played:-none}" "$heard" |
    tee "$out/bag-result.txt"
[ -n "$played" ] && [ "$played" -eq "$recorded" ] || {
    dump "$out/bag-play.log"
    die "bag play published ${played:-no} frames, but $recorded were recorded"
}
[ "$heard" -eq "$recorded" ] || {
    dump "$out/bag-play-listener.log"
    die "the listener heard $heard of the $recorded recorded messages"
}

# Step 9: record deliveries of one single-threaded listener, then replay them.
stage="9 record and replay deliveries"
rm -rf "${HOME:-/root}/.cerulion/ros2"
dl_dir="$work/deliveries"
rm -rf "$dl_dir"
mkdir -p "$dl_dir"
start_ros2 "$out/deliveries-talker.log" demo_nodes_cpp talker
talker_pid=$started_pid
sleep 3
start_ros2 "$out/deliveries-record.log" --record-deliveries "$dl_dir" demo_nodes_cpp listener
listener_pid=$started_pid
if ! wait_for_line "$out/deliveries-record.log" 'I heard: \[Hello World: ' "$listener_deadline"; then
    dump "$out/deliveries-talker.log" "$out/deliveries-record.log"
    die "the listener did not hear the talker while recording deliveries"
fi
sleep 5
stop_ros2 "$listener_pid"
listener_pid=
stop_ros2 "$talker_pid"
talker_pid=
set -- "$dl_dir"/*.rdl.mcap
if [ "$#" -ne 1 ] || [ ! -f "$1" ]; then
    ls -la "$dl_dir" >&2 || true
    die "expected exactly one delivery log in $dl_dir, found $#"
fi
dl_log=$1
case "$(basename "$dl_log")" in
    listener-*) ;;
    *) die "the delivery log is not the listener's: $dl_log" ;;
esac
if pgrep -f 'demo_nodes_cpp/talker' > /dev/null 2>&1; then
    die "a talker is still running before the replay"
fi
setsid timeout 60 cerulion ros2 run --replay-deliveries "$dl_log" demo_nodes_cpp listener \
    > "$out/deliveries-replay.log" 2>&1 &
listener_pid=$!
if ! wait_for_final_verdict "$dl_log.verdict.json" 50; then
    stop_ros2 "$listener_pid"
    listener_pid=
    dump "$out/deliveries-replay.log" "$dl_log.verdict.json"
    die "the replay did not write a final verdict within 50s"
fi
sleep 1
stop_ros2 "$listener_pid"
listener_pid=
cp "$dl_log.verdict.json" "$out/deliveries-verdict.json"
cat "$out/deliveries-verdict.json"
verdict=$(read_verdict_field "$out/deliveries-verdict.json" verdict || true)
complete=$(read_verdict_field "$out/deliveries-verdict.json" log_complete || true)
units_recorded=$(read_verdict_field "$out/deliveries-verdict.json" units_recorded || true)
units_served=$(read_verdict_field "$out/deliveries-verdict.json" units_served || true)
replayed=$(grep -c 'I heard: \[Hello World: ' "$out/deliveries-replay.log" || true)
printf 'replay verdict %s, log_complete %s, units recorded %s, served %s, replayed messages %s\n' \
    "$verdict" "$complete" "$units_recorded" "$units_served" "$replayed" | tee "$out/deliveries-result.txt"
[ "$verdict" = identical ] || die "the delivery replay verdict is $verdict, not identical"
[ "$complete" = true ] || die "the delivery log is not complete (log_complete $complete)"
[ -n "$units_recorded" ] && [ "$units_recorded" -gt 0 ] || die "the delivery log recorded no units"
[ "$units_served" = "$units_recorded" ] ||
    die "the replay served $units_served of $units_recorded recorded units"
[ "$replayed" -gt 0 ] || {
    dump "$out/deliveries-replay.log"
    die "the replayed listener printed no received message"
}

# Step 10: a Nav2 planning goal.
stage="10 planner-only nav2 path request"
rm -rf "${HOME:-/root}/.cerulion/ros2"
nav2_dir="$work/nav2"
rm -rf "$nav2_dir"
mkdir -p "$nav2_dir"
python3 - "$nav2_dir" <<'PY'
import sys
d = sys.argv[1]
w = h = 40
with open(f"{d}/map.pgm", "wb") as f:
    f.write(b"P5\n%d %d\n255\n" % (w, h) + bytes([254] * (w * h)))
with open(f"{d}/map.yaml", "w") as f:
    f.write(
        "image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
    )
PY
cat > "$nav2_dir/planner.yaml" <<'YAML'
planner_server:
  ros__parameters:
    expected_planner_frequency: 1.0
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner/NavfnPlanner"
      tolerance: 0.5
      use_astar: false
      allow_unknown: true
    global_costmap:
      global_costmap:
        ros__parameters:
          update_frequency: 1.0
          publish_frequency: 1.0
          global_frame: map
          robot_base_frame: base_link
          robot_radius: 0.1
          resolution: 0.05
          track_unknown_space: true
          plugins: ["static_layer", "inflation_layer"]
          static_layer:
            plugin: "nav2_costmap_2d::StaticLayer"
            map_subscribe_transient_local: True
          inflation_layer:
            plugin: "nav2_costmap_2d::InflationLayer"
            inflation_radius: 0.2
            cost_scaling_factor: 3.0
YAML
start_ros2 "$out/nav2-tf.log" tf2_ros static_transform_publisher --frame-id map --child-frame-id base_link
nav2_pids+=("$started_pid")
# The CLI stages the ament prefix on first use; processes started together
# race on creating it ("File exists"). Let the first one finish staging.
staged_wait=0
while ! ls -d "${HOME:-/root}"/.cerulion/ros2/prefix-* > /dev/null 2>&1; do
    [ "$staged_wait" -lt 30 ] || die "the CLI did not stage an ament prefix within 30s"
    sleep 1
    staged_wait=$((staged_wait + 1))
done
sleep 2
start_ros2 "$out/nav2-map-server.log" nav2_map_server map_server --ros-args -p yaml_filename:="$nav2_dir/map.yaml"
nav2_pids+=("$started_pid")
start_ros2 "$out/nav2-planner.log" nav2_planner planner_server --ros-args --params-file "$nav2_dir/planner.yaml"
nav2_pids+=("$started_pid")
sleep 3
start_ros2 "$out/nav2-lifecycle-manager.log" nav2_lifecycle_manager lifecycle_manager --ros-args \
    -p autostart:=true -p node_names:="[map_server, planner_server]"
nav2_pids+=("$started_pid")
if ! wait_for_line "$out/nav2-lifecycle-manager.log" 'Managed nodes are active' 60; then
    dump "$out/nav2-tf.log" "$out/nav2-map-server.log" "$out/nav2-planner.log" "$out/nav2-lifecycle-manager.log"
    die "the Nav2 lifecycle manager did not activate map_server and planner_server within 60s"
fi
printf 'Nav2 lifecycle manager: managed nodes are active\n'
set -- "${HOME:-/root}"/.cerulion/ros2/prefix-*
if [ "$#" -ne 1 ] || [ ! -d "$1" ]; then
    die "expected exactly one staged ament prefix under ~/.cerulion/ros2, found $#"
fi
nav2_prefix=$1
[ "$(sha256sum "$nav2_prefix/lib/librmw_cerulion.so" | cut -d' ' -f1)" = "$humble_sha" ] ||
    die "the Nav2 nodes staged a library that is not the Humble archive's librmw_cerulion.so"
set +e
RMW_IMPLEMENTATION=rmw_cerulion \
LD_LIBRARY_PATH="$humble_dir${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
AMENT_PREFIX_PATH="$nav2_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}" \
    timeout 60 ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
    "{goal: {header: {frame_id: map}, pose: {position: {x: 1.5, y: 1.5, z: 0.0}, orientation: {w: 1.0}}}, use_start: true, start: {header: {frame_id: map}, pose: {position: {x: 0.3, y: 0.3, z: 0.0}, orientation: {w: 1.0}}}}" \
    > "$out/nav2-goal.log" 2>&1
goal_status=$?
set -e
nav2_poses=$(grep -c '^ *- header:' "$out/nav2-goal.log" || true)
[ "$goal_status" -eq 0 ] || {
    dump "$out/nav2-goal.log" "$out/nav2-planner.log"
    die "ros2 action send_goal /compute_path_to_pose exited $goal_status"
}
grep -q '^Goal accepted' "$out/nav2-goal.log" || {
    dump "$out/nav2-goal.log"
    die "the /compute_path_to_pose request was not accepted"
}
grep -q '^Goal finished with status: SUCCEEDED' "$out/nav2-goal.log" || {
    dump "$out/nav2-goal.log" "$out/nav2-planner.log"
    die "the /compute_path_to_pose request did not finish with SUCCEEDED"
}
[ "$nav2_poses" -gt 1 ] || {
    dump "$out/nav2-goal.log"
    die "the /compute_path_to_pose request returned $nav2_poses poses"
}
printf 'planner-only Nav2 setup (map_server, planner_server, lifecycle_manager, static tf): /compute_path_to_pose accepted and SUCCEEDED with %s poses\n' "$nav2_poses" | tee "$out/nav2-result.txt"
for pid in "${nav2_pids[@]}"; do
    stop_ros2 "$pid"
done
nav2_pids=()

stage="done"
printf 'VERIFY_RMW_HUMBLE_ARCHIVE_PASS %s\n' "$target" | tee "$out/result.txt"
