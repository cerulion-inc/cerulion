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
listener_deadline=60
identity_deadline=60
stop_grace=10

die() {
    printf 'verify_rmw_humble_archive_container: stage %s: %s\n' "$stage" "$*" >&2
    exit 1
}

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
    "$humble_stem/THIRD-PARTY-LICENSES.md" \
    "$humble_stem/libcerulion_heaphook.so" \
    "$humble_stem/librmw_cerulion.so" | sort)
actual_members=$(tar tzf "$in/$humble_archive" | sort)
[ "$actual_members" = "$expected_members" ] ||
    die "$humble_archive does not hold exactly the library, the heap hook and the license files"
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
apt-get install -y --no-install-recommends ros-humble-demo-nodes-cpp procps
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

start_ros2() {
    start_log=$1
    shift
    setsid cerulion ros2 run "$@" > "$start_log" 2>&1 &
    started_pid=$!
    start_tries=0
    while :; do
        start_pgid=$(ps -o pgid= -p "$started_pid" 2>/dev/null | tr -d ' ' || true)
        [ "$start_pgid" != "$started_pid" ] || break
        if [ -z "$start_pgid" ]; then
            return 0
        fi
        [ "$start_tries" -lt 50 ] ||
            die "launcher $started_pid never became its own process group leader"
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

cleanup() {
    cleanup_status=$?
    trap - EXIT
    for pid in "$listener_pid" "$talker_pid"; do
        [ -n "$pid" ] || continue
        stop_ros2 "$pid" || cleanup_status=1
    done
    exit "$cleanup_status"
}
trap cleanup EXIT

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

stage="done"
printf 'VERIFY_RMW_HUMBLE_ARCHIVE_PASS %s\n' "$target" | tee "$out/result.txt"
