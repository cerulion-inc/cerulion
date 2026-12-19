#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
work="$(mktemp -d)"
trap 'rm -rf -- "$work"' EXIT
parts="$work/etc/apt/sources.list.d"
mkdir -p "$parts" "$work/bin"
# The child cannot find the system APT on PATH.
for tool in bash chmod cmp ln mkdir mktemp rm; do
    ln -s "$(command -v "$tool")" "$work/bin/$tool"
done
ln -s "$here/fixtures/apt_stub.sh" "$work/bin/apt-get"

printf '%s\n' ID=ubuntu VERSION_CODENAME=focal > "$work/etc/os-release"
printf '%s\n' 'deb http://security.ubuntu.com/ubuntu focal-security main' > "$parts/security.list"
printf '%s\n' 'Types: deb' 'URIs: http://archive.ubuntu.com/ubuntu' 'Suites: focal-updates' 'Components: universe' > "$parts/ubuntu.sources"

exercise() {
    local mode="$1" fault="$2" expected_rc="$3" expected_trace="$4" diagnostic="${5:-}"
    local rc=0 scratch problem=''
    local -a args=("$mode")
    if [[ "$mode" == setup ]]; then args+=(jq git); fi
    : > "$work/trace"
    : > "$work/scratch"
    cp -R "$work/etc" "$work/etc-before"
    env -i PATH="$work/bin" ROS_DISTRO="$distro" APT_TEST_MODE="$mode" APT_TEST_FAULT="$fault" \
        APT_TEST_TRACE="$work/trace" APT_TEST_SCRATCH="$work/scratch" APT_TEST_PARTS="$parts" \
        bash -s -- "$here/apt_install.sh" "$work/etc" "${args[@]}" > "$work/log" 2>&1 <<'INSTALLER' || rc=$?
source "$1"
shift
distro_apt_install "$@"
INSTALLER
    scratch="$(< "$work/scratch")"
    if [[ "$rc" != "$expected_rc" || "$(< "$work/trace")" != "$expected_trace" ]]; then
        problem="exit $rc (wanted $expected_rc) or APT calls differ"
    elif ! diff -qr "$work/etc-before" "$work/etc"; then
        problem="configured sources changed"
    elif [[ -e "$scratch" || -L "$scratch" ]]; then
        problem="transaction scratch survived"
    elif [[ -n "$diagnostic" ]] && ! grep -Fq "$diagnostic" "$work/log"; then
        problem="missing diagnostic: $diagnostic"
    fi
    if [[ -n "$problem" ]]; then
        printf 'SELFTEST FAIL: %s %s %s: %s\n' "$distro" "$mode" "$fault" "$problem" >&2
        printf 'APT calls (wanted):\n%s\nAPT calls (got):\n' "$expected_trace" >&2
        cat "$work/trace" "$work/log" >&2
        exit 1
    fi
    rm -rf -- "$work/etc-before"
}

for distro in galactic foxy; do
    snapshot_url="http://snapshots.ros.org/$distro/final/ubuntu"
    printf '%s\n' "deb [ signed-by=/usr/share/keyrings/ros2-snapshots-archive-keyring.gpg ] $snapshot_url focal main" > "$parts/ros2-snapshots.list"
    demo_lookup="$(printf 'update\nuri ros-%s-demo-nodes-cpp\nuri ros-%s-demo-nodes-py' "$distro" "$distro")"
    setup_install=$'update\ninstall -y --no-install-recommends jq git'
    demo_install="$demo_lookup"$'\n'"install -y --no-install-recommends ros-$distro-demo-nodes-cpp ros-$distro-demo-nodes-py"
    for mode in setup demos; do
        calls="$setup_install"
        if [[ "$mode" == demos ]]; then calls="$demo_install"; fi
        exercise "$mode" ok 0 "$calls"
        exercise "$mode" update 100 update 'E: test update failed'
        exercise "$mode" install 42 "$calls" 'E: test install failed'
        exercise "$mode" ok 0 "$calls"
    done
    exercise demos lookup 43 "$demo_lookup" 'E: test URI lookup failed'
    exercise demos origin 1 "$demo_lookup" "Expected ros-$distro-demo-nodes-py from the signed $distro snapshot"
    printf '%s\n' "deb $snapshot_url focal main" > "$parts/ros2-snapshots.list"
    for mode in setup demos; do
        exercise "$mode" ok 1 '' 'Expected the stock signed Ubuntu Focal snapshot source'
    done
done
printf '%s\n' "deb [ signed-by=/usr/share/keyrings/ros2-snapshots-archive-keyring.gpg ] $snapshot_url focal main" > "$parts/ros2-snapshots.list"
printf '%s\n' ID=ubuntu VERSION_CODENAME=jammy > "$work/etc/os-release"
exercise setup ok 1 '' 'Expected the stock signed Ubuntu Focal snapshot source'
echo "SELFTEST PASS: Focal APT setup and demos preserve scope, reject failures, and can run again with fresh lists"
