#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
work="$(mktemp -d)"
trap 'rm -rf -- "$work"' EXIT
parts="$work/etc/apt/sources.list.d"
mkdir -p "$parts" "$work/bin"
# The child cannot find the system APT, curl, or gpg on PATH.
for tool in bash chmod cmp ln ls mkdir mktemp rm; do
    ln -s "$(command -v "$tool")" "$work/bin/$tool"
done
ln -s "$here/fixtures/apt_stub.sh" "$work/bin/apt-get"
ln -s "$here/fixtures/curl_stub.sh" "$work/bin/curl"
ln -s "$here/fixtures/gpg_stub.sh" "$work/bin/gpg"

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
    elif [[ -n "$scratch" && ( -e "$scratch" || -L "$scratch" ) ]]; then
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
    packages_url="http://packages.ros.org/ros2/ubuntu"
    printf '%s\n' "deb [ signed-by=/usr/share/keyrings/ros2-snapshots-archive-keyring.gpg ] $snapshot_url focal main" > "$parts/ros2-snapshots.list"
    demo_lookup="$(printf 'update\nuri ros-%s-demo-nodes-cpp\nuri ros-%s-demo-nodes-py' "$distro" "$distro")"
    setup_install=$'update\ninstall -y --no-install-recommends jq git'
    demo_install="$demo_lookup"$'\n'"install -y --no-install-recommends ros-$distro-demo-nodes-cpp ros-$distro-demo-nodes-py"

    fallback_prep=$'update\ncurl\ngpg-show-keys\ngpg-dearmor\nfallback-update'
    fallback_lookup="$fallback_prep"$'\n'"$(printf 'fallback-uri ros-%s-demo-nodes-cpp\nfallback-uri ros-%s-demo-nodes-py' "$distro" "$distro")"
    fallback_install="$fallback_lookup"$'\n'"fallback-install -y --no-install-recommends ros-$distro-demo-nodes-cpp ros-$distro-demo-nodes-py"

    # Setup mode: happy, update failure (no fallback), install failure, repeatable.
    exercise setup ok 0 "$setup_install"
    exercise setup update 100 update 'E: test update failed'
    exercise setup install 42 "$setup_install" 'E: test install failed'
    exercise setup ok 0 "$setup_install"

    # Demos mode (stock snapshot): happy (no curl/gpg), install/lookup/origin failures, repeatable.
    exercise demos ok 0 "$demo_install"
    exercise demos install 42 "$demo_install" 'E: test install failed'
    exercise demos lookup 43 "$demo_lookup" 'E: test URI lookup failed'
    exercise demos origin 1 "$demo_lookup" "Expected ros-$distro-demo-nodes-py from $snapshot_url"
    exercise demos ok 0 "$demo_install"

    # Demos mode (snapshot update fails -> signed packages.ros.org fallback): happy, every error arm, repeatable.
    exercise demos fallback_ok 0 "$fallback_install" "falling back to signed Open Robotics packages repository ($packages_url)"
    exercise demos fallback_curl 22 $'update\ncurl' 'curl: (22) test download failed'
    exercise demos fallback_gpg_show_fail 1 $'update\ncurl\ngpg-show-keys' 'Failed to inspect downloaded ROS archive key'
    exercise demos fallback_wrong_fpr 1 $'update\ncurl\ngpg-show-keys' 'Unexpected ROS archive key fingerprint'
    exercise demos fallback_extra_key 1 $'update\ncurl\ngpg-show-keys' 'Expected exactly one primary key'
    exercise demos fallback_missing_fpr 1 $'update\ncurl\ngpg-show-keys' 'Missing fingerprint for primary key'
    exercise demos fallback_dearmor 2 $'update\ncurl\ngpg-show-keys\ngpg-dearmor' 'gpg: test dearmor failed'
    exercise demos fallback_update 101 "$fallback_prep" 'E: test fallback update failed'
    exercise demos fallback_lookup 44 "$fallback_lookup" 'E: test fallback URI lookup failed'
    exercise demos fallback_origin 1 "$fallback_lookup" "Expected ros-$distro-demo-nodes-py from $packages_url"
    exercise demos fallback_install 45 "$fallback_install" 'E: test fallback install failed'
    exercise demos fallback_ok 0 "$fallback_install" "falling back to signed Open Robotics packages repository ($packages_url)"

    printf '%s\n' "deb $snapshot_url focal main" > "$parts/ros2-snapshots.list"
    for mode in setup demos; do
        exercise "$mode" ok 1 '' 'Expected the stock signed Ubuntu Focal snapshot source'
    done
done
printf '%s\n' "deb [ signed-by=/usr/share/keyrings/ros2-snapshots-archive-keyring.gpg ] $snapshot_url focal main" > "$parts/ros2-snapshots.list"
printf '%s\n' ID=ubuntu VERSION_CODENAME=jammy > "$work/etc/os-release"
exercise setup ok 1 '' 'Expected the stock signed Ubuntu Focal snapshot source'
echo "SELFTEST PASS: Focal APT setup, snapshot demos, and signed packages.ros.org fallback preserve scope, reject failures, and can run again with fresh lists"
