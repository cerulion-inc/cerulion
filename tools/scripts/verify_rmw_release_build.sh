#!/bin/sh
#
# Check a librmw_cerulion.so that tools/scripts/build_rmw.sh built for one
# ROS 2 distro, the way the release workflow will package it.
#
# Usage: verify_rmw_release_build.sh DISTRO OUT_DIR
#
# OUT_DIR is the output directory build_rmw.sh wrote. The check fails unless:
#   1. the three files the release job uploads exist and are non-empty:
#      librmw_cerulion.so, librmw_cerulion.so.evidence.txt and build-env.txt;
#   2. build-env.txt names ROS_DISTRO=DISTRO, so the library was built against
#      that distro's headers;
#   3. the library is an ELF shared object for the architecture of the host
#      running this check (the release builds run natively, one runner per
#      architecture);
#   4. every glibc symbol version the library requires is at most the one
#      Ubuntu 22.04 ships (GLIBC_2.35), the oldest Ubuntu a Humble host runs;
#   5. inside a clean ros:DISTRO-ros-base container, ldd resolves every
#      dependency and stock rclpy loads the library as its rmw
#      (get_rmw_implementation_identifier returns rmw_cerulion), which runs
#      the load-time distro guard against that distro's ROS_DISTRO.
#
# Env:
#   CERULION_RMW_VERIFY_IMAGE   container image for step 5
#                               (default ros:DISTRO-ros-base)
set -eu

usage() {
    printf 'usage: %s DISTRO OUT_DIR\n' "$0" >&2
}

die() {
    printf 'verify_rmw_release_build: %s\n' "$*" >&2
    exit 1
}

[ "$#" -eq 2 ] || {
    usage
    exit 2
}

distro=$1
out=$2
case "$distro" in
    '' | *[!a-z]*) die "DISTRO must be a lower-case ROS 2 distro name, got '$distro'" ;;
esac
[ -d "$out" ] || die "no such output directory: $out"
out=$(CDPATH='' cd "$out" && pwd)
image=${CERULION_RMW_VERIFY_IMAGE:-ros:$distro-ros-base}
so="$out/librmw_cerulion.so"
# Ubuntu 22.04, the Humble platform, ships glibc 2.35.
glibc_ceiling_minor=35

for tool in file readelf; do
    command -v "$tool" >/dev/null 2>&1 || die "$tool is required"
done

# 1. The three release outputs.
for f in librmw_cerulion.so librmw_cerulion.so.evidence.txt build-env.txt; do
    [ -s "$out/$f" ] || die "missing or empty output: $out/$f"
done
printf 'outputs present: librmw_cerulion.so librmw_cerulion.so.evidence.txt build-env.txt\n'

# 2. Built against the named distro.
cat "$out/build-env.txt"
grep -qx "ROS_DISTRO=$distro" "$out/build-env.txt" ||
    die "build-env.txt does not record ROS_DISTRO=$distro"

# 3. Architecture.
case "$(uname -m)" in
    x86_64) want_machine='Advanced Micro Devices X86-64' ;;
    aarch64 | arm64) want_machine='AArch64' ;;
    *) die "unsupported host architecture: $(uname -m)" ;;
esac
header=$(readelf -h "$so")
printf '%s\n' "$header" | grep -E '^ *(Class|Type|Machine):'
printf '%s\n' "$header" | grep -Eq '^ *Class: *ELF64$' ||
    die "$so is not an ELF64 object"
printf '%s\n' "$header" | grep -Eq '^ *Type: *DYN' ||
    die "$so is not a shared object"
machine=$(printf '%s\n' "$header" | sed -n 's/^ *Machine: *//p')
[ "$machine" = "$want_machine" ] ||
    die "$so is built for '$machine', but this host is $(uname -m) ('$want_machine')"
printf 'architecture ok: %s on %s\n' "$machine" "$(uname -m)"

# 4. glibc floor.
versions=$(readelf --version-info "$so" | grep -o 'GLIBC_[0-9][0-9.]*' | sort -u || true)
[ -n "$versions" ] || die "$so records no GLIBC symbol versions; its glibc floor is unproven"
printf 'glibc versions required:\n%s\n' "$versions"
highest=$(printf '%s\n' "$versions" | sed 's/^GLIBC_//' | sort -t. -k1,1n -k2,2n -k3,3n | tail -n 1)
highest_major=${highest%%.*}
highest_rest=${highest#*.}
highest_minor=${highest_rest%%.*}
case "$highest_major$highest_minor" in
    *[!0-9]*) die "cannot read the highest glibc version '$highest'" ;;
esac
if [ "$highest_major" -gt 2 ] ||
    { [ "$highest_major" -eq 2 ] && [ "$highest_minor" -gt "$glibc_ceiling_minor" ]; }; then
    die "$so requires GLIBC_$highest, newer than the GLIBC_2.$glibc_ceiling_minor of Ubuntu 22.04"
fi
printf 'glibc floor ok: highest GLIBC_%s <= GLIBC_2.%s (Ubuntu 22.04)\n' "$highest" "$glibc_ceiling_minor"

# 5. Load it in a clean container of the distro.
command -v docker >/dev/null 2>&1 || die "docker is required to load the library in $image"
docker run --rm \
    -e CERULION_RMW_DISTRO="$distro" \
    -v "$out":/rmw:ro \
    "$image" \
    bash -c '
set -euo pipefail
distro=$CERULION_RMW_DISTRO
set +u
# shellcheck disable=SC1090,SC1091
source "/opt/ros/$distro/setup.bash"
set -u
[ "${ROS_DISTRO:-}" = "$distro" ] || { echo "expected ROS_DISTRO=$distro, got ${ROS_DISTRO:-}"; exit 1; }
ldd --version | head -n 1
mkdir -p /tmp/prefix/lib
cp /rmw/librmw_cerulion.so /tmp/prefix/lib/librmw_cerulion.so
ldd /tmp/prefix/lib/librmw_cerulion.so
if ldd /tmp/prefix/lib/librmw_cerulion.so | grep -q "not found"; then
    echo "ldd reports a missing dependency inside $distro"
    exit 1
fi
export RMW_IMPLEMENTATION=rmw_cerulion
export AMENT_PREFIX_PATH="/tmp/prefix:${AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="/tmp/prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
timeout 120 python3 - <<PY
import rclpy
from rclpy.utilities import get_rmw_implementation_identifier
rclpy.init()
try:
    print("rclpy loaded:", get_rmw_implementation_identifier())
finally:
    rclpy.shutdown()
PY
' > "$out/load-check.txt" 2>&1 || {
    cat "$out/load-check.txt" >&2
    die "the library did not load inside $image"
}
cat "$out/load-check.txt"
grep -qx 'rclpy loaded: rmw_cerulion' "$out/load-check.txt" ||
    die "rclpy inside $image did not load rmw_cerulion"
printf 'load ok: rclpy in %s loaded rmw_cerulion\n' "$image"
printf 'VERIFY_RMW_RELEASE_BUILD_PASS %s %s\n' "$distro" "$(uname -m)"
