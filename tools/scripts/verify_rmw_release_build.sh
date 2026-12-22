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
#   5. the library defines and exports every rmw function that Humble's
#      rmw_implementation looks up in the library it loads (87 functions);
#   6. inside a clean ros:DISTRO-ros-base container, ldd resolves every
#      dependency and stock rclpy loads the library as its rmw
#      (get_rmw_implementation_identifier returns rmw_cerulion), which runs
#      the load-time distro guard against that distro's ROS_DISTRO.
#
# Env:
#   CERULION_RMW_VERIFY_IMAGE   container image for step 6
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

command -v readelf >/dev/null 2>&1 || die "readelf is required"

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

# 5. The rmw functions Humble's loader looks up. The list is Humble's, so a
# library built for another distro is not held to it.
if [ "$distro" = humble ]; then
    # The names are the 87 that rmw_implementation 2.8.6 (ros2/rmw_implementation
    # tag 2.8.6, the humble branch head) resolves with dlsym: rmw_init and the 86
    # in prefetch_symbols(), in rmw_implementation/src/functions.cpp. Only defined
    # symbols with global or weak binding and default or protected visibility
    # count; an undefined (UND) entry is a reference, not an export.
    humble_rmw_symbols='
        rmw_borrow_loaned_message
        rmw_client_request_publisher_get_actual_qos
        rmw_client_response_subscription_get_actual_qos
        rmw_client_set_on_new_response_callback
        rmw_compare_gids_equal
        rmw_context_fini
        rmw_count_publishers
        rmw_count_subscribers
        rmw_create_client
        rmw_create_guard_condition
        rmw_create_node
        rmw_create_publisher
        rmw_create_service
        rmw_create_subscription
        rmw_create_wait_set
        rmw_deserialize
        rmw_destroy_client
        rmw_destroy_guard_condition
        rmw_destroy_node
        rmw_destroy_publisher
        rmw_destroy_service
        rmw_destroy_subscription
        rmw_destroy_wait_set
        rmw_event_set_callback
        rmw_feature_supported
        rmw_fini_publisher_allocation
        rmw_fini_subscription_allocation
        rmw_get_client_names_and_types_by_node
        rmw_get_gid_for_publisher
        rmw_get_implementation_identifier
        rmw_get_node_names
        rmw_get_node_names_with_enclaves
        rmw_get_publisher_names_and_types_by_node
        rmw_get_publishers_info_by_topic
        rmw_get_serialization_format
        rmw_get_serialized_message_size
        rmw_get_service_names_and_types
        rmw_get_service_names_and_types_by_node
        rmw_get_subscriber_names_and_types_by_node
        rmw_get_subscriptions_info_by_topic
        rmw_get_topic_names_and_types
        rmw_init
        rmw_init_options_copy
        rmw_init_options_fini
        rmw_init_options_init
        rmw_init_publisher_allocation
        rmw_init_subscription_allocation
        rmw_node_get_graph_guard_condition
        rmw_publish
        rmw_publish_loaned_message
        rmw_publish_serialized_message
        rmw_publisher_assert_liveliness
        rmw_publisher_count_matched_subscriptions
        rmw_publisher_event_init
        rmw_publisher_get_actual_qos
        rmw_publisher_get_network_flow_endpoints
        rmw_publisher_wait_for_all_acked
        rmw_qos_profile_check_compatible
        rmw_return_loaned_message_from_publisher
        rmw_return_loaned_message_from_subscription
        rmw_send_request
        rmw_send_response
        rmw_serialize
        rmw_service_request_subscription_get_actual_qos
        rmw_service_response_publisher_get_actual_qos
        rmw_service_server_is_available
        rmw_service_set_on_new_request_callback
        rmw_set_log_severity
        rmw_shutdown
        rmw_subscription_count_matched_publishers
        rmw_subscription_event_init
        rmw_subscription_get_actual_qos
        rmw_subscription_get_content_filter
        rmw_subscription_get_network_flow_endpoints
        rmw_subscription_set_content_filter
        rmw_subscription_set_on_new_message_callback
        rmw_take
        rmw_take_event
        rmw_take_loaned_message
        rmw_take_loaned_message_with_info
        rmw_take_request
        rmw_take_response
        rmw_take_serialized_message
        rmw_take_serialized_message_with_info
        rmw_take_with_info
        rmw_trigger_guard_condition
        rmw_wait
    '
    dynsyms=$(readelf --dyn-syms -W "$so") || die "readelf cannot read the dynamic symbols of $so"
    exported=$(printf '%s\n' "$dynsyms" |
        awk 'NR > 3 && $4 == "FUNC" && $7 != "UND" && ($5 == "GLOBAL" || $5 == "WEAK") && ($6 == "DEFAULT" || $6 == "PROTECTED") { sub(/@.*$/, "", $8); print $8 }' |
        sort -u)
    missing=''
    for sym in $humble_rmw_symbols; do
        printf '%s\n' "$exported" | grep -qx "$sym" || missing="$missing $sym"
    done
    [ -z "$missing" ] || die "$so does not export these rmw functions that humble looks up:$missing"
    printf 'rmw symbols ok: all 87 rmw functions humble looks up are exported\n'
fi

# 6. Load it in a clean container of the distro.
command -v docker >/dev/null 2>&1 || die "docker is required to load the library in $image"
docker run --rm \
    -e CERULION_RMW_DISTRO="$distro" \
    -e CERULION_RMW_VERIFY_ROOT="${CERULION_RMW_VERIFY_ROOT:-}" \
    -v "$out":/rmw:ro \
    "$image" \
    bash -c '
set -euo pipefail
distro=$CERULION_RMW_DISTRO
# Empty in the container. The offline self-test sets it to a directory that
# stands in for the container root, so the checks below run without docker.
root=${CERULION_RMW_VERIFY_ROOT:-}
set +u
# shellcheck disable=SC1090,SC1091
source "$root/opt/ros/$distro/setup.bash"
set -u
[ "${ROS_DISTRO:-}" = "$distro" ] || { echo "expected ROS_DISTRO=$distro, got ${ROS_DISTRO:-}"; exit 1; }
ldd --version || true
mkdir -p "$root/tmp/prefix/lib"
cp "$root/rmw/librmw_cerulion.so" "$root/tmp/prefix/lib/librmw_cerulion.so"
ldd "$root/tmp/prefix/lib/librmw_cerulion.so"
if ldd "$root/tmp/prefix/lib/librmw_cerulion.so" | grep -q "not found"; then
    echo "ldd reports a missing dependency inside $distro"
    exit 1
fi
export RMW_IMPLEMENTATION=rmw_cerulion
export AMENT_PREFIX_PATH="$root/tmp/prefix:${AMENT_PREFIX_PATH}"
export LD_LIBRARY_PATH="$root/tmp/prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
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
