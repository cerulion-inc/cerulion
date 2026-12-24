#!/bin/sh
#
# test_verify_rmw_release_build.sh: the rejection table for
# tools/scripts/verify_rmw_release_build.sh.
#
# Offline, and builds nothing. readelf, uname and docker are PATH shims: the
# fake readelf prints an ELF header, a version-info section and a dynamic
# symbol table chosen by environment variables, and the fake uname names the
# host architecture. The fake docker either writes the container output a case
# asks for and exits with the status it asks for, or, for the cases of the
# checks that run inside the container, runs the container script the verifier
# passes it with bash, against a directory that stands in for the container
# root, with ldd, timeout and python3 replaced by shims. The output directory
# is a fixture of three files.
#
# Each case asserts the exit status and, for a rejection, the message that
# names its cause. One FAIL line and exit 1 on the first failing case, then
# one pass line per case and a case count.
set -eu

script_dir=$(CDPATH='' cd "$(dirname "$0")" && pwd)
verify="$script_dir/verify_rmw_release_build.sh"
work=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-verify-rmw-release-test.XXXXXX")
trap 'rm -rf "$work"' EXIT INT TERM

fail() {
    printf 'FAIL: %s\n' "$*" >&2
    exit 1
}

mkdir -p "$work/bin"
cat > "$work/bin/uname" <<'EOF'
#!/bin/sh
if [ "${1:-}" = "-m" ]; then printf '%s\n' "${FAKE_HOST_ARCH:-x86_64}"; else exec /usr/bin/uname "$@"; fi
EOF
cat > "$work/bin/readelf" <<'EOF'
#!/bin/sh
case "${1:-}" in
    -h)
        [ "${FAKE_NOT_ELF:-0}" = 1 ] && { echo "readelf: Error: Not an ELF file" >&2; exit 1; }
        printf 'ELF Header:\n'
        printf '  Class:                             %s\n' "${FAKE_ELF_CLASS:-ELF64}"
        printf '  Type:                              %s\n' "${FAKE_ELF_TYPE:-DYN (Shared object file)}"
        printf '  Machine:                           %s\n' "${FAKE_ELF_MACHINE:-Advanced Micro Devices X86-64}"
        ;;
    --dyn-syms)
        # Defined, exported functions, then every name again as an undefined
        # reference, then any extra entries a case adds.
        printf '\nSymbol table .dynsym contains entries:\n'
        printf '   Num:    Value          Size Type    Bind   Vis      Ndx Name\n'
        if [ "${FAKE_RMW_SYMBOLS:-all}" = all ]; then
            syms=$humble_rmw_symbols
        else
            syms=''
        fi
        for s in $syms; do
            [ "$s" = "${FAKE_RMW_MISSING:-}" ] && continue
            printf '%5d: 0000000000001000    32 FUNC    GLOBAL DEFAULT   11 %s\n' 1 "$s"
        done
        for s in $humble_rmw_symbols; do
            printf '%5d: 0000000000000000     0 FUNC    GLOBAL DEFAULT  UND %s\n' 1 "$s"
        done
        if [ -n "${FAKE_RMW_EXTRA:-}" ]; then printf '%b\n' "$FAKE_RMW_EXTRA"; fi
        exit 0
        ;;
    --version-info)
        if [ "${FAKE_NO_GLIBC:-0}" != 1 ]; then
            printf 'Version needs section:\n'
            for v in ${FAKE_GLIBC_VERSIONS:-GLIBC_2.2.5 GLIBC_2.17 GLIBC_2.34}; do
                printf '  0x0010: Name: %s  Flags: none  Version: 4\n' "$v"
            done
        fi
        ;;
    *) echo "fake readelf: unexpected arguments: $*" >&2; exit 2 ;;
esac
EOF
cat > "$work/bin/docker" <<'EOF'
#!/bin/sh
if [ "${FAKE_DOCKER_EXEC:-0}" != 1 ]; then
    printf '%s\n' "${FAKE_DOCKER_OUTPUT:-rclpy loaded: rmw_cerulion}"
    exit "${FAKE_DOCKER_STATUS:-0}"
fi
# Run the container script, the last argument, as the container would, with
# the -e variables and the -v mount, rooted at the stand-in directory.
mount=''
prev=''
for a in "$@"; do
    if [ "$prev" = "-e" ]; then export "$a"; fi
    if [ "$prev" = "-v" ]; then mount=${a%%:*}; fi
    prev=$a
    script=$a
done
export CERULION_RMW_VERIFY_ROOT="$FAKE_CONTAINER_ROOT"
rm -rf "$FAKE_CONTAINER_ROOT/rmw"
ln -s "$mount" "$FAKE_CONTAINER_ROOT/rmw"
exec bash -c "$script"
EOF
cat > "$work/bin/ldd" <<'EOF'
#!/bin/sh
if [ "${1:-}" = "--version" ]; then echo "ldd (fake) 2.35"; exit 0; fi
if [ "${FAKE_LDD_NOT_FOUND:-0}" = 1 ]; then
    printf '\tlibmissing.so.1 => not found\n'
else
    printf '\tlibc.so.6 => /lib/libc.so.6\n'
fi
EOF
cat > "$work/bin/timeout" <<'EOF'
#!/bin/sh
shift
exec "$@"
EOF
cat > "$work/bin/python3" <<'EOF'
#!/bin/sh
cat > /dev/null
printf '%s\n' "${FAKE_DOCKER_OUTPUT:-rclpy loaded: rmw_cerulion}"
EOF
chmod +x "$work/bin/uname" "$work/bin/readelf" "$work/bin/docker" \
    "$work/bin/ldd" "$work/bin/timeout" "$work/bin/python3"

# The 87 rmw functions Humble looks up, derived independently of the verifier
# from ros2/rmw_implementation tag 2.8.6, commit a0f867e8787cc522300e6971013c423ca59c0059
# (rmw_implementation/src/functions.cpp):
# rmw_init, looked up by name, and the 86 names in prefetch_symbols(). The fake
# exports are built from this list, so a wrong name in the verifier fails here.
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
export humble_rmw_symbols

# The verifier's own list must name exactly these functions.
verifier_rmw_symbols=$(sed -n "/humble_rmw_symbols='/,/^    '$/p" "$verify" | sed '1d;$d')
printf '%s\n' "$verifier_rmw_symbols" | tr -s '[:space:]' '\n' | sed '/^$/d' | LC_ALL=C sort -u > "$work/verifier-names"
printf '%s\n' "$humble_rmw_symbols" | tr -s '[:space:]' '\n' | sed '/^$/d' | LC_ALL=C sort -u > "$work/humble-names"
if ! cmp -s "$work/humble-names" "$work/verifier-names"; then
    missing=$(comm -23 "$work/humble-names" "$work/verifier-names" | tr '\n' ' ')
    extra=$(comm -13 "$work/humble-names" "$work/verifier-names" | tr '\n' ' ')
    fail "the verifier's Humble rmw list differs from the 87 functions Humble looks up; missing:${missing:- none}; extra:${extra:- none}"
fi
printf 'ok: the verifier lists exactly the 87 rmw functions Humble looks up\n'

# A stand-in for the container root, whose setup.bash sets the ROS_DISTRO a
# case asks for.
FAKE_CONTAINER_ROOT="$work/container"
export FAKE_CONTAINER_ROOT
mkdir -p "$FAKE_CONTAINER_ROOT/opt/ros/humble"

cases=0

# fresh_out: a complete, valid output directory.
fresh_out() {
    rm -rf "$work/out"
    mkdir -p "$work/out"
    printf 'not a real library\n' > "$work/out/librmw_cerulion.so"
    printf '== file ==\n' > "$work/out/librmw_cerulion.so.evidence.txt"
    printf 'ROS_DISTRO=humble\nAMENT_PREFIX_PATH=/opt/ros/humble\n' > "$work/out/build-env.txt"
}

# expect CASE WANT_STATUS WANT_TEXT [VAR=VALUE...]: run the verifier on the
# fixture with the given shim settings.
expect() {
    name=$1
    want_status=$2
    want_text=$3
    shift 3
    set +e
    env PATH="$work/bin:$PATH" "$@" sh "$verify" humble "$work/out" > "$work/log" 2>&1
    status=$?
    set -e
    if [ "$status" -ne "$want_status" ]; then
        cat "$work/log" >&2
        fail "$name: exit status $status, wanted $want_status"
    fi
    if [ -n "$want_text" ] && ! grep -qF -- "$want_text" "$work/log"; then
        cat "$work/log" >&2
        fail "$name: output does not contain '$want_text'"
    fi
    cases=$((cases + 1))
    printf 'ok: %s\n' "$name"
}

fresh_out
expect "a complete build on its own architecture passes" 0 "VERIFY_RMW_RELEASE_BUILD_PASS humble x86_64"

fresh_out
expect "an aarch64 library passes on an aarch64 host" 0 "VERIFY_RMW_RELEASE_BUILD_PASS humble aarch64" \
    FAKE_HOST_ARCH=aarch64 FAKE_ELF_MACHINE=AArch64

fresh_out
expect "GLIBC_2.35 itself is within Ubuntu 22.04" 0 "highest GLIBC_2.35 <= GLIBC_2.35" \
    FAKE_GLIBC_VERSIONS="GLIBC_2.17 GLIBC_2.35"

fresh_out
rm "$work/out/librmw_cerulion.so.evidence.txt"
expect "a missing evidence file is rejected" 1 "missing or empty output: $work/out/librmw_cerulion.so.evidence.txt"

fresh_out
: > "$work/out/build-env.txt"
expect "an empty build-env.txt is rejected" 1 "missing or empty output: $work/out/build-env.txt"

fresh_out
rm "$work/out/librmw_cerulion.so"
expect "a missing library is rejected" 1 "missing or empty output: $work/out/librmw_cerulion.so"

fresh_out
printf 'ROS_DISTRO=jazzy\n' > "$work/out/build-env.txt"
expect "a library built for another distro is rejected" 1 "build-env.txt does not record ROS_DISTRO=humble"

fresh_out
printf 'ROS_DISTRO=humble_extra\n' > "$work/out/build-env.txt"
expect "a distro name that only starts with humble is rejected" 1 "build-env.txt does not record ROS_DISTRO=humble"

fresh_out
expect "a file that is not ELF is rejected" 1 "readelf" FAKE_NOT_ELF=1

fresh_out
expect "a 32-bit library is rejected" 1 "is not an ELF64 object" FAKE_ELF_CLASS=ELF32

fresh_out
expect "an executable, not a shared object, is rejected" 1 "is not a shared object" FAKE_ELF_TYPE="EXEC (Executable file)"

fresh_out
expect "an aarch64 library on an x86_64 host is rejected" 1 "is built for 'AArch64', but this host is x86_64" \
    FAKE_ELF_MACHINE=AArch64

fresh_out
expect "an x86_64 library on an aarch64 host is rejected" 1 "is built for 'Advanced Micro Devices X86-64', but this host is aarch64" \
    FAKE_HOST_ARCH=aarch64

fresh_out
expect "an unsupported host architecture is rejected" 1 "unsupported host architecture: riscv64" FAKE_HOST_ARCH=riscv64

fresh_out
expect "a library that needs GLIBC_2.36 is rejected" 1 "requires GLIBC_2.36, newer than the GLIBC_2.35" \
    FAKE_GLIBC_VERSIONS="GLIBC_2.17 GLIBC_2.36"

fresh_out
expect "a library that needs GLIBC_3.0 is rejected" 1 "requires GLIBC_3.0, newer than the GLIBC_2.35" \
    FAKE_GLIBC_VERSIONS="GLIBC_2.17 GLIBC_3.0"

fresh_out
expect "a library with no glibc versions is rejected" 1 "records no GLIBC symbol versions" FAKE_NO_GLIBC=1

fresh_out
expect "a container that fails to load the library is rejected" 1 "the library did not load inside ros:humble-ros-base" \
    FAKE_DOCKER_STATUS=1 FAKE_DOCKER_OUTPUT="ImportError: librclpy something"

fresh_out
expect "rclpy loading another rmw is rejected" 1 "did not load rmw_cerulion" \
    FAKE_DOCKER_OUTPUT="rclpy loaded: rmw_fastrtps_cpp"

fresh_out
expect "a pass line that is not the whole line is rejected" 1 "did not load rmw_cerulion" \
    FAKE_DOCKER_OUTPUT="rclpy loaded: rmw_cerulion (fallback)"

fresh_out
expect "a library that exports all 87 rmw functions humble looks up passes" 0 "rmw symbols ok: all 87"

fresh_out
expect "a library that exports no rmw functions is rejected" 1 "does not export these rmw functions" \
    FAKE_RMW_SYMBOLS=none

fresh_out
expect "a library missing exactly one rmw function is rejected, naming it" 1 \
    "does not export these rmw functions that humble looks up: rmw_take_event" \
    FAKE_RMW_MISSING=rmw_take_event
set +e
env PATH="$work/bin:$PATH" FAKE_RMW_MISSING=rmw_take_event sh "$verify" humble "$work/out" > "$work/log" 2>&1
set -e
[ "$(grep -c 'does not export these rmw functions that humble looks up: rmw_take_event$' "$work/log")" -eq 1 ] ||
    fail "one missing rmw function is not named alone"
printf 'ok: only the missing rmw function is named\n'

fresh_out
expect "an rmw function that is only an undefined reference does not count as exported" 1 \
    "does not export these rmw functions that humble looks up: rmw_wait" FAKE_RMW_MISSING=rmw_wait

# The checks inside the container: the fake docker runs the real container
# script against the stand-in root.
fresh_out
printf 'export ROS_DISTRO=humble AMENT_PREFIX_PATH=/opt/ros/humble\n' > "$FAKE_CONTAINER_ROOT/opt/ros/humble/setup.bash"
expect "the container script passes when ROS_DISTRO is humble and ldd resolves everything" 0 \
    "VERIFY_RMW_RELEASE_BUILD_PASS humble x86_64" FAKE_DOCKER_EXEC=1

fresh_out
printf 'export ROS_DISTRO=jazzy AMENT_PREFIX_PATH=/opt/ros/jazzy\n' > "$FAKE_CONTAINER_ROOT/opt/ros/humble/setup.bash"
expect "a container whose ROS_DISTRO is not humble is rejected" 1 \
    "expected ROS_DISTRO=humble, got jazzy" FAKE_DOCKER_EXEC=1

fresh_out
printf 'export AMENT_PREFIX_PATH=/opt/ros/humble\n' > "$FAKE_CONTAINER_ROOT/opt/ros/humble/setup.bash"
expect "a container with no ROS_DISTRO is rejected" 1 \
    "expected ROS_DISTRO=humble, got" FAKE_DOCKER_EXEC=1

fresh_out
printf 'export ROS_DISTRO=humble AMENT_PREFIX_PATH=/opt/ros/humble\n' > "$FAKE_CONTAINER_ROOT/opt/ros/humble/setup.bash"
expect "a library with a dependency ldd cannot find inside the container is rejected" 1 \
    "ldd reports a missing dependency inside humble" FAKE_DOCKER_EXEC=1 FAKE_LDD_NOT_FOUND=1

set +e
sh "$verify" humble > /dev/null 2>&1
status=$?
set -e
[ "$status" -eq 2 ] || fail "a missing argument exits $status, wanted 2"
cases=$((cases + 1))
printf 'ok: a missing argument is a usage error\n'

set +e
env PATH="$work/bin:$PATH" sh "$verify" Humble "$work/out" > "$work/log" 2>&1
status=$?
set -e
[ "$status" -eq 1 ] || fail "an upper-case distro exits $status, wanted 1"
grep -qF "DISTRO must be a lower-case ROS 2 distro name" "$work/log" || fail "an upper-case distro is not named"
cases=$((cases + 1))
printf 'ok: an upper-case distro name is rejected\n'

set +e
env PATH="$work/bin:$PATH" sh "$verify" humble "$work/missing" > "$work/log" 2>&1
status=$?
set -e
[ "$status" -eq 1 ] || fail "a missing output directory exits $status, wanted 1"
grep -qF "no such output directory" "$work/log" || fail "a missing output directory is not named"
cases=$((cases + 1))
printf 'ok: a missing output directory is rejected\n'

[ "$cases" -ge 31 ] || fail "only $cases cases ran, wanted at least 31"
printf 'test_verify_rmw_release_build: %s cases passed\n' "$cases"
