#!/bin/sh
#
# test_verify_rmw_release_build.sh: the rejection table for
# tools/scripts/verify_rmw_release_build.sh.
#
# Offline, and builds nothing. readelf, uname and docker are PATH shims: the
# fake readelf prints an ELF header and a version-info section chosen by
# environment variables, the fake uname names the host architecture, and the
# fake docker writes the container output a case asks for and exits with the
# status it asks for. The output directory is a fixture of three files.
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
printf '%s\n' "${FAKE_DOCKER_OUTPUT:-rclpy loaded: rmw_cerulion}"
exit "${FAKE_DOCKER_STATUS:-0}"
EOF
chmod +x "$work/bin/uname" "$work/bin/readelf" "$work/bin/docker"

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

[ "$cases" -ge 23 ] || fail "only $cases cases ran, wanted at least 23"
printf 'test_verify_rmw_release_build: %s cases passed\n' "$cases"
