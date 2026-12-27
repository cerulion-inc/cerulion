#!/bin/sh
#
# Prove the ROS 2 Humble rmw archive a release ships carries a working
# Humble library, on Ubuntu 22.04, through the shipped CLI.
#
# Unpacks the release's Linux archive (the CLI and its ROS 2 Jazzy rmw) and
# the Humble rmw archive of the same target inside a clean
# `ros:humble-ros-base` container (Ubuntu 22.04 with ros-humble-ros-base and
# no Cerulion). The container half is verify_rmw_humble_archive_container.sh.
#
# Usage: verify_rmw_humble_archive.sh MAIN_ARCHIVE HUMBLE_ARCHIVE TARGET OUT_DIR
#
# MAIN_ARCHIVE    cerulion-VERSION-TARGET.tar.gz, beside its .sha256 file
# HUMBLE_ARCHIVE  cerulion-rmw-humble-VERSION-TARGET.tar.gz, beside its .sha256
# TARGET          x86_64-unknown-linux-gnu or aarch64-unknown-linux-gnu
#
# Every log the container writes lands in OUT_DIR; OUT_DIR/result.txt holds
# VERIFY_RMW_HUMBLE_ARCHIVE_PASS on success.
#
# Env:
#   CERULION_RMW_VERIFY_IMAGE   container image (default ros:humble-ros-base)
set -eu

usage() {
    printf 'usage: %s MAIN_ARCHIVE HUMBLE_ARCHIVE TARGET OUT_DIR\n' "$0" >&2
}

die() {
    printf 'verify_rmw_humble_archive: %s\n' "$*" >&2
    exit 1
}

[ "$#" -eq 4 ] || {
    usage
    exit 2
}

main_arg=$1
humble_arg=$2
target=$3
out_arg=$4
script_dir=$(CDPATH='' cd "$(dirname "$0")" && pwd)
image=${CERULION_RMW_VERIFY_IMAGE:-ros:humble-ros-base}
container_script="$script_dir/verify_rmw_humble_archive_container.sh"

case "$target" in
    x86_64-unknown-linux-gnu | aarch64-unknown-linux-gnu) ;;
    *) die "TARGET must be x86_64-unknown-linux-gnu or aarch64-unknown-linux-gnu, got '$target'" ;;
esac

command -v docker >/dev/null 2>&1 || die "docker is required to verify the archives in $image"
[ -f "$container_script" ] || die "container script missing: $container_script"

# Both archives and their checksum files are copied into one input directory,
# so the container reads exactly the files named here and verifies each
# archive against the checksum shipped beside it.
for archive in "$main_arg" "$humble_arg"; do
    [ -f "$archive" ] || die "archive does not exist: $archive"
    [ -f "$archive.sha256" ] || die "checksum file does not exist: $archive.sha256"
done
main_name=$(basename "$main_arg")
humble_name=$(basename "$humble_arg")
case "$main_name" in
    cerulion-*-"$target".tar.gz) ;;
    *) die "MAIN_ARCHIVE must be cerulion-VERSION-$target.tar.gz, got '$main_name'" ;;
esac
case "$humble_name" in
    cerulion-rmw-humble-*-"$target".tar.gz) ;;
    *) die "HUMBLE_ARCHIVE must be cerulion-rmw-humble-VERSION-$target.tar.gz, got '$humble_name'" ;;
esac

mkdir -p "$out_arg"
out=$(CDPATH='' cd "$out_arg" && pwd)
in_dir="$out/archives"
rm -rf "$in_dir"
mkdir -p "$in_dir"
cp "$main_arg" "$main_arg.sha256" "$humble_arg" "$humble_arg.sha256" "$in_dir/"
rm -f "$out/result.txt"

# --shm-size: the 64M default starves iceoryx2's shared-memory segments.
# --init: an init process reaps the C++ nodes the python ros2 wrapper leaves
# behind when its group is stopped.
docker run --rm \
    --init \
    --shm-size=1g \
    -e MAIN_ARCHIVE="$main_name" \
    -e HUMBLE_ARCHIVE="$humble_name" \
    -e TARGET="$target" \
    -v "$in_dir":/in:ro \
    -v "$out":/out \
    -v "$container_script":/verify_humble.sh:ro \
    "$image" \
    bash /verify_humble.sh ||
    die "the container verification failed; logs are under $out"

grep -qx "VERIFY_RMW_HUMBLE_ARCHIVE_PASS $target" "$out/result.txt" 2>/dev/null ||
    die "the container did not record a pass in $out/result.txt"
printf 'verified %s\n' "$humble_name"
