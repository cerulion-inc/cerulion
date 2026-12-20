#!/usr/bin/env bash
# SPDX-License-Identifier: AGPL-3.0-only
# Run inside a sourced Humble or Jazzy Linux container. The build directory
# must contain cerulion, librmw_cerulion.so and libtest_node_resim_increment.so
# from the same checkout.
set -eo pipefail
case "${ROS_DISTRO:-}" in humble|jazzy) ;; *) echo "source ROS Humble or Jazzy first" >&2; exit 2;; esac
bin=$(realpath "${1:?usage: run.sh <binary-directory> <new-results-directory>}")
mkdir "${2:?a new results directory is required}"
results=$(realpath "$2")
fixture=$(cd "$(dirname "$0")" && pwd)
prefix="$results/install"
cmake -S "$fixture" -B "$results/build" -DCMAKE_INSTALL_PREFIX="$prefix" -DBUILD_TESTING=OFF
cmake --build "$results/build"
cmake --install "$results/build"
mkdir -p "$prefix/lib"
ln -s "$bin/librmw_cerulion.so" "$prefix/lib/librmw_cerulion.so"
export AMENT_PREFIX_PATH="$prefix:${AMENT_PREFIX_PATH:-}" LD_LIBRARY_PATH="$bin:${LD_LIBRARY_PATH:-}"
export RMW_IMPLEMENTATION=rmw_cerulion CERULION_LIB_DIR="$bin" CERULION_NETWORK=off
exercise() {
    local action=$1 name=$2
    shift 2
    python3 -B "$fixture/check.py" "$action" "$results/$name" --cli "$bin/cerulion" \
        --binary "$prefix/lib/graph_resim_fixture/pipeline" "$@"
}
exercise capture ordinary
exercise run ordinary --unchanged --policy pinned --runs 1
exercise run ordinary
exercise run ordinary --fault extra
exercise run ordinary --fault extra --policy pinned --runs 1
exercise run ordinary --fault crash --runs 1
exercise run ordinary --fault stall --runs 1
exercise isolation ordinary
exercise capture implicit --listener implicit
exercise run implicit --listener implicit --runs 1
exercise capture stale --stale
exercise run stale --stale --runs 1
GRAPH_FIXTURE_DELAY_TF=1 exercise run stale --stale --fault extra --runs 1
exercise run stale --stale --policy pinned --runs 1
exercise capture accumulating --mode sum
exercise run accumulating --mode sum --resume-at 42
exercise run accumulating --mode refuse --resume-at 42 --runs 1
exercise capture timer --timer-probe
exercise run timer --timer-probe --runs 1
exercise capture mixed --mixed
exercise run mixed --mixed
exercise run mixed --mixed --fault extra --policy rederive
exercise run mixed --mixed --fault extra --policy pinned
exercise capture mixed-sum --mixed --mode sum
exercise run mixed-sum --mixed --mode sum --resume-at 42
