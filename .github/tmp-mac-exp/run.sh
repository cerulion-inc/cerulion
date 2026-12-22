#!/bin/bash
set -uo pipefail
os="$1"
mkdir -p mac-exp-logs
exp="$PWD/.github/tmp-mac-exp"
git worktree add --detach ../exp-src a03884e8
cd ../exp-src

run_variant() {
  local name="$1"
  shift
  git checkout -- crates/cerulion_remoted/src/act_verbs.rs
  for patch in "$@"; do
    git apply "$exp/$patch"
  done
  echo "variant=$name os=$os patches=$*"
  cargo test --locked -p cerulion_remoted --lib --no-run > "$GITHUB_WORKSPACE/mac-exp-logs/${name}-build.log" 2>&1
  echo "build_exit=$?"
  local fails=0
  for i in $(seq 1 "$ITERS"); do
    local log="$GITHUB_WORKSPACE/mac-exp-logs/${name}-iter-$i.log"
    cargo test --locked -p cerulion_remoted --lib -- --nocapture > "$log" 2>&1
    local st=$?
    local result
    result=$(grep -E '^test result:' "$log" | tail -n 1)
    echo "variant=$name iter=$i exit=$st $result"
    if [ "$st" -ne 0 ]; then fails=$((fails+1)); fi
    grep -E 'publish failed|must be allowed|stopped after' "$log" | head -n 6
  done
  echo "variant=$name failures=$fails of $ITERS"
  cargo test --locked -p cerulion_remoted --lib measure_exact_500ms_overshoot_idle_and_loaded -- --ignored --nocapture > "$GITHUB_WORKSPACE/mac-exp-logs/${name}-overshoot.log" 2>&1
  grep -E 'overshoot' "$GITHUB_WORKSPACE/mac-exp-logs/${name}-overshoot.log" || true
}

run_variant unchanged
run_variant instrumented instrument.patch
run_variant nevercut instrument.patch nevercut.patch
run_variant margin250 instrument.patch margin250.patch
run_variant lastframe instrument.patch lastframe.patch
