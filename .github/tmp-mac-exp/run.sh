#!/usr/bin/env bash
set -euo pipefail

# Runs Parts A, B, and C on GitHub runners (macos-latest and ubuntu-latest).
# Also reusable locally on M3 Max via Part D (see M3_MODE=1).

REPO_ROOT="$(git rev-parse --show-toplevel)"
EXP_DIR="$REPO_ROOT/.github/tmp-mac-exp"
OUT_DIR="${OUT_DIR:-$REPO_ROOT/exp-logs}"
mkdir -p "$OUT_DIR"

MAIN_SHA="${MAIN_SHA:-6945a4142216ea9ad45fcf7864173f2835814fd8}"
PR_SHA="${PR_SHA:-a03884e83968f0d325cb5467f598a161fef93a0c}"
RUNS="${RUNS:-20}"

echo "=== ENV ===" | tee "$OUT_DIR/env.txt"
uname -a | tee -a "$OUT_DIR/env.txt"
rustc --version | tee -a "$OUT_DIR/env.txt"
cargo --version | tee -a "$OUT_DIR/env.txt"
if command -v sysctl >/dev/null 2>&1; then
  sysctl -n machdep.cpu.brand_string hw.ncpu hw.memsize 2>/dev/null | tee -a "$OUT_DIR/env.txt" || true
fi
if command -v nproc >/dev/null 2>&1; then
  nproc | tee -a "$OUT_DIR/env.txt" || true
fi
uptime | tee -a "$OUT_DIR/env.txt" || true

# ---- PART A: standalone Rust sleep + pacing benchmark (no cerulion code) ----
if [ "${SKIP_PART_A:-0}" = "1" ]; then
  echo "=== PART A: skipped (SKIP_PART_A=1, already captured in run 51097566858) ==="
else
  echo "=== PART A: sleep_bench ==="
  rustc -O "$EXP_DIR/sleep_bench.rs" -o "$OUT_DIR/sleep_bench"
  "$OUT_DIR/sleep_bench" | tee "$OUT_DIR/part_a_sleep_bench.txt"
fi

# Helper to create a clean detached worktree at a commit, sharing target dir for build speed
WT_BASE="${WT_BASE:-/tmp/mac-exp-wt}"
rm -rf "$WT_BASE"
mkdir -p "$WT_BASE"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$REPO_ROOT/target}"

cleanup() {
  for d in "$WT_BASE"/*; do
    if [ -d "$d" ]; then
      git -C "$REPO_ROOT" worktree remove --force "$d" 2>/dev/null || rm -rf "$d"
    fi
  done
  rm -rf "$WT_BASE"
}
trap cleanup EXIT

if [ "${SKIP_PART_B:-0}" = "1" ]; then
  echo "=== PART B0/B: skipped (SKIP_PART_B=1, already captured in run 51100230863) ==="
else
# ---- PART B0: unchanged a03884e8 overshoot (no-abort) for apples-to-apples comparison ----
echo "=== PART B0: unchanged a03884e8 overshoot ==="
git -C "$REPO_ROOT" worktree add --detach "$WT_BASE/b0" "$PR_SHA"
(
  cd "$WT_BASE/b0"
  git apply "$EXP_DIR/overshoot_no_abort.patch"
  cargo test --locked -p cerulion_remoted --lib     act_verbs::tests::measure_exact_500ms_overshoot_idle_and_loaded     -- --ignored --nocapture --test-threads=1     2>&1 | tee "$OUT_DIR/part_b0_unchanged_overshoot.txt"
)

# ---- PART B: yield_now pacing diagnosis patch on a03884e8 ----
echo "=== PART B: yield_now pacing on a03884e8 ==="
git -C "$REPO_ROOT" worktree add --detach "$WT_BASE/b" "$PR_SHA"
(
  cd "$WT_BASE/b"
  git apply "$EXP_DIR/yield_pacing.patch"
  git apply "$EXP_DIR/overshoot_no_abort.patch"
  cargo test --locked -p cerulion_remoted --lib     act_verbs::tests::measure_exact_500ms_overshoot_idle_and_loaded     -- --ignored --nocapture --test-threads=1     2>&1 | tee "$OUT_DIR/part_b_yield_overshoot.txt"

  echo "=== PART B: yield_now lib tests ($RUNS runs) ===" | tee "$OUT_DIR/part_b_yield_lib_summary.txt"
  pass=0
  fail=0
  for i in $(seq 1 "$RUNS"); do
    if cargo test --locked -p cerulion_remoted --lib       >"$OUT_DIR/part_b_yield_lib_$i.txt" 2>&1; then
      pass=$((pass + 1))
      echo "run $i: PASS" | tee -a "$OUT_DIR/part_b_yield_lib_summary.txt"
    else
      fail=$((fail + 1))
      echo "run $i: FAIL" | tee -a "$OUT_DIR/part_b_yield_lib_summary.txt"
      grep -E "FAILED|thread '.*' panicked" "$OUT_DIR/part_b_yield_lib_$i.txt"         | head -n 10 | tee -a "$OUT_DIR/part_b_yield_lib_summary.txt" || true
    fi
  done
  echo "TOTAL: pass=$pass fail=$fail" | tee -a "$OUT_DIR/part_b_yield_lib_summary.txt"
)

fi

# ---- PART C1: watcher stop latency on a03884e8 ----
echo "=== PART C1: watcher stop latency on a03884e8 ==="
git -C "$REPO_ROOT" worktree add --detach "$WT_BASE/c1" "$PR_SHA"
(
  cd "$WT_BASE/c1"
  python3 - "$EXP_DIR/watcher_a03884e8.rs.inc" <<'PY'
import sys
from pathlib import Path
inc = Path(sys.argv[1]).read_text()
av = Path("crates/cerulion_remoted/src/act_verbs.rs")
s = av.read_text()
idx = s.rfind("}")
assert idx != -1
av.write_text(s[:idx] + chr(10) + inc + chr(10) + "}" + chr(10))
PY
  cargo test --locked -p cerulion_remoted --lib     act_verbs::tests::measure_watcher_stop_latency_a03884e8     -- --ignored --nocapture --test-threads=1     2>&1 | tee "$OUT_DIR/part_c_watcher_a03884e8.txt"
)

# ---- PART C2: watcher stop latency on main ----
echo "=== PART C2: watcher stop latency on main ($MAIN_SHA) ==="
git -C "$REPO_ROOT" worktree add --detach "$WT_BASE/c2" "$MAIN_SHA"
(
  cd "$WT_BASE/c2"
  python3 - "$EXP_DIR/watcher_main.rs.inc" <<'PY'
import sys
from pathlib import Path
inc = Path(sys.argv[1]).read_text()
av = Path("crates/cerulion_remoted/src/act_verbs.rs")
s = av.read_text()
idx = s.rfind("}")
assert idx != -1
av.write_text(s[:idx] + chr(10) + inc + chr(10) + "}" + chr(10))
PY
  cargo test --locked -p cerulion_remoted --lib     act_verbs::tests::measure_watcher_stop_latency_main     -- --ignored --nocapture --test-threads=1     2>&1 | tee "$OUT_DIR/part_c_watcher_main.txt"
)

echo "=== DONE ==="
