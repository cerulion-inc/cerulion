#!/usr/bin/env bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"

BENCH_PY="$REPO_ROOT/benches/latency/bench.py"
RANGES_FILE="$REPO_ROOT/benches/latency/expected-ranges.yaml"

VARIANT="quiescent"
CHECK_ONLY=0

usage() {
    cat <<'USAGE'
Usage: ./tools/scripts/reproduce_benchmarks.sh [--variant VARIANT] [--check-only]

Variants: quiescent (default), fixed100, backtoback.
Use --check-only to check prerequisites without running any benchmark.
Set REPRODUCE_YES=1 to accept a baseline capture on an unmeasured host.
See benches/latency/README.md for measurements and result files.
USAGE
}

while [ "$#" -gt 0 ]; do
    case "$1" in
        --variant)
            case "${2:-}" in
                quiescent|fixed100|backtoback) VARIANT="$2"; shift 2 ;;
                *) echo "error: --variant must be quiescent, fixed100 or backtoback" >&2; exit 2 ;;
            esac
            ;;
        --check-only) CHECK_ONLY=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *) echo "error: unknown arg: $1" >&2; usage >&2; exit 2 ;;
    esac
done

bold() { printf '\033[1m%s\033[0m\n' "$*"; }
note() { printf '  %s\n' "$*"; }
warn() { printf '  \033[33m! %s\033[0m\n' "$*"; }
fatal_hint() { printf '  \033[31mX %s\033[0m\n' "$*"; }

have() { command -v "$1" >/dev/null 2>&1; }

for _override in CER_BENCH_SMOKE_N CER_BENCH_TARGET_SAMPLES CER_BENCH_WARMUP CER_BENCH_PAYLOAD_SIZES; do
    if [ "$(eval "printf '%s' \"\${$_override+set}\"")" = "set" ]; then
        printf '  \033[33m! %s is exported (value: %s) — unsetting it for this full-fidelity run\033[0m\n' \
            "$_override" "$(eval "printf '%s' \"\${$_override}\"")"
        printf '  (ambient overrides would silently degrade the sweep artifact)\n'
        unset "$_override"
    fi
done

bold "=== Prerequisite checks ==="

HARD_FAIL=0
DOCKER_OK=1
CHRT_OK=1

if [ "$(uname -s)" != "Linux" ]; then
    fatal_hint "this script requires a Linux host (found: $(uname -s))."
    note "On macOS / Windows, drive benches/latency/bench.py directly — see"
    note "benches/latency/README.md (chrt and docker-dependent cells are skipped there)."
    HARD_FAIL=1
fi

if [ "$(uname -m)" != "x86_64" ]; then
    warn "architecture is $(uname -m), not x86_64 — the sweep will run, but the"
    note "numbers are not comparable against x86_64 result sets."
fi

if have python3; then
    note "python3: $(python3 --version 2>&1)"
else
    fatal_hint "python3 not found. Install with:"
    note "    sudo apt install -y python3"
    HARD_FAIL=1
fi

if have cargo && have rustc; then
    note "rust: $(rustc --version 2>&1)"
else
    fatal_hint "cargo/rustc not found. Install with:"
    note "    curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh"
    HARD_FAIL=1
fi

if have docker && timeout 10 docker info >/dev/null 2>&1; then
    note "docker: daemon reachable"
else
    DOCKER_OK=0
    warn "docker unavailable (CLI missing or daemon unreachable) — ROS 2 cells will be SKIPPED."
    note "Install with:"
    note "    sudo apt install -y docker.io && sudo usermod -aG docker \$USER  # then re-login"
fi

if timeout 5 chrt -f 80 true 2>/dev/null || timeout 5 sudo -n chrt -f 80 true 2>/dev/null; then
    note "chrt: SCHED_FIFO prio 80 permitted"
else
    CHRT_OK=0
    warn "chrt -f 80 not permitted — chrt-on cells will be SKIPPED (bench.py warns"
    note "once per sweep step and records a *_chrt1 skip in the run's run.json)."
    note "Allow with: add 'your-user - rtprio 99' to /etc/security/limits.conf and re-login,"
    note "or configure passwordless sudo for chrt."
fi

if [ "$HARD_FAIL" -eq 1 ]; then
    echo ""
    echo "Missing hard prerequisites — install the tools above and re-run." >&2
    exit 2
fi

if [ "$CHECK_ONLY" -eq 1 ]; then
    echo ""
    bold "Check-only mode: prerequisites OK (docker_ok=$DOCKER_OK chrt_ok=$CHRT_OK). No benches run."
    exit 0
fi

# shellcheck source=lib/machine_hash.sh
source "$SCRIPT_DIR/lib/machine_hash.sh"

MH="$(compute_live_machine_hash)"
GIT_SHA="$(git -C "$REPO_ROOT" rev-parse HEAD)"
bold ""
bold "=== Machine identity ==="
note "machine_hash: $MH"
note "git sha:      $GIT_SHA"

baseline_present() {
    python3 - "$RANGES_FILE" "$MH" "$VARIANT" <<'PYEOF'
import sys
from pathlib import Path
ranges, mh, variant = Path(sys.argv[1]), sys.argv[2], sys.argv[3]
sys.path.insert(0, str(ranges.parent))
try:
    import bench
except Exception as e:                                   # noqa: BLE001
    print(f"  ! could not import benches/latency/bench.py ({e}) — treating "
          f"it as no baseline", file=sys.stderr)
    sys.exit(1)
try:
    data = bench.parse_expected_ranges(ranges.read_text(), str(ranges))
    bench.validate_expected_ranges(data, str(ranges))
    host = (data.get("hosts") or {}).get(mh) or {}
    ok = bool((host.get("rtt_p50_ns") or {}).get(variant))
except Exception as e:                                   # noqa: BLE001
    print(f"  ! could not use {ranges} ({e}) — treating it as no baseline",
          file=sys.stderr)
    ok = False
sys.exit(0 if ok else 1)
PYEOF
}

if ! baseline_present; then
    echo ""
    warn "no $VARIANT smoke-gate baseline for this host (machine_hash $MH) in"
    note "$(realpath --relative-to="$REPO_ROOT" "$RANGES_FILE")"
    CAPTURE=no
    if [ "${REPRODUCE_YES:-0}" = "1" ]; then
        CAPTURE=yes
        note "REPRODUCE_YES=1 — capturing a smoke baseline first."
    elif [ -t 0 ]; then
        read -r -p "  Run 'bench.py smoke --capture-baseline' first (~minutes)? [y/N] " REPLY || REPLY=""
        case "$REPLY" in [yY]*) CAPTURE=yes ;; esac
    else
        note "non-interactive and REPRODUCE_YES not set — skipping baseline capture."
    fi
    if [ "$CAPTURE" = "yes" ]; then
        if python3 "$BENCH_PY" smoke --variant "$VARIANT" --capture-baseline; then
            note "baseline captured — review + commit $(realpath --relative-to="$REPO_ROOT" "$RANGES_FILE")"
        else
            warn "baseline capture exited non-zero — continuing with the full sweep"
        fi
    fi
fi

echo ""
bold "=== Running the sweep (variant=$VARIANT) ==="
SWEEP_RC=0
PLOT_CHRT=0
if [ "$CHRT_OK" -eq 1 ]; then PLOT_CHRT=both; fi
if [ "$DOCKER_OK" -eq 1 ]; then
    python3 "$BENCH_PY" full --variant "$VARIANT" --chrt both --build-image \
        || SWEEP_RC=$?
else
    warn "docker unavailable — running native + workspace + post-processing only."
    python3 "$BENCH_PY" native --variant "$VARIANT" --chrt both || SWEEP_RC=$?
    python3 "$BENCH_PY" workspace --variant "$VARIANT" --chrt both || SWEEP_RC=$?
    CSV_RC=0
    python3 "$BENCH_PY" compile-csv --variant "$VARIANT" || CSV_RC=$?
    if [ "$CSV_RC" -ne 0 ]; then SWEEP_RC=$CSV_RC; fi
    if [ "$CSV_RC" -ne 0 ]; then
        warn "compile-csv failed (rc=$CSV_RC) — SKIPPING plots rather than rendering"
        note "figures from a partial CSV set. Fix the compile and re-run."
    elif python3 "$BENCH_PY" plots --variant "$VARIANT" --chrt "$PLOT_CHRT" \
            --group native --group workspace --skip-missing; then
        note "plots: groups native+workspace at --chrt $PLOT_CHRT — what this branch"
        note "measured. The ros2 groups need docker; re-run with docker for the full matrix."
    else
        SWEEP_RC=$?
    fi
fi
echo ""
if [ "$SWEEP_RC" -eq 0 ]; then
    bold "=== Done ==="
    note "artifacts: benches/latency/results/${MH}-<date>-$VARIANT/ (raw .bins, CSVs, run.json)"
    note "publishing a run = committing its run dir under docs/benchmarks/results/ — see docs/benchmarks/README.md"
    note "before publishing, read run.json's skip inventory: exit 0 means no step"
    note "FAILED, not that every cell ran (a host limitation is a skip, not an error)."
else
    bold "=== INCOMPLETE (rc=$SWEEP_RC) ==="
    warn "a sweep or post-processing step failed — this run is NOT publishable as it stands."
    note "whatever was produced remains under benches/latency/results/${MH}-<date>-$VARIANT/;"
    note "read the step's own error above, fix it, and re-run. The rc is propagated at exit."
fi
exit "$SWEEP_RC"
