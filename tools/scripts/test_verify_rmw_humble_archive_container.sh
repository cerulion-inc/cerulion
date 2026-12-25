#!/usr/bin/env bash
#
# test_verify_rmw_humble_archive_container.sh: offline self-test for the
# replay verdict wait and heap hook checks in
# tools/scripts/verify_rmw_humble_archive_container.sh.
#
# Sources the real container script so its wait_for_final_verdict,
# read_verdict_field and check_hook_loaded functions run verbatim against
# temporary fixtures and a PATH shim for cerulion.
set -euo pipefail

script_dir=$(CDPATH='' cd "$(dirname "$0")" && pwd)
container_script="$script_dir/verify_rmw_humble_archive_container.sh"
work=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-verify-humble-container-test.XXXXXX")
bg_pids=()

cleanup_test() {
    for p in "${bg_pids[@]}"; do
        kill "$p" 2>/dev/null || true
        wait "$p" 2>/dev/null || true
    done
    rm -rf "$work"
}
trap cleanup_test EXIT INT TERM

fail() {
    printf 'FAIL: %s\n' "$*" >&2
    exit 1
}

# shellcheck source=verify_rmw_humble_archive_container.sh
source "$container_script"
stop_grace=2
cases=0

# --- Finding 1: wait_for_final_verdict ---

# Case 1: publish the final verdict only after the wait sees "running" and
# sleeps. Starting the writer late cannot make the verdict appear early.
v_transition="$work/transition.verdict.json"
napped="$work/transition.napped"
printf '{"verdict": "running", "log_complete": false, "units_recorded": 5, "units_served": 0}\n' > "$v_transition"
sleep() {
    printf '%s\n' "${1:-}" >> "$napped"
    command sleep "$@"
}
(
    until [ -e "$napped" ]; do
        command sleep 0.1
    done
    printf '{"verdict": "identical", "log_complete": true, "units_recorded": 5, "units_served": 5}\n' > "$v_transition.tmp"
    mv "$v_transition.tmp" "$v_transition"
) &
writer_pid=$!
bg_pids+=("$writer_pid")
# 60 s only bounds the wait for the transition; it returns as soon as it lands.
if ! wait_for_final_verdict "$v_transition" 60; then
    fail "case 1: wait_for_final_verdict failed when verdict transitioned from running to identical"
fi
unset -f sleep
[ -s "$napped" ] || fail "case 1: returned without waiting on the running verdict"
awk '$1 + 0 > 0 { ok = 1 } END { exit !ok }' "$napped" ||
    fail "case 1: polled with a zero delay: $(cat "$napped")"
got_verdict=$(read_verdict_field "$v_transition" verdict)
[ "$got_verdict" = identical ] || fail "case 1: expected verdict identical, got '$got_verdict'"
got_complete=$(read_verdict_field "$v_transition" log_complete)
[ "$got_complete" = true ] || fail "case 1: expected log_complete true, got '$got_complete'"
wait "$writer_pid"
cases=$((cases + 1))
printf 'pass: verdict running -> identical after a wait passes\n'

# Case 2: verdict file stays on "running" past the deadline -> must fail clearly.
v_stuck="$work/stuck.verdict.json"
printf '{"verdict": "running", "log_complete": false, "units_recorded": 5, "units_served": 0}\n' > "$v_stuck"
if wait_for_final_verdict "$v_stuck" 2 > "$work/stuck.out" 2> "$work/stuck.err"; then
    fail "case 2: wait_for_final_verdict passed while verdict stayed on running"
fi
grep -Fq 'stayed on verdict "running" after 2s' "$work/stuck.err" ||
    fail "case 2: missing clear timeout message: $(cat "$work/stuck.err")"
cases=$((cases + 1))
printf 'pass: verdict stuck on running past deadline fails clearly\n'

# --- Finding 2: check_hook_loaded ---

mkdir -p "$work/bin" "$work/hookdir" "$work/proc"
touch "$work/hookdir/libcerulion_heaphook.so"
hook_real=$(readlink -f "$work/hookdir/libcerulion_heaphook.so")

# Fake talker binary: optionally writes its fake /proc/<pid>/maps and/or
# prints a hook breadcrumb, then publishes and stays alive until signaled.
cat > "$work/bin/fake_talker" <<'EOF'
#!/usr/bin/env bash
set -eu
if [ "${FAKE_TALKER_MAP_HOOK:-0}" = 1 ]; then
    mkdir -p "$CERULION_PROC_ROOT/$$"
    printf '7f0000000000-7f0000001000 r-xp 00000000 00:00 1 %s\n' "$FAKE_EXPECTED_HOOK" > "$CERULION_PROC_ROOT/$$/maps"
else
    mkdir -p "$CERULION_PROC_ROOT/$$"
    printf '7f0000000000-7f0000001000 r-xp 00000000 00:00 1 /usr/lib/libc.so.6\n' > "$CERULION_PROC_ROOT/$$/maps"
fi
if [ -n "${FAKE_TALKER_HOOK_LINE:-}" ]; then
    printf '%s\n' "$FAKE_TALKER_HOOK_LINE" >&2
fi
printf "[INFO] [talker]: Publishing: 'Hello World: 1'\n"
trap 'exit 0' INT TERM
while :; do
    sleep 1
done
EOF
chmod 0755 "$work/bin/fake_talker"

# Fake cerulion CLI: simulates cerulion ros2 run [--prefix CMD] pkg exe.
# Prints the CLI auto-inject line and the Python launcher's own breadcrumb to
# its stderr (LAUNCHER_LOG), then runs fake_talker via --prefix if supplied.
cat > "$work/bin/cerulion" <<'EOF'
#!/usr/bin/env bash
set -eu
shift # ros2
shift # run
prefix=""
if [ "${1:-}" = "--prefix" ]; then
    prefix=$2
    shift 2
fi
printf 'auto-injecting the Cerulion heap hook into the ros2 child LD_PRELOAD: %s\n' "$FAKE_EXPECTED_HOOK" >&2
if [ -n "${FAKE_LAUNCHER_HOOK_LINE:-}" ]; then
    printf '%s\n' "$FAKE_LAUNCHER_HOOK_LINE" >&2
fi
if [ -n "$prefix" ]; then
    # shellcheck disable=SC2086 # ros2 run splits --prefix into words
    $prefix "$FAKE_TALKER_BIN" &
else
    "$FAKE_TALKER_BIN" &
fi
child=$!
trap 'kill -TERM "$child" 2>/dev/null || true; wait "$child" 2>/dev/null || true; exit 0' INT TERM
wait "$child"
EOF
chmod 0755 "$work/bin/cerulion"

export PATH="$work/bin:$PATH"
export CERULION_PROC_ROOT="$work/proc"
# Only bounds the wait for the talker's first line, which returns when it lands.
export CERULION_HOOK_DEADLINE=60
export FAKE_EXPECTED_HOOK="$hook_real"
export FAKE_TALKER_BIN="$work/bin/fake_talker"

# Case 3: launcher prints won_malloc=1, talker neither maps hook nor prints it -> must FAIL.
if FAKE_LAUNCHER_HOOK_LINE='cerulion heap hook loaded: abi v1 won_malloc=1' \
   FAKE_TALKER_MAP_HOOK=0 \
   FAKE_TALKER_HOOK_LINE='' \
   check_hook_loaded "$work/hookdir" "$work/c3-launcher.log" "$work/c3-talker.log" > "$work/c3.out" 2>&1; then
    fail "case 3: check_hook_loaded passed on a launcher-only hook line"
fi
grep -Fq 'does not map' "$work/c3.out" ||
    fail "case 3: expected missing maps diagnostic, got: $(cat "$work/c3.out")"
grep -Fq 'has no "cerulion heap hook loaded ... won_malloc=1" line' "$work/c3.out" ||
    fail "case 3: expected missing talker breadcrumb diagnostic, got: $(cat "$work/c3.out")"
cases=$((cases + 1))
printf 'pass: launcher-only hook line fails (missing maps and talker breadcrumb)\n'

# Case 4: launcher prints won_malloc=1, talker maps hook but prints won_malloc=0 -> must FAIL.
if FAKE_LAUNCHER_HOOK_LINE='cerulion heap hook loaded: abi v1 won_malloc=1' \
   FAKE_TALKER_MAP_HOOK=1 \
   FAKE_TALKER_HOOK_LINE='cerulion heap hook loaded: abi v1 won_malloc=0' \
   check_hook_loaded "$work/hookdir" "$work/c4-launcher.log" "$work/c4-talker.log" > "$work/c4.out" 2>&1; then
    fail "case 4: check_hook_loaded passed when talker printed won_malloc=0"
fi
grep -Fq 'has no "cerulion heap hook loaded ... won_malloc=1" line' "$work/c4.out" ||
    fail "case 4: expected missing talker breadcrumb diagnostic, got: $(cat "$work/c4.out")"
cases=$((cases + 1))
printf 'pass: talker with won_malloc=0 fails even when launcher prints won_malloc=1\n'

# Case 5: matching talker maps hook and prints won_malloc=1 -> must PASS.
if ! FAKE_LAUNCHER_HOOK_LINE='cerulion heap hook loaded: abi v1 won_malloc=1' \
     FAKE_TALKER_MAP_HOOK=1 \
     FAKE_TALKER_HOOK_LINE='cerulion heap hook loaded: abi v1 won_malloc=1' \
     check_hook_loaded "$work/hookdir" "$work/c5-launcher.log" "$work/c5-talker.log" > "$work/c5.out" 2>&1; then
    fail "case 5: check_hook_loaded failed for matching talker: $(cat "$work/c5.out")"
fi
cases=$((cases + 1))
printf 'pass: matching talker with mapped hook and won_malloc=1 passes\n'

printf 'test_verify_rmw_humble_archive_container: self-test OK (%d cases)\n' "$cases"
