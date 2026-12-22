#!/bin/bash
# Shared helpers for the recorded sessions.
# Every command gets stdin from /dev/null, so a prompt fails instead of waiting,
# and a time limit, so a stall ends with exit 124. stdout stays the terminal.
EXIT_LOG="$PROOF/exit-codes.tsv"

stamp() { date '+%H:%M:%S'; }

# run_with_input <limit-seconds> <stdin-mode: none|yes> <command...>
run_with_input() {
  local limit=$1 mode=$2
  shift 2
  printf '\n[%s] $ %s\n' "$(stamp)" "$*"
  if [ "$mode" = yes ]; then
    "$@" < <(yes) &
  else
    "$@" < /dev/null &
  fi
  local pid=$!
  ( sleep "$limit"; kill -TERM "$pid" 2>/dev/null; sleep 5; kill -KILL "$pid" 2>/dev/null ) < /dev/null > /dev/null 2>&1 &
  local watcher=$!
  local rc=0
  wait "$pid" || rc=$?
  kill "$watcher" 2>/dev/null || true
  wait "$watcher" 2>/dev/null || true
  if [ "$rc" -ge 128 ]; then
    printf '[%s] [exit %d, killed: time limit %ss or signal] %s\n' "$(stamp)" "$rc" "$limit" "$*"
  else
    printf '[%s] [exit %d] %s\n' "$(stamp)" "$rc" "$*"
  fi
  printf '%d\t%s\n' "$rc" "$*" >> "$EXIT_LOG"
  return "$rc"
}

run() { run_with_input 120 none "$@"; }
