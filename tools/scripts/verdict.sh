#!/usr/bin/env bash
set -u

if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'verdict: python3 is required; install Python 3.11 or newer' >&2
    exit 2
fi

if ! python3 -c 'import sys; raise SystemExit(0 if sys.version_info >= (3, 11) else 1)' >/dev/null 2>&1; then
    printf '%s\n' 'verdict: Python 3.11 or newer is required' >&2
    exit 2
fi

script_dir=${BASH_SOURCE[0]}
case "$script_dir" in
    */*) script_dir=${script_dir%/*} ;;
    *) script_dir=. ;;
esac

exec python3 -B "$script_dir/verdict.py" "$@"
