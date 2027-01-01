#!/usr/bin/env bash
set -u

if ! command -v python3 >/dev/null 2>&1; then
    printf '%s\n' 'verdict: python3 is required; install Python 3.10 or newer' >&2
    exit 2
fi

script_dir=${BASH_SOURCE[0]}
case "$script_dir" in
    */*) script_dir=${script_dir%/*} ;;
    *) script_dir=. ;;
esac

exec python3 -B "$script_dir/verdict.py" "$@"
