#!/usr/bin/env bash
set -euo pipefail

reject() { echo "Unexpected APT call: $*" >&2; exit 90; }
lists='' sources='' strict=''
while [[ "${1:-}" == -o ]]; do
    case "$2" in
        Dir::State::Lists=*) lists="${2#*=}" ;;
        Dir::Etc::SourceParts=*) sources="${2#*=}" ;;
        APT::Update::Error-Mode=any) strict=1 ;;
        *) reject "$2" ;;
    esac
    shift 2
done
[[ "$DEBIAN_FRONTEND" == noninteractive && "$strict" == 1 &&
   "$lists" == /*/lists && -d "$lists" ]] || reject "unsafe or missing transaction options"
if [[ "$APT_TEST_MODE" == setup ]]; then
    [[ "$sources" == "${lists%/lists}/sources" ]] || reject "missing setup source scope"
    [[ ! -e "$sources/ros2-snapshots.list" && ! -L "$sources/ros2-snapshots.list" ]] || reject "snapshot visible to setup"
    for part in security.list ubuntu.sources; do
        cmp -s "$APT_TEST_PARTS/$part" "$sources/$part" || reject "missing Ubuntu source: $part"
    done
else
    [[ -z "$sources" ]] || reject "demo sources are filtered"
fi

case "${1:-}" in
    update)
        [[ "$#" == 1 && ! -e "$lists/index" ]] || reject "update did not start with fresh lists"
        printf '%s\n' update >> "$APT_TEST_TRACE"
        printf '%s\n' "${lists%/lists}" > "$APT_TEST_SCRATCH"
        : > "$lists/index"
        if [[ "$APT_TEST_FAULT" == update ]]; then echo 'E: test update failed' >&2; exit 100; fi
        ;;
    --print-uris)
        [[ "$#" == 3 && "$2" == download && -f "$lists/index" ]] || reject "$@"
        printf 'uri %s\n' "$3" >> "$APT_TEST_TRACE"
        origin="http://snapshots.ros.org/$ROS_DISTRO/final/ubuntu"
        if [[ "$3" == *-py ]]; then
            if [[ "$APT_TEST_FAULT" == lookup ]]; then echo 'E: test URI lookup failed' >&2; exit 43; fi
            if [[ "$APT_TEST_FAULT" == origin ]]; then origin=http://example.invalid; fi
        fi
        printf "'%s/pool/main/%s.deb' %s.deb 1\n" "$origin" "$3" "$3"
        ;;
    install)
        [[ -f "$lists/index" ]] || reject "install before a fresh update"
        printf '%s\n' "$*" >> "$APT_TEST_TRACE"
        if [[ "$APT_TEST_FAULT" == install ]]; then echo 'E: test install failed' >&2; exit 42; fi
        ;;
    *) reject "$@" ;;
esac
