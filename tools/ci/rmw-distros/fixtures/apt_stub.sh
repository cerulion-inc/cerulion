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

[[ "$DEBIAN_FRONTEND" == noninteractive && "$strict" == 1 && -d "$lists" ]] || reject "unsafe or missing transaction options"

is_fallback=0
if [[ "$lists" == /*/fallback-lists ]]; then
    is_fallback=1
    scratch="${lists%/fallback-lists}"
    [[ "$APT_TEST_MODE" == demos ]] || reject "fallback used outside demos mode"
    [[ "$sources" == "$scratch/fallback-sources" ]] || reject "missing fallback source scope"
    [[ ! -e "$sources/ros2-snapshots.list" && ! -L "$sources/ros2-snapshots.list" ]] || reject "snapshot visible to fallback"
    for part in security.list ubuntu.sources; do
        cmp -s "$APT_TEST_PARTS/$part" "$sources/$part" || reject "missing Ubuntu source: $part"
    done
    keyring="$scratch/ros-archive-keyring.gpg"
    [[ -f "$keyring" ]] || reject "missing dearmored fallback keyring"
    keyring_mode="$(ls -ld "$keyring")"
    [[ "$keyring_mode" == -rw-r--r--* ]] || reject "unexpected keyring mode: $keyring_mode"
    expected_pkg_list="deb [ signed-by=$keyring ] http://packages.ros.org/ros2/ubuntu focal main"
    [[ -f "$sources/ros2-packages.list" && "$(< "$sources/ros2-packages.list")" == "$expected_pkg_list" ]] || reject "invalid fallback ros2-packages.list"
elif [[ "$lists" == /*/lists ]]; then
    scratch="${lists%/lists}"
    if [[ "$APT_TEST_MODE" == setup ]]; then
        [[ "$sources" == "$scratch/sources" ]] || reject "missing setup source scope"
        [[ ! -e "$sources/ros2-snapshots.list" && ! -L "$sources/ros2-snapshots.list" ]] || reject "snapshot visible to setup"
        for part in security.list ubuntu.sources; do
            cmp -s "$APT_TEST_PARTS/$part" "$sources/$part" || reject "missing Ubuntu source: $part"
        done
    else
        [[ -z "$sources" ]] || reject "demo sources are filtered"
    fi
else
    reject "unexpected lists directory: $lists"
fi

case "${1:-}" in
    update)
        [[ "$#" == 1 && ! -e "$lists/index" ]] || reject "update did not start with fresh lists"
        printf '%s\n' "$scratch" > "$APT_TEST_SCRATCH"
        : > "$lists/index"
        if [[ "$is_fallback" -eq 1 ]]; then
            printf '%s\n' fallback-update >> "$APT_TEST_TRACE"
            if [[ "$APT_TEST_FAULT" == fallback_update ]]; then echo 'E: test fallback update failed' >&2; exit 101; fi
        else
            printf '%s\n' update >> "$APT_TEST_TRACE"
            if [[ "$APT_TEST_FAULT" == update || "$APT_TEST_FAULT" == fallback_* ]]; then
                echo 'E: test update failed' >&2
                exit 100
            fi
        fi
        ;;
    --print-uris)
        [[ "$#" == 3 && "$2" == download && -f "$lists/index" ]] || reject "$@"
        if [[ "$is_fallback" -eq 1 ]]; then
            printf 'fallback-uri %s\n' "$3" >> "$APT_TEST_TRACE"
            origin="http://packages.ros.org/ros2/ubuntu"
            if [[ "$3" == *-py ]]; then
                if [[ "$APT_TEST_FAULT" == fallback_lookup ]]; then echo 'E: test fallback URI lookup failed' >&2; exit 44; fi
                if [[ "$APT_TEST_FAULT" == fallback_origin ]]; then origin=http://example.invalid; fi
            fi
        else
            printf 'uri %s\n' "$3" >> "$APT_TEST_TRACE"
            origin="http://snapshots.ros.org/$ROS_DISTRO/final/ubuntu"
            if [[ "$3" == *-py ]]; then
                if [[ "$APT_TEST_FAULT" == lookup ]]; then echo 'E: test URI lookup failed' >&2; exit 43; fi
                if [[ "$APT_TEST_FAULT" == origin ]]; then origin=http://example.invalid; fi
            fi
        fi
        printf "'%s/pool/main/%s.deb' %s.deb 1\n" "$origin" "$3" "$3"
        ;;
    install)
        [[ -f "$lists/index" ]] || reject "install before a fresh update"
        if [[ "$is_fallback" -eq 1 ]]; then
            printf 'fallback-%s\n' "$*" >> "$APT_TEST_TRACE"
            if [[ "$APT_TEST_FAULT" == fallback_install ]]; then echo 'E: test fallback install failed' >&2; exit 45; fi
        else
            printf '%s\n' "$*" >> "$APT_TEST_TRACE"
            if [[ "$APT_TEST_FAULT" == install ]]; then echo 'E: test install failed' >&2; exit 42; fi
        fi
        ;;
    *) reject "$@" ;;
esac
