#!/usr/bin/env bash

stage_setup_source_parts() {
    local part
    for part in "$1"/*; do
        [[ -f "$part" && "${part##*/}" != ros2-snapshots.list ]] || continue
        ln -s "$part" "$2/" || return
    done
}

distro_apt_install() (
    set -euo pipefail
    local etc="${1:?expected configuration directory}" mode="${2:?expected setup or demos}"
    local distro="${ROS_DISTRO:?ROS_DISTRO is unset}"
    shift 2
    case "$mode" in
        setup) : ;;
        demos) set -- "ros-$distro-demo-nodes-cpp" "ros-$distro-demo-nodes-py" ;;
        *) echo "Unknown distro APT operation: $mode" >&2; exit 1 ;;
    esac
    export DEBIAN_FRONTEND=noninteractive
    case "$distro" in
        foxy|galactic) : ;;
        *)
            [[ "$mode" == setup ]] || exit 1
            apt-get update
            apt-get install -y --no-install-recommends "$@"
            exit
            ;;
    esac

    # shellcheck source=/dev/null
    source "$etc/os-release"
    local parts="$etc/apt/sources.list.d" snapshot expected
    local snapshot_url="http://snapshots.ros.org/$distro/final/ubuntu"
    snapshot="$parts/ros2-snapshots.list"
    expected="deb [ signed-by=/usr/share/keyrings/ros2-snapshots-archive-keyring.gpg ] $snapshot_url focal main"
    if [[ "$ID" != ubuntu || "${VERSION_CODENAME:-}" != focal || ! -f "$snapshot" || "$(< "$snapshot")" != "$expected" ]]; then
        echo "Expected the stock signed Ubuntu Focal snapshot source for $distro in $snapshot" >&2
        exit 1
    fi

    scratch="$(mktemp -d)"
    trap 'rm -rf -- "$scratch"' EXIT
    chmod 0755 "$scratch"
    mkdir "$scratch/lists"
    local -a apt_options=(-o "Dir::State::Lists=$scratch/lists" -o APT::Update::Error-Mode=any)
    if [[ "$mode" == setup ]]; then
        mkdir "$scratch/sources"
        stage_setup_source_parts "$parts" "$scratch/sources"
        apt_options+=(-o "Dir::Etc::SourceParts=$scratch/sources")
    fi
    apt-get "${apt_options[@]}" update
    if [[ "$mode" == demos ]]; then
        local package uri
        for package; do
            uri="$(apt-get "${apt_options[@]}" --print-uris download "$package")"
            if [[ "$uri" != "'$snapshot_url/pool/"* ]]; then
                echo "Expected $package from the signed $distro snapshot, got: $uri" >&2
                exit 1
            fi
        done
    fi
    apt-get "${apt_options[@]}" install -y --no-install-recommends "$@"
)

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    distro_apt_install /etc "$@"
fi
