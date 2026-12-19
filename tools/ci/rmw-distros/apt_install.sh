#!/usr/bin/env bash

stage_setup_source_parts() {
    local part
    for part in "$1"/*; do
        [[ -f "$part" && "${part##*/}" != ros2-snapshots.list ]] || continue
        ln -s "$part" "$2/" || return
    done
}

verify_ros_key_fingerprint() {
    local gnupg_home="$1" key_file="$2" expected_fpr="$3"
    local gpg_out pub_count=0 expect_pub_fpr=0 matched=0
    local -a fields

    if ! gpg_out="$(GNUPGHOME="$gnupg_home" gpg --batch --show-keys --with-colons "$key_file")"; then
        echo "Failed to inspect downloaded ROS archive key with gpg" >&2
        return 1
    fi

    while IFS=: read -ra fields; do
        case "${fields[0]:-}" in
            pub)
                if [[ "$expect_pub_fpr" -eq 1 ]]; then
                    echo "Missing fingerprint for primary key in downloaded ROS archive key" >&2
                    return 1
                fi
                pub_count=$((pub_count + 1))
                if [[ "$pub_count" -gt 1 ]]; then
                    echo "Expected exactly one primary key in downloaded ROS archive key ($expected_fpr), found multiple" >&2
                    return 1
                fi
                expect_pub_fpr=1
                ;;
            fpr)
                if [[ "$expect_pub_fpr" -eq 1 ]]; then
                    expect_pub_fpr=0
                    if [[ "${fields[9]:-}" != "$expected_fpr" ]]; then
                        echo "Unexpected ROS archive key fingerprint: got ${fields[9]:-}, expected $expected_fpr" >&2
                        return 1
                    fi
                    matched=$((matched + 1))
                fi
                ;;
            sec)
                echo "Unexpected secret key in downloaded ROS archive key" >&2
                return 1
                ;;
            sub|ssb)
                if [[ "$expect_pub_fpr" -eq 1 ]]; then
                    echo "Missing fingerprint for primary key in downloaded ROS archive key" >&2
                    return 1
                fi
                ;;
        esac
    done <<< "$gpg_out"

    if [[ "$expect_pub_fpr" -eq 1 ]]; then
        echo "Missing fingerprint for primary key in downloaded ROS archive key" >&2
        return 1
    fi
    if [[ "$pub_count" -ne 1 || "$matched" -ne 1 ]]; then
        echo "No primary key found in downloaded ROS archive key (expected $expected_fpr)" >&2
        return 1
    fi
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

    local active_repo_url="$snapshot_url"
    if [[ "$mode" == demos ]]; then
        if ! apt-get "${apt_options[@]}" update; then
            local ros_key_url="https://raw.githubusercontent.com/ros/rosdistro/master/ros.key"
            local expected_fpr="C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654"
            local fallback_url="http://packages.ros.org/ros2/ubuntu"
            local keyring="$scratch/ros-archive-keyring.gpg"
            echo "Stock $distro snapshot update failed ($snapshot_url); falling back to signed Open Robotics packages repository ($fallback_url)" >&2
            curl -fsSL --retry 3 --connect-timeout 15 --max-time 60 -o "$scratch/ros.key" "$ros_key_url"
            mkdir "$scratch/gnupg"
            chmod 0700 "$scratch/gnupg"
            verify_ros_key_fingerprint "$scratch/gnupg" "$scratch/ros.key" "$expected_fpr"
            GNUPGHOME="$scratch/gnupg" gpg --batch --dearmor -o "$keyring" "$scratch/ros.key"
            chmod 0644 "$keyring"
            mkdir "$scratch/fallback-lists" "$scratch/fallback-sources"
            stage_setup_source_parts "$parts" "$scratch/fallback-sources"
            rm -f "$scratch/fallback-sources/ros2-packages.list"
            printf 'deb [ signed-by=%s ] %s focal main\n' "$keyring" "$fallback_url" \
                > "$scratch/fallback-sources/ros2-packages.list"
            apt_options=(
                -o "Dir::State::Lists=$scratch/fallback-lists"
                -o "Dir::Etc::SourceParts=$scratch/fallback-sources"
                -o APT::Update::Error-Mode=any
            )
            active_repo_url="$fallback_url"
            apt-get "${apt_options[@]}" update
        fi
    else
        apt-get "${apt_options[@]}" update
    fi

    if [[ "$mode" == demos ]]; then
        local package uri
        for package; do
            uri="$(apt-get "${apt_options[@]}" --print-uris download "$package")"
            if [[ "$uri" != "'$active_repo_url/pool/"* ]]; then
                echo "Expected $package from $active_repo_url, got: $uri" >&2
                exit 1
            fi
        done
    fi
    apt-get "${apt_options[@]}" install -y --no-install-recommends "$@"
)

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    distro_apt_install /etc "$@"
fi
