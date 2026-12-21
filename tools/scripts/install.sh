#!/bin/sh
#
# Install the prebuilt Cerulion command-line tools for a supported host.
#
# If activation fails, the installer restores the binaries it replaced. If a
# restore itself fails, the transaction directory is retained and named in the
# error so the backups remain available for manual recovery.
#
# Usage:
#   curl -fsSL https://raw.githubusercontent.com/cerulion-inc/cerulion/main/tools/scripts/install.sh | sh && . "$HOME/.cerulion/env"
#   curl -fsSL https://raw.githubusercontent.com/cerulion-inc/cerulion/main/tools/scripts/install.sh | sh -s -- --uninstall
#
set -eu

REPOSITORY="cerulion-inc/cerulion"
DEFAULT_BASE_URL="https://github.com/${REPOSITORY}/releases/download"
# The release channel. GitHub never marks a prerelease "latest", so this
# redirect always resolves to the newest stable release, and that release
# carries a one line `stable.txt` asset naming its own tag. `--base-url`
# overrides this root as well, so a fixture directory holding a `stable.txt`
# beside the archives resolves its own version offline.
DEFAULT_STABLE_BASE_URL="https://github.com/${REPOSITORY}/releases/latest/download"

die() {
    printf 'error: %s\n' "$*" >&2
    exit 1
}

usage() {
    cat <<'EOF'
Usage: install.sh [--version vX.Y.Z[-PRERELEASE]] [--dir DIRECTORY] [--base-url URL]
                  [--no-modify-path]
       install.sh --uninstall [--dir DIRECTORY]
       install.sh --self-test

Install the Cerulion CLI and its sibling daemons from a release archive.

Options:
  --version TAG     Install this release (otherwise use the latest stable release)
  --dir DIRECTORY  Install into DIRECTORY instead of $CERULION_INSTALL_DIR or ~/.cerulion/bin
  --base-url URL    Override the release download root (for local/offline testing)
  --no-modify-path  Leave the shell profile files and ~/.local/bin alone and print the PATH to set
  --uninstall       Remove what this script installed: the programs, the harness tree,
                    their links, the env files and the marked profile lines (sign-in
                    and settings stay)
  --self-test       Exercise platform and version parsing without network access

Setting CERULION_NO_MODIFY_PATH to any value has the same effect as
--no-modify-path.
EOF
}

platform_target() {
    platform_os=$1
    platform_arch=$2
    case "${platform_os}:${platform_arch}" in
        Linux:x86_64|Linux:amd64)
            printf '%s\n' "x86_64-unknown-linux-gnu"
            ;;
        Linux:aarch64|Linux:arm64)
            printf '%s\n' "aarch64-unknown-linux-gnu"
            ;;
        Darwin:x86_64|Darwin:amd64)
            printf '%s\n' "x86_64-apple-darwin"
            ;;
        Darwin:arm64|Darwin:aarch64)
            printf '%s\n' "aarch64-apple-darwin"
            ;;
        *)
            return 1
            ;;
    esac
}

is_wsl2() {
    wsl_kernel_os="${CERULION_WSL_KERNEL_OS:-$(uname -s)}"
    [ "$wsl_kernel_os" = Linux ] || return 1
    if [ -r "${CERULION_WSL_OSRELEASE_PATH:-/proc/sys/kernel/osrelease}" ] &&
        grep -qi 'microsoft' "${CERULION_WSL_OSRELEASE_PATH:-/proc/sys/kernel/osrelease}"; then
        return 0
    fi
    [ -r "${CERULION_WSL_PROC_VERSION_PATH:-/proc/version}" ] &&
        grep -qiE 'microsoft|wsl' "${CERULION_WSL_PROC_VERSION_PATH:-/proc/version}"
}

# Rust compiles through the system linker, so a host with no `cc` installs
# cleanly and then fails at the first `cerulion node build` with a linker
# error that names no remedy. rustup detects the same condition and says so
# in passing; this names the one command that fixes it. Nothing here installs
# anything: it reports, and the user decides.
c_toolchain_command() {
    printf '%s\n' "${CERULION_C_COMPILER:-cc}"
}

toolchain_kernel_os() {
    printf '%s\n' "${CERULION_TOOLCHAIN_KERNEL_OS:-$(uname -s)}"
}

xcode_select_command() {
    printf '%s\n' "${CERULION_XCODE_SELECT:-xcode-select}"
}

# macOS answers `command -v cc` on a machine that cannot compile anything:
# /usr/bin/cc is one of the shims the operating system ships, which asks xcrun
# for a real compiler and fails when the command line tools are absent. What is
# there or not is the developer directory, so that is what Darwin is asked.
have_c_toolchain() {
    if [ "$(toolchain_kernel_os)" = Darwin ]; then
        "$(xcode_select_command)" -p >/dev/null 2>&1
        return
    fi
    command -v "$(c_toolchain_command)" >/dev/null 2>&1
}

# Prints the exact command for hosts whose package manager is known, and
# nothing at all otherwise, so the caller can fall back to a general sentence
# rather than print a guess.
c_toolchain_remedy() {
    toolchain_os=$(toolchain_kernel_os)
    if [ "$toolchain_os" = Darwin ]; then
        printf '%s\n' 'xcode-select --install'
        return 0
    fi
    toolchain_os_release="${CERULION_OS_RELEASE_PATH:-/etc/os-release}"
    if [ -r "$toolchain_os_release" ] &&
        grep -Eq '^(ID|ID_LIKE)=.*(debian|ubuntu)' "$toolchain_os_release"; then
        printf '%s\n' 'sudo apt-get install -y build-essential git'
        return 0
    fi
    return 1
}

report_c_toolchain() {
    if have_c_toolchain; then
        return 0
    fi
    if [ "$(toolchain_kernel_os)" = Darwin ]; then
        printf '%s\n' \
            'NOTE: no C linker: the Xcode command line tools are not installed, so building nodes will fail.' >&2
    else
        printf 'NOTE: no C linker (%s) is on PATH, so building nodes will fail.\n' \
            "$(c_toolchain_command)" >&2
    fi
    if toolchain_remedy=$(c_toolchain_remedy); then
        printf 'NOTE: install one first: %s\n' "$toolchain_remedy" >&2
    else
        printf '%s\n' \
            'NOTE: install your system C compiler and linker before building nodes.' >&2
    fi
}

valid_version() {
    case $1 in
        *"
"*) return 1 ;;
    esac
    printf '%s' "$1" |
        grep -Eq '^v[0-9]+\.[0-9]+\.[0-9]+(-[0-9A-Za-z-]+(\.[0-9A-Za-z-]+)*)?$'
}

stable_channel_cleanup() {
    rm -f "${stable_body_path:-}" || :
    rm -f "${stable_status_path:-}" || :
}

stable_channel_abort() {
    if [ -n "${foreground_child_pid:-}" ]; then
        terminate_process_tree "$foreground_child_pid"
        wait "$foreground_child_pid" 2>/dev/null || :
        foreground_child_pid=""
    else
        reap_foreground_children
    fi
    stable_channel_cleanup
    exit 1
}

stable_channel_release() {
    stable_channel_cleanup
    stable_body_path=
    stable_status_path=
    trap - EXIT INT TERM HUP
}

resolve_stable_release() {
    stable_base_url=${1%/}
    stable_url=$stable_base_url/stable.txt
    stable_hint="base URL $stable_base_url; a --base-url without stable.txt requires explicit --version"
    stable_body_path=$(mktemp "${TMPDIR:-/tmp}/cerulion-stable.XXXXXX") ||
        die "could not create a temporary release channel file"
    stable_status_path="${stable_body_path}.status"
    trap stable_channel_cleanup EXIT
    trap stable_channel_abort INT TERM HUP
    stable_status=
    if ! run_foreground curl -sSL --retry 3 --retry-delay 1 \
        -o "$stable_body_path" -w '%{http_code}' "$stable_url" \
        > "$stable_status_path"; then
        stable_channel_release
        printf '%s\n' \
            "error: could not reach the Cerulion release channel to resolve the latest stable release ($stable_hint); specify --version vX.Y.Z[-PRERELEASE]" >&2
        return 1
    fi
    stable_status=$(cat "$stable_status_path")
    case "$stable_status" in
        # curl reports 000 when the transfer carried no HTTP response to
        # report. Every failed fetch already returned through the branch
        # above, so reaching here with 000 means a non-HTTP scheme delivered
        # the body: a `--base-url file://...` fixture directory. Over https a
        # successful fetch always carries a code, so this cannot loosen the
        # release channel itself, and the size, line and tag checks below
        # still apply to whatever the fixture served.
        200 | 000) ;;
        404)
            stable_channel_release
            printf '%s\n' \
                "error: the Cerulion release channel has no stable release published yet ($stable_hint); specify --version vX.Y.Z[-PRERELEASE]" >&2
            return 1
            ;;
        403)
            stable_channel_release
            printf '%s\n' \
                "error: the Cerulion release channel has no stable release published yet, or rejected/rate-limited this request (HTTP 403; $stable_hint); retry later or specify --version vX.Y.Z[-PRERELEASE]" >&2
            return 1
            ;;
        429)
            stable_channel_release
            printf 'error: the Cerulion release channel rate limit was reached (HTTP %s; %s); retry later or specify --version vX.Y.Z[-PRERELEASE]\n' \
                "$stable_status" "$stable_hint" >&2
            return 1
            ;;
        *)
            stable_channel_release
            printf 'error: the Cerulion release channel returned HTTP %s while resolving the latest stable release (%s); specify --version vX.Y.Z[-PRERELEASE]\n' \
                "$stable_status" "$stable_hint" >&2
            return 1
            ;;
    esac
    stable_bytes=$(wc -c < "$stable_body_path" | tr -d ' ')
    if [ "$stable_bytes" -gt 64 ]; then
        stable_channel_release
        printf '%s\n' \
            "error: the Cerulion release channel returned an oversized stable release body ($stable_hint); specify --version vX.Y.Z[-PRERELEASE]" >&2
        return 1
    fi
    stable_lines=$(awk 'END { print NR }' "$stable_body_path")
    if [ "$stable_lines" -ne 1 ]; then
        stable_channel_release
        printf '%s\n' \
            "error: the Cerulion release channel returned a malformed stable release tag ($stable_hint); specify --version vX.Y.Z[-PRERELEASE]" >&2
        return 1
    fi
    stable_tag=$(sed -n '1p' "$stable_body_path")
    stable_channel_release
    if ! valid_version "$stable_tag" || printf '%s' "$stable_tag" | grep -q -- '-'; then
        printf '%s\n' \
            "error: the Cerulion release channel returned no valid stable release tag ($stable_hint); specify --version vX.Y.Z[-PRERELEASE]" >&2
        return 1
    fi
    if [ "${stable_channel_quiet:-0}" -eq 0 ]; then
        printf '%s\n' "$stable_tag"
    fi
}

release_lock() {
    release_failed=0
    if [ "${lock_released:-0}" -eq 1 ] &&
        [ -n "${lock_path:-}" ] &&
        [ ! -e "$lock_path" ]; then
        return 0
    fi
    if [ -n "${lock_temp_path:-}" ]; then
        if ! rm -f "$lock_temp_path"; then
            printf 'error: could not remove temporary installer lock: %s\n' \
                "$lock_temp_path" >&2
            release_failed=1
        fi
    fi
    [ -n "${lock_path:-}" ] || return "$release_failed"
    if [ -n "${lock_claim_identity:-}" ] &&
        ! lock_claim_is_current; then
        printf 'error: installer lock changed before release: %s\n' "$lock_path" >&2
        return 1
    fi
    if [ -f "$lock_path" ]; then
        owner=$(cat "$lock_path" 2>/dev/null || true)
        if [ "$owner" = "$$" ] && ! rm -f "$lock_path"; then
            printf 'error: could not release installer lock: %s\n' "$lock_path" >&2
            release_failed=1
        elif [ "$owner" = "$$" ]; then
            lock_released=1
        fi
    fi
    return "$release_failed"
}

cleanup_staging() {
    cleanup_failed=0
    rm -rf "$1" || cleanup_failed=1
    rm -rf "$2" || cleanup_failed=1
    if [ "$cleanup_failed" -ne 0 ]; then
        printf 'error: could not remove installation staging files\n' >&2
    fi
    if ! release_lock; then
        cleanup_failed=1
    fi
    return "$cleanup_failed"
}

raced_activation_directory_cleanup() {
    raced_binary=$1
    raced_destination="$install_dir/$raced_binary"
    [ -d "$raced_destination" ] || return 1
    raced_nested="$raced_destination/$raced_binary"
    if [ -f "$raced_nested" ]; then
        raced_nested_digest=$(sha256_digest "$raced_nested" 2>/dev/null) ||
            return 1
        raced_archive_digest=$(sha256_digest "$archive_dir/$raced_binary" 2>/dev/null) ||
            return 1
        [ -n "$raced_nested_digest" ] || return 1
        [ -n "$raced_archive_digest" ] || return 1
        [ "$raced_nested_digest" = "$raced_archive_digest" ] || return 1
        rm -f "$raced_nested" || return 1
    fi
    if command -v rmdir >/dev/null 2>&1; then
        rmdir "$raced_destination"
    else
        rm -d "$raced_destination"
    fi
}

sha256_digest() {
    sha256_path=$1
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum "$sha256_path" | awk '{ print $1 }'
    elif command -v shasum >/dev/null 2>&1; then
        shasum -a 256 "$sha256_path" | awk '{ print $1 }'
    else
        return 1
    fi
}

file_identity() {
    file_identity_path=$1
    for file_identity_stat in \
        "$(command -v stat 2>/dev/null || :)" \
        /usr/bin/stat /bin/stat; do
        [ -x "$file_identity_stat" ] || continue
        if "$file_identity_stat" -c '%d:%i' "$file_identity_path" 2>/dev/null; then
            return 0
        fi
        if "$file_identity_stat" -f '%d:%i' "$file_identity_path" 2>/dev/null; then
            return 0
        fi
    done
    return 1
}

lock_claim_matches() {
    lock_source_path=$1
    lock_destination_path=$2
    [ -f "$lock_destination_path" ] || return 1
    [ "$(cat "$lock_destination_path" 2>/dev/null || :)" = "$$" ] || return 1
    lock_source_identity=$(file_identity "$lock_source_path") || return 1
    lock_destination_identity=$(file_identity "$lock_destination_path") || return 1
    [ "$lock_source_identity" = "$lock_destination_identity" ]
}

lock_claim_is_current() {
    [ -n "${lock_claim_identity:-}" ] || return 1
    lock_current_identity=$(file_identity "$lock_path") || return 1
    [ "$lock_current_identity" = "$lock_claim_identity" ] || return 1
    [ "$(cat "$lock_path" 2>/dev/null || :)" = "$$" ]
}

run_foreground() {
    "$@" &
    run_foreground_pid=$!
    if [ "${CERULION_SELF_TEST_SKIP_CHILD_PID:-0}" -eq 0 ]; then
        foreground_child_pid=$run_foreground_pid
    fi
    while kill -0 "$run_foreground_pid" 2>/dev/null; do
        sleep 0.1
    done
    if wait "$run_foreground_pid"; then
        foreground_status=0
    else
        foreground_status=$?
    fi
    foreground_child_pid=""
    return "$foreground_status"
}

terminate_process_tree() {
    process_tree_root=$1
    process_tree_descendants=$(
        # Every generation, captured before anything is signalled and listed
        # deepest first: the archive's Rust setup runs its own helpers, so the
        # tree under one foreground child is several levels deep, and killing a
        # parent first reparents its descendants where a later scan misses them.
        ps -eo pid=,ppid= 2>/dev/null |
            awk -v root="$process_tree_root" '
                { parent[$1] = $2 }
                END {
                    depth[root] = 0
                    found = 1
                    max_depth = 0
                    while (found) {
                        found = 0
                        for (pid in parent) {
                            if (!(pid in depth) && (parent[pid] in depth)) {
                                depth[pid] = depth[parent[pid]] + 1
                                if (depth[pid] > max_depth) max_depth = depth[pid]
                                found = 1
                            }
                        }
                    }
                    for (level = max_depth; level > 0; level--) {
                        for (pid in depth) {
                            if (depth[pid] == level) print pid
                        }
                    }
                }
            '
    )
    for process_tree_pid in $process_tree_descendants; do
        kill -TERM "$process_tree_pid" 2>/dev/null || :
    done
    kill -TERM "$process_tree_root" 2>/dev/null || :
}

reap_foreground_children() {
    reap_attempt=0
    while [ "$reap_attempt" -lt 10 ]; do
        reap_attempt=$((reap_attempt + 1))
        reap_child_pids=$(
            ps -eo pid=,ppid= 2>/dev/null |
                awk -v parent="$$" '$2 == parent { print $1 }'
        )
        [ -n "$reap_child_pids" ] || return 0
        for reap_child_pid in $reap_child_pids; do
            terminate_process_tree "$reap_child_pid"
            wait "$reap_child_pid" 2>/dev/null || :
        done
        sleep 0.1
    done
}

has_descendant() {
    descendant_root=$1
    ps -eo pid=,ppid=,stat= 2>/dev/null |
        awk -v root="$descendant_root" '
            {
                if ($3 !~ /^Z/) {
                    parent[$1] = $2
                }
            }
            END {
                found = 1
                seen[root] = 1
                while (found) {
                    found = 0
                    for (pid in parent) {
                        if (!(pid in seen) && (parent[pid] in seen)) {
                            seen[pid] = 1
                            found = 1
                        }
                    }
                }
                for (pid in seen) {
                    if (pid != root) {
                        print pid
                        exit
                    }
                }
            }
        ' |
        grep -q .
}

is_running_pid() {
    process_state=$(ps -p "$1" -o stat= 2>/dev/null || :)
    [ -n "$process_state" ] && [ "${process_state#Z}" = "$process_state" ]
}

# A child process cannot change the PATH of the shell that started it. What an
# installer can do is write the setup once and have every new shell read it:
# an `env` file that prepends the program directories, a fish twin of it, and
# one marked line in each profile the user's shell reads that sources the file.
PROFILE_MARKER='# added by the Cerulion installer'
ENV_FILE_HEADER='# Written by the Cerulion installer; the next install rewrites it.'

sh_quote() {
    printf "'%s'" "$(printf '%s' "$1" | sed "s/'/'\\\\''/g")"
}

fish_quote() {
    printf "'%s'" "$(printf '%s' "$1" | sed -e 's/\\/\\\\/g' -e "s/'/\\\\'/g")"
}

# shellcheck disable=SC2016
sh_path_stanza() {
    stanza_path=$(sh_quote "$1")
    printf 'case ":${PATH}:" in\n'
    printf '    *:%s:*) ;;\n' "$stanza_path"
    printf '    *) PATH=%s:"${PATH}" ;;\n' "$stanza_path"
    printf 'esac\n'
}

# shellcheck disable=SC2016
fish_path_stanza() {
    stanza_path=$(fish_quote "$1")
    printf 'if not contains %s $PATH\n' "$stanza_path"
    printf '    set -gx PATH %s $PATH\n' "$stanza_path"
    printf 'end\n'
}

# Written through a temporary file so a reader never sees a half-written env.
write_env_file() {
    env_path=$1
    env_bin=$2
    env_cargo=$3
    env_dir=${env_path%/*}
    mkdir -p "$env_dir" || return 1
    env_temp="$env_dir/.cerulion-env.$$"
    rm -f "$env_temp" || return 1
    {
        printf '%s\n' '#!/bin/sh'
        printf '%s\n' '# Put the Cerulion programs on the PATH of this shell.'
        printf '%s\n' "$ENV_FILE_HEADER"
        sh_path_stanza "$env_bin"
        if [ -n "$env_cargo" ]; then
            sh_path_stanza "$env_cargo"
        fi
        printf '%s\n' 'export PATH'
    } > "$env_temp" || {
        rm -f "$env_temp"
        return 1
    }
    mv -f "$env_temp" "$env_path" || {
        rm -f "$env_temp"
        return 1
    }
}

write_env_fish_file() {
    fish_env_path=$1
    fish_env_bin=$2
    fish_env_cargo=$3
    fish_env_dir=${fish_env_path%/*}
    mkdir -p "$fish_env_dir" || return 1
    fish_env_temp="$fish_env_dir/.cerulion-env-fish.$$"
    rm -f "$fish_env_temp" || return 1
    {
        printf '%s\n' '# Put the Cerulion programs on the PATH of this shell.'
        printf '%s\n' "$ENV_FILE_HEADER"
        fish_path_stanza "$fish_env_bin"
        if [ -n "$fish_env_cargo" ]; then
            fish_path_stanza "$fish_env_cargo"
        fi
    } > "$fish_env_temp" || {
        rm -f "$fish_env_temp"
        return 1
    }
    mv -f "$fish_env_temp" "$fish_env_path" || {
        rm -f "$fish_env_temp"
        return 1
    }
}

profile_source_line() {
    printf '. %s %s\n' "$(sh_quote "$1")" "$PROFILE_MARKER"
}

fish_source_line() {
    printf 'source %s %s\n' "$(fish_quote "$1")" "$PROFILE_MARKER"
}

# A profile that is a symlink pointing out of the home directory belongs to
# something else, a dotfile repository or another account, and is left alone.
# One link is resolved and the directory it lands in is canonicalized, so a
# chain of linked directories is covered too.
profile_path_is_safe() {
    safe_path=$1
    [ -L "$safe_path" ] || return 0
    [ -n "${HOME:-}" ] || return 1
    safe_home=$(CDPATH='' cd -- "$HOME" 2>/dev/null && pwd) || return 1
    safe_target=$(readlink "$safe_path" 2>/dev/null) || return 1
    case "$safe_target" in
        /*) ;;
        *) safe_target="${safe_path%/*}/$safe_target" ;;
    esac
    safe_target_dir=$(CDPATH='' cd -- "${safe_target%/*}" 2>/dev/null && pwd) || return 1
    case "$safe_target_dir" in
        "$safe_home") return 0 ;;
        "$safe_home"/*) return 0 ;;
        *) return 1 ;;
    esac
}

# 0 the line was added, 1 the edit failed, 2 nothing to do, 3 already present.
add_profile_line() {
    profile_path=$1
    profile_line=$2
    profile_create=$3
    if [ ! -e "$profile_path" ] && [ ! -L "$profile_path" ] &&
        [ "$profile_create" -ne 1 ]; then
        return 2
    fi
    if ! profile_path_is_safe "$profile_path"; then
        printf 'warning: leaving %s alone: it is a symlink out of your home directory\n' \
            "$profile_path" >&2
        return 2
    fi
    if [ -f "$profile_path" ] && grep -Fq "$PROFILE_MARKER" "$profile_path" 2>/dev/null; then
        return 3
    fi
    profile_dir=${profile_path%/*}
    mkdir -p "$profile_dir" || return 1
    # A last line without its newline would otherwise absorb the added one.
    if [ -s "$profile_path" ] &&
        [ -n "$(tail -c 1 "$profile_path" 2>/dev/null | tr -d '\n')" ]; then
        printf '\n' >> "$profile_path" || return 1
    fi
    printf '%s\n' "$profile_line" >> "$profile_path" || return 1
    return 0
}

apply_profile() {
    apply_status=0
    add_profile_line "$1" "$2" "$3" || apply_status=$?
    case "$apply_status" in
        0)
            printf 'PATH line added to %s\n' "$1"
            ;;
        3)
            printf 'PATH line already in %s\n' "$1"
            ;;
        2) ;;
        *)
            printf 'warning: could not add the PATH line to %s\n' "$1" >&2
            ;;
    esac
}

# Returns nonzero only when the env file itself could not be written, which is
# the one failure that leaves the user with nothing to source.
setup_path_for_shells() {
    setup_bin=$1
    setup_cargo=$2
    setup_home=${CERULION_HOME:-$HOME/.cerulion}
    setup_env="$setup_home/env"
    setup_env_fish="$setup_home/env.fish"
    if ! write_env_file "$setup_env" "$setup_bin" "$setup_cargo"; then
        printf 'warning: could not write %s\n' "$setup_env" >&2
        return 1
    fi
    printf 'PATH setup written to %s\n' "$setup_env"
    if write_env_fish_file "$setup_env_fish" "$setup_bin" "$setup_cargo"; then
        printf 'PATH setup written to %s\n' "$setup_env_fish"
    else
        printf 'warning: could not write %s\n' "$setup_env_fish" >&2
    fi
    setup_line=$(profile_source_line "$setup_env")
    apply_profile "$HOME/.profile" "$setup_line" 1
    apply_profile "$HOME/.bash_profile" "$setup_line" 0
    apply_profile "$HOME/.bash_login" "$setup_line" 0
    apply_profile "$HOME/.bashrc" "$setup_line" 0
    if [ -n "${ZDOTDIR:-}" ] || command -v zsh >/dev/null 2>&1; then
        apply_profile "${ZDOTDIR:-$HOME}/.zshenv" "$setup_line" 1
    fi
    setup_fish_dir="${XDG_CONFIG_HOME:-$HOME/.config}/fish"
    if command -v fish >/dev/null 2>&1 || [ -d "$setup_fish_dir" ]; then
        apply_profile "$setup_fish_dir/conf.d/cerulion.fish" \
            "$(fish_source_line "$setup_env_fish")" 1
    fi
    return 0
}

# The programs that get a link in a bin directory the shell already searches.
# The libraries stay beside the real binaries, where the CLI looks for them.
# A program missing from the install directory gets no link, and this
# installer's own link to it is removed: archives from earlier releases
# predate cerulion-remoted or cerulion-rcpd.
LINKED_PROGRAMS='cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd'
# The links link_programs removed, one per line; a rolled back install puts
# each one back (cleanup_install).
removed_own_links=

# The directory a shell searches for programs without any setup: ~/.local/bin
# is on the default PATH of Debian and Ubuntu logins (through ~/.profile, once
# the directory exists) and of Fedora, and is where Claude Code, Codex, uv and
# pipx put their commands.
home_bin_dir() {
    printf '%s\n' "$HOME/.local/bin"
}

# /usr/local/bin is on every default PATH. link_into_path_dirs decides when it
# is used (on PATH, writable without sudo, reachable, unshadowed, and safe from
# other accounts); the variable is a test seam so no self-test arm links into
# the real directory.
system_bin_dir() {
    printf '%s\n' "${CERULION_SYSTEM_BIN_DIR:-/usr/local/bin}"
}

dir_on_path() {
    on_path_dir=${1%/}
    case ":${PATH:-}:" in
        *":$on_path_dir:"* | *":$on_path_dir/:"*) return 0 ;;
    esac
    return 1
}

# 0 when the link at $1 resolves to the program at $2: the text this installer
# writes, or another spelling of the same file.
link_is_ours() {
    [ -L "$1" ] || return 1
    [ "$(readlink "$1" 2>/dev/null || :)" = "$2" ] && return 0
    # shellcheck disable=SC3013  # -ef is in POSIX.1-2024 and in dash, bash, ash and ksh
    [ -e "$2" ] && [ "$1" -ef "$2" ]
}

# 0 when $1 is a symlink whose stored target text is $2 (no inode -ef check,
# so an administrator-managed indirect selector link is never matched).
link_target_is_ours() {
    [ -L "$1" ] || return 1
    [ "$(readlink "$1" 2>/dev/null || :)" = "$2" ]
}

# 0 when symlink $1's stored target names program $2 in install dir $3, its
# absolute spelling $4, or its physical spelling $5.
system_link_points_to_install() {
    link_target_is_ours "$1" "$4/$2" ||
        link_target_is_ours "$1" "$3/$2" ||
        { [ -n "$5" ] && link_target_is_ours "$1" "$5/$2"; }
}

# Links each program into $1, pointing at the install directory $2. A name
# that is already taken by anything other than this install's link is left
# alone and reported. Returns 0 when every program is linked.
link_programs() {
    link_dir=$1
    link_source=$2
    if [ ! -d "$link_dir" ]; then
        if ! mkdir -p "$link_dir" 2>/dev/null; then
            printf 'warning: could not create %s\n' "$link_dir" >&2
            return 1
        fi
    fi
    link_failed=0
    link_added=0
    for link_program in $LINKED_PROGRAMS; do
        link_path="$link_dir/$link_program"
        link_target="$link_source/$link_program"
        if [ ! -e "$link_target" ]; then
            if link_is_ours "$link_path" "$link_target"; then
                # Recorded before the removal, so a signal handled right
                # after it still finds the link in the list.
                removed_own_links="${removed_own_links}${link_path}
"
                rm -f "$link_path" ||
                    printf 'warning: could not remove %s\n' "$link_path" >&2
            fi
            continue
        fi
        if link_is_ours "$link_path" "$link_target"; then
            continue
        fi
        if [ -L "$link_path" ]; then
            printf 'warning: leaving %s alone: it links to %s, not to this install\n' \
                "$link_path" "$(readlink "$link_path" 2>/dev/null || :)" >&2
            link_failed=1
        elif [ -e "$link_path" ]; then
            printf 'warning: leaving %s alone: it is not a link this installer made\n' \
                "$link_path" >&2
            link_failed=1
        elif ln -s "$link_target" "$link_path" 2>/dev/null; then
            link_added=1
        else
            printf 'warning: could not link %s\n' "$link_path" >&2
            link_failed=1
        fi
    done
    if [ "$link_added" -eq 1 ]; then
        printf 'Linked the Cerulion programs into %s\n' "$link_dir"
    fi
    return "$link_failed"
}

# Normalizes an absolute path by collapsing empty segments, `.`, and `..`
# components in POSIX sh without requiring the path to exist.
normalize_abs_path() {
    norm_rest=${1#/}
    norm_out=
    while [ -n "$norm_rest" ]; do
        case "$norm_rest" in
            */*)
                norm_part=${norm_rest%%/*}
                norm_rest=${norm_rest#*/}
                ;;
            *)
                norm_part=$norm_rest
                norm_rest=
                ;;
        esac
        case "$norm_part" in
            '' | .) ;;
            ..)
                norm_out=${norm_out%/*}
                ;;
            *)
                norm_out="$norm_out/$norm_part"
                ;;
        esac
    done
    printf '%s\n' "${norm_out:-/}"
}

# Prints the physical path of $1, even when $1 or a suffix of it no longer
# exists (including when a symlink along the path is now dangling).
resolve_physical_path() {
    phys_cur=$1
    [ -n "$phys_cur" ] || return 1
    case "$phys_cur" in
        /*) ;;
        *) phys_cur="$(pwd)/$phys_cur" ;;
    esac
    while [ "$phys_cur" != / ] && [ "${phys_cur%/}" != "$phys_cur" ]; do
        phys_cur=${phys_cur%/}
    done
    phys_suffix=
    phys_hops=0
    while :; do
        if phys_resolved=$(CDPATH='' cd -P -- "$phys_cur" 2>/dev/null && pwd); then
            if [ "$phys_resolved" = / ]; then
                normalize_abs_path "${phys_suffix:-/}"
            else
                normalize_abs_path "$phys_resolved$phys_suffix"
            fi
            return 0
        fi
        if [ -L "$phys_cur" ]; then
            phys_hops=$((phys_hops + 1))
            [ "$phys_hops" -le 40 ] || return 1
            phys_target=$(readlink "$phys_cur" 2>/dev/null) || return 1
            case "$phys_target" in
                /*) phys_cur=$phys_target ;;
                *)
                    phys_parent=${phys_cur%/*}
                    [ -n "$phys_parent" ] || phys_parent=/
                    if [ "$phys_parent" = / ]; then
                        phys_cur="/$phys_target"
                    else
                        phys_cur="$phys_parent/$phys_target"
                    fi
                    ;;
            esac
            while [ "$phys_cur" != / ] && [ "${phys_cur%/}" != "$phys_cur" ]; do
                phys_cur=${phys_cur%/}
            done
            continue
        fi
        [ "$phys_cur" != / ] || return 1
        phys_base=${phys_cur##*/}
        phys_suffix="/$phys_base$phys_suffix"
        phys_cur=${phys_cur%/*}
        [ -n "$phys_cur" ] || phys_cur=/
    done
}

# 0 when every directory from $1 up to / lets other accounts through, so a
# link in a shared bin directory resolves for them too. A root install under
# /root (mode 0700) fails this.
dir_reachable_by_all() {
    # The physical path, so a 0700 directory behind a symlink is checked too.
    reach_dir=$(CDPATH='' cd -P -- "$1" 2>/dev/null && pwd) || return 1
    # The stop is a self-test seam set only by self_test (never from an
    # inherited environment variable): a self-test's scratch tree sits under a
    # 0700 temporary directory, so the arm checks from its own root down.
    reach_stop=/
    if [ -n "${self_test_reach_root:-}" ]; then
        reach_stop=$(CDPATH='' cd -P -- "$self_test_reach_root" 2>/dev/null && pwd) ||
            reach_stop=/
    fi
    while [ -n "$reach_dir" ] && [ "$reach_dir" != / ] && [ "$reach_dir" != "$reach_stop" ]; do
        # shellcheck disable=SC2012
        reach_mode=$(ls -ld "$reach_dir" 2>/dev/null | awk 'NR == 1 { print substr($1, 10, 1) }')
        case "$reach_mode" in
            x | t) ;;
            *) return 1 ;;
        esac
        reach_dir=${reach_dir%/*}
    done
    return 0
}

# 0 when no account other than root and this one can change $1 or any
# directory above it. Two chains are walked up to /: the path as written
# (made absolute), where each component is followed through a symlink and the
# symlink's own directory is the next component up, and the physical path.
# The directories above a symlink's target are on the physical chain only
# when that target is part of the resolved path.
# Each directory has to pass path_safe_from_others. On a nonzero return,
# unsafe_dir names the first directory that failed; safe_physical holds the
# physical path that was checked.
dir_safe_from_others() {
    unsafe_dir=$1
    safe_physical=$(CDPATH='' cd -P -- "$1" 2>/dev/null && pwd) || return 1
    case "$1" in
        /*) safe_written=$1 ;;
        *) safe_written="$(pwd)/$1" ;;
    esac
    safe_uid=$(id -u)
    # The same self-test seam as dir_reachable_by_all: the walk ends below the
    # self-test's scratch root, whose parents are the machine's temporary
    # directories. Both spellings of the root end it.
    safe_stop_written=
    safe_stop_physical=
    if [ -n "${self_test_reach_root:-}" ]; then
        safe_stop_written=${self_test_reach_root%/}
        safe_stop_physical=$(CDPATH='' cd -P -- "$self_test_reach_root" 2>/dev/null && pwd) ||
            safe_stop_physical=
    fi
    for safe_dir in "$safe_written" "$safe_physical"; do
        while [ "$safe_dir" != / ] && [ "${safe_dir%/}" != "$safe_dir" ]; do
            safe_dir=${safe_dir%/}
        done
        while [ -n "$safe_dir" ] && [ "$safe_dir" != "$safe_stop_written" ] &&
            [ "$safe_dir" != "$safe_stop_physical" ]; do
            path_safe_from_others "$safe_dir" "$safe_uid" || return 1
            [ "$safe_dir" != / ] || break
            safe_dir=${safe_dir%/*}
            [ -n "$safe_dir" ] || safe_dir=/
        done
    done
    return 0
}

# 0 when $1 (followed through a symlink) is owned by uid 0 or uid $2 and has
# neither the group nor the other write bit; sets unsafe_dir to $1 otherwise.
# A sticky world-writable directory fails. On Linux a POSIX ACL entry that
# grants write also sets the group write bit ls prints (the ACL mask). A macOS
# ACL is separate from the mode, so the entries `ls -le` lists are read too,
# and one that allows any kind of write fails; GNU ls rejects `-e` as an
# invalid option and busybox ls takes it as full-date output, and either way
# grep sees no entry line and the mode decides.
path_safe_from_others() {
    unsafe_dir=$1
    # shellcheck disable=SC2012
    safe_mode=$(ls -dLn -- "$1" 2>/dev/null | awk -v uid="$2" '
        NR == 1 {
            if (($3 == 0 || $3 == uid) && substr($1, 6, 1) != "w" && substr($1, 9, 1) != "w")
                print $1
        }
    ')
    [ -n "$safe_mode" ] || return 1
    # shellcheck disable=SC2010  # the ACL entry lines are read, not file names
    if ls -dLle -- "$1" 2>/dev/null |
        grep -E '^ *[0-9]+: .* allow .*(write|add_file|add_subdirectory|delete_child|append|delete|chown)' >/dev/null; then
        return 1
    fi
    return 0
}

# Removes existing links in shared bin directory $1 that directly point at this
# install ($2 / $3 / $4), only when $1 itself passes dir_safe_from_others so we
# never unlink through an attacker-controlled directory or symlink. Uses the
# verified physical path of $1 for the removal.
remove_stale_system_links() {
    stale_system=$1
    stale_source=$2
    stale_abs=$3
    stale_physical=$4
    if ! dir_safe_from_others "$stale_system"; then
        printf 'warning: leaving existing Cerulion links in %s alone because another account can change %s; remove them manually\n' \
            "$stale_system" "$unsafe_dir" >&2
        return 0
    fi
    stale_system_physical=$safe_physical
    stale_removed=0
    stale_remove_failed=0
    for stale_program in $LINKED_PROGRAMS; do
        stale_link="$stale_system_physical/$stale_program"
        if system_link_points_to_install "$stale_link" "$stale_program" \
            "$stale_source" "$stale_abs" "$stale_physical"; then
            if rm -f "$stale_link" 2>/dev/null; then
                stale_removed=1
            else
                printf 'warning: could not remove existing link %s\n' "$stale_link" >&2
                stale_remove_failed=1
            fi
        fi
    done
    if [ "$stale_removed" -eq 1 ]; then
        printf 'warning: removed existing Cerulion links in %s that pointed at this install\n' \
            "$stale_system" >&2
    fi
    if [ "$stale_remove_failed" -eq 1 ]; then
        printf 'warning: some existing Cerulion links in %s could not be removed; remove them manually\n' \
            "$stale_system" >&2
    fi
}

# A piped installer cannot change the PATH of the shell that ran it, so the
# programs are linked into a directory that shell may already search: always
# ~/.local/bin, and /usr/local/bin as well when ~/.local/bin is not on this
# PATH but /usr/local/bin is, already exists and is writable without sudo
# (in practice root). The shared directory is skipped when another account
# could not follow the link into the install directory (root's 0700 home, a
# macOS home), when a different cerulion is already on this PATH, which a
# link earlier on the PATH would hide, and with a warning when another
# account could change the shared directory, the install directory or a
# linked program (system_link_safe). When existing links in the shared
# directory directly belong to this install and are no longer safe (even if
# creation guards such as ~/.local/bin on PATH skip creating new links), they
# are removed provided the shared directory itself is safe to unlink in. The
# links are made only after every binary is activated, and a failure is a
# warning.
link_into_path_dirs() {
    path_link_source=$1
    path_link_home=$(home_bin_dir)
    path_link_existing=$(command -v cerulion 2>/dev/null || :)
    if [ "$path_link_home" != "$path_link_source" ]; then
        link_programs "$path_link_home" "$path_link_source" || :
    fi
    path_link_system=$(system_bin_dir)
    if [ "$path_link_system" = "$path_link_source" ] ||
        [ ! -d "$path_link_system" ] || [ ! -w "$path_link_system" ]; then
        return 0
    fi
    path_link_abs=$(CDPATH='' cd -- "$path_link_source" 2>/dev/null && pwd) ||
        path_link_abs=$path_link_source
    path_link_physical=$(resolve_physical_path "$path_link_source" 2>/dev/null) ||
        path_link_physical=
    has_existing_system_links=0
    for existing_program in $LINKED_PROGRAMS; do
        if system_link_points_to_install "$path_link_system/$existing_program" \
            "$existing_program" "$path_link_source" "$path_link_abs" "$path_link_physical"; then
            has_existing_system_links=1
            break
        fi
    done
    if ! dir_on_path "$path_link_home" &&
        dir_on_path "$path_link_system" &&
        dir_reachable_by_all "$path_link_source"; then
        # shellcheck disable=SC3013  # -ef is in POSIX.1-2024 and in dash, bash, ash and ksh
        if [ -n "$path_link_existing" ] &&
            ! [ "$path_link_existing" -ef "$path_link_source/cerulion" ]; then
            if [ "$has_existing_system_links" -eq 1 ] &&
                ! system_link_safe "$path_link_system" "$path_link_source"; then
                printf 'warning: existing Cerulion links in %s are unsafe: another account can change %s\n' \
                    "$path_link_system" "$unsafe_dir" >&2
                remove_stale_system_links "$path_link_system" "$path_link_source" \
                    "$path_link_abs" "$path_link_physical"
            fi
        elif ! system_link_safe "$path_link_system" "$path_link_source"; then
            printf 'warning: not linking the Cerulion programs into %s: another account can change %s; add %s to PATH to run cerulion by name\n' \
                "$path_link_system" "$unsafe_dir" "$path_link_home" >&2
            if [ "$has_existing_system_links" -eq 1 ]; then
                remove_stale_system_links "$path_link_system" "$path_link_source" \
                    "$path_link_abs" "$path_link_physical"
            fi
        else
            # The links name the physical install directory, so running one
            # follows no symlink outside the chain system_link_safe checked.
            link_programs "$path_link_system" "$system_safe_root" || :
        fi
    elif [ "$has_existing_system_links" -eq 1 ]; then
        if ! dir_reachable_by_all "$path_link_source"; then
            printf 'warning: existing Cerulion links in %s point at an install directory other accounts cannot reach\n' \
                "$path_link_system" >&2
            remove_stale_system_links "$path_link_system" "$path_link_source" \
                "$path_link_abs" "$path_link_physical"
        elif ! system_link_safe "$path_link_system" "$path_link_source"; then
            printf 'warning: existing Cerulion links in %s are unsafe: another account can change %s\n' \
                "$path_link_system" "$unsafe_dir" >&2
            remove_stale_system_links "$path_link_system" "$path_link_source" \
                "$path_link_abs" "$path_link_physical"
        fi
    fi
}

# 0 when a link in the shared directory $1 to the programs in $2 runs only
# what root or this account put there: both directories pass
# dir_safe_from_others, and so does each linked program that exists (including
# the parent directories of every symlink hop when a program is itself a
# symlink). Sets system_safe_root to the physical path of $2.
system_link_safe() {
    dir_safe_from_others "$1" || return 1
    dir_safe_from_others "$2" || return 1
    # The string that was checked is the one linked to: a second resolution
    # could follow a symlink changed after the check.
    system_safe_root=$safe_physical
    system_safe_uid=$(id -u)
    for system_safe_program in $LINKED_PROGRAMS; do
        system_safe_path="$system_safe_root/$system_safe_program"
        [ -e "$system_safe_path" ] || continue
        if [ -L "$system_safe_path" ]; then
            safe_link_cur=$system_safe_path
            safe_link_hops=0
            while [ -L "$safe_link_cur" ]; do
                safe_link_hops=$((safe_link_hops + 1))
                if [ "$safe_link_hops" -gt 40 ]; then
                    unsafe_dir=$system_safe_path
                    return 1
                fi
                safe_link_target=$(readlink "$safe_link_cur" 2>/dev/null) || {
                    unsafe_dir=$safe_link_cur
                    return 1
                }
                case "$safe_link_target" in
                    /*) safe_link_next=$safe_link_target ;;
                    *) safe_link_next="${safe_link_cur%/*}/$safe_link_target" ;;
                esac
                case "$safe_link_next" in
                    */*) safe_link_dir=${safe_link_next%/*} ;;
                    *) safe_link_dir=. ;;
                esac
                [ -n "$safe_link_dir" ] || safe_link_dir=/
                dir_safe_from_others "$safe_link_dir" || return 1
                safe_link_base=${safe_link_next##*/}
                if [ "$safe_physical" = / ]; then
                    safe_link_cur="/$safe_link_base"
                else
                    safe_link_cur="$safe_physical/$safe_link_base"
                fi
            done
        fi
        path_safe_from_others "$system_safe_path" "$system_safe_uid" ||
            return 1
    done
    return 0
}

# The last line of an install: whether `cerulion` already runs in the shell
# that started the installer (this process inherited its PATH), and the one
# command to run when it does not.
print_next_step() {
    next_install=$1
    next_cargo=$2
    next_env=$3
    next_found=$(command -v cerulion 2>/dev/null || :)
    next_ready=0
    # shellcheck disable=SC3013  # -ef is in POSIX.1-2024 and in dash, bash, ash and ksh
    if [ -n "$next_found" ] && [ "$next_found" -ef "$next_install/cerulion" ]; then
        next_ready=1
    fi
    # Any cargo on this PATH will do: the Rust step refuses a machine whose
    # Rust is not managed by rustup, so a cargo found here is a rustup proxy.
    next_cargo_ready=1
    if [ -n "$next_cargo" ] && ! dir_on_path "$next_cargo" &&
        ! command -v cargo >/dev/null 2>&1; then
        next_cargo_ready=0
    fi
    if [ "$next_ready" -eq 1 ] && [ "$next_cargo_ready" -eq 1 ]; then
        printf '%s\n' 'cerulion is ready in this terminal; sign in once with cerulion login'
        return 0
    fi
    if [ -n "$next_found" ] && [ "$next_ready" -eq 0 ] && dir_on_path "$next_install"; then
        # Sourcing the env file changes nothing when the install directory is
        # already on the PATH, so it is not offered as the fix.
        printf 'Another cerulion (%s) comes before %s on this PATH; remove it or move %s earlier, then sign in once with cerulion login\n' \
            "$next_found" "$next_install" "$next_install"
        return 0
    fi
    if [ -z "$next_env" ]; then
        return 1
    fi
    case "${SHELL:-}" in
        */fish) next_command="source $(fish_quote "$next_env.fish")" ;;
        *) next_command=". $(sh_quote "$next_env")" ;;
    esac
    if [ "$next_ready" -eq 1 ]; then
        printf 'cerulion is ready in this terminal; run %s to put Cargo on its PATH too (new terminals have both), then sign in once with cerulion login\n' \
            "$next_command"
    elif [ -n "$next_found" ]; then
        printf 'Another cerulion (%s) comes first on this PATH; run %s to put this install first, then sign in once with cerulion login\n' \
            "$next_found" "$next_command"
    else
        printf 'To use cerulion in this terminal, run %s (new terminals already have it), then sign in once with cerulion login\n' \
            "$next_command"
    fi
    return 0
}

# Removes every line carrying the installer's marker from one profile, writing
# the file in place so a profile that is a link stays a link.
remove_profile_line() {
    remove_path=$1
    [ -f "$remove_path" ] || return 0
    grep -Fq "$PROFILE_MARKER" "$remove_path" 2>/dev/null || return 0
    if ! profile_path_is_safe "$remove_path"; then
        printf 'warning: leaving %s alone: it is a symlink out of your home directory\n' \
            "$remove_path" >&2
        return 1
    fi
    if ! remove_temp=$(mktemp "${TMPDIR:-/tmp}/cerulion-profile.XXXXXX"); then
        printf 'warning: could not remove the PATH line from %s: no temporary file\n' \
            "$remove_path" >&2
        return 1
    fi
    remove_status=0
    grep -vF "$PROFILE_MARKER" "$remove_path" > "$remove_temp" || remove_status=$?
    if [ "$remove_status" -gt 1 ]; then
        rm -f "$remove_temp"
        printf 'warning: could not remove the PATH line from %s\n' "$remove_path" >&2
        return 1
    fi
    # The write truncates the profile first; on a failed write the filtered
    # copy is kept and named so nothing of the profile is lost.
    if ! cat "$remove_temp" > "$remove_path"; then
        printf 'warning: could not rewrite %s; its contents without the PATH line are in %s\n' \
            "$remove_path" "$remove_temp" >&2
        return 1
    fi
    rm -f "$remove_temp"
    printf 'PATH line removed from %s\n' "$remove_path"
    un_removed=1
}

# Undoes what an install wrote and nothing else: the programs and libraries
# in the install directory (the default one, or one carrying this installer's
# marker), the links that point at them, the two env files and the marked
# profile lines. ~/.cerulion keeps the sign-in, keys and settings, and a Rust
# toolchain stays with rustup, which manages it.
uninstall_cerulion() {
    un_dir=$1
    [ "$un_dir" = / ] || un_dir=${un_dir%/}
    un_status=0
    un_removed=0
    un_abs=$un_dir
    if [ -d "$un_dir" ]; then
        un_abs=$(CDPATH='' cd -- "$un_dir" && pwd) || un_abs=$un_dir
        if [ -f "$un_dir/.cerulion-install.lock" ] &&
            [ "$(classify_lock_owner "$un_dir/.cerulion-install.lock")" = live ]; then
            die "an installation into $un_dir is in progress; run --uninstall after it finishes"
        fi
    fi
    un_default=
    if [ -n "${HOME:-}" ]; then
        un_default="$HOME/.cerulion/bin"
    fi
    if [ -d "$un_dir" ] && [ "$un_dir" != "$un_default" ] &&
        ! grep -Fq '"method":"install.sh"' "$un_dir/.cerulion-provenance.json" 2>/dev/null; then
        # Nothing at all is changed for a directory this installer did not
        # write: not its links, and not the PATH setup another install uses.
        printf 'error: leaving %s alone: it carries no marker from this installer; nothing was removed\n' \
            "$un_dir" >&2
        return 1
    fi
    if [ -n "${HOME:-}" ]; then
        un_link_dirs="$(home_bin_dir)
$(system_bin_dir)"
    else
        un_link_dirs=$(system_bin_dir)
    fi
    # The system links name the physical install directory; recover it even
    # when the resolved install directory itself was already removed.
    un_physical=$(resolve_physical_path "$un_dir" 2>/dev/null) || un_physical=
    un_old_ifs=$IFS
    set -f
    IFS='
'
    for un_link_dir in $un_link_dirs; do
        IFS=$un_old_ifs
        for un_program in $LINKED_PROGRAMS; do
            un_link="$un_link_dir/$un_program"
            if link_is_ours "$un_link" "$un_abs/$un_program" ||
                link_is_ours "$un_link" "$un_dir/$un_program" ||
                { [ -n "$un_physical" ] && link_is_ours "$un_link" "$un_physical/$un_program"; }; then
                if rm -f "$un_link"; then
                    printf 'Removed %s\n' "$un_link"
                    un_removed=1
                else
                    printf 'warning: could not remove %s\n' "$un_link" >&2
                    un_status=1
                fi
            fi
        done
    done
    IFS=$un_old_ifs
    set +f
    if [ ! -d "$un_dir" ]; then
        printf 'Nothing installed in %s\n' "$un_dir"
    else
        # The agent harness tree, when the marker records that this installer
        # placed it; read before the marker itself goes. Anything else named
        # harness stays, a link included.
        # A tree that could not be removed keeps the marker that records it,
        # so a second --uninstall can finish the job.
        un_keep_marker=0
        if [ -d "$un_dir/harness" ] && [ ! -L "$un_dir/harness" ] && harness_is_ours "$un_dir"; then
            rm -rf "$un_dir/harness" || {
                printf 'warning: could not remove %s\n' "$un_dir/harness" >&2
                un_status=1
                un_keep_marker=1
            }
        fi
        for un_file in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd \
            librmw_cerulion.so libcerulion_heaphook.so .cerulion-provenance.json; do
            if [ "$un_file" = .cerulion-provenance.json ] && [ "$un_keep_marker" -eq 1 ]; then
                continue
            fi
            if [ -f "$un_dir/$un_file" ] || [ -L "$un_dir/$un_file" ]; then
                rm -f "$un_dir/$un_file" || {
                    printf 'warning: could not remove %s\n' "$un_dir/$un_file" >&2
                    un_status=1
                }
            fi
        done
        un_removed=1
        if rmdir "$un_dir" 2>/dev/null; then
            printf 'Removed %s\n' "$un_dir"
        else
            printf 'Removed the Cerulion programs from %s; other files there were left in place\n' \
                "$un_dir"
        fi
    fi
    if [ -z "${HOME:-}" ]; then
        printf '%s\n' 'NOTE: HOME is unset, so no shell profile was changed.' >&2
        return "$un_status"
    fi
    un_home=${CERULION_HOME:-$HOME/.cerulion}
    # The PATH setup is shared by whichever install wrote it last; it is
    # removed only when it names this directory, so uninstalling a second
    # copy leaves the first one on the PATH.
    # The stanza is matched exactly, so a prefix or a typo of the directory
    # never matches the path the env file names.
    if [ -f "$un_home/env" ] &&
        ! grep -Fq "*:$(sh_quote "$un_dir"):*)" "$un_home/env" 2>/dev/null &&
        ! grep -Fq "*:$(sh_quote "$un_abs"):*)" "$un_home/env" 2>/dev/null; then
        printf 'The PATH setup in %s names another install, so it was left in place\n' \
            "$un_home/env"
    else
        # Profile lines first: the env files go only once nothing sources them.
        un_profiles_status=0
        for un_profile in "$HOME/.profile" "$HOME/.bash_profile" "$HOME/.bash_login" \
            "$HOME/.bashrc" "${ZDOTDIR:-$HOME}/.zshenv"; do
            remove_profile_line "$un_profile" || un_profiles_status=1
        done
        un_fish="${XDG_CONFIG_HOME:-$HOME/.config}/fish/conf.d/cerulion.fish"
        if remove_profile_line "$un_fish"; then
            if [ -f "$un_fish" ] && [ ! -s "$un_fish" ]; then
                rm -f "$un_fish" || un_profiles_status=1
            fi
        else
            un_profiles_status=1
        fi
        if [ "$un_profiles_status" -ne 0 ]; then
            printf 'warning: kept %s and %s, which a profile above still sources\n' \
                "$un_home/env" "$un_home/env.fish" >&2
            un_status=1
        else
            for un_env in "$un_home/env" "$un_home/env.fish"; do
                if [ -f "$un_env" ] && grep -Fxq "$ENV_FILE_HEADER" "$un_env" 2>/dev/null; then
                    if rm -f "$un_env"; then
                        printf 'Removed %s\n' "$un_env"
                        un_removed=1
                    else
                        printf 'warning: could not remove %s\n' "$un_env" >&2
                        un_status=1
                    fi
                fi
            done
        fi
    fi
    if [ "$un_status" -eq 0 ] && [ "$un_removed" -eq 0 ]; then
        printf '%s\n' 'Nothing of this installer was found to remove'
    elif [ "$un_status" -eq 0 ]; then
        printf 'Cerulion is uninstalled. %s keeps your sign-in and settings; delete it to remove those too. A Rust toolchain stays with rustup.\n' \
            "$un_home"
    else
        printf 'error: the uninstall did not finish; the warnings above name what is left\n' >&2
    fi
    return "$un_status"
}

# The tree at <dir>/harness is this installer's when the directory's marker,
# a regular file and not a link, names install.sh and records that the install
# placed the tree ("harness":true). A tree without that record is the user's:
# the installer neither replaces nor removes it. The record names the folder,
# not one tree: while it stands, any directory at <dir>/harness is replaced
# or removed as the installer's own. A rollback that cannot put the previous tree
# back drops the record. A marker that could not be written leaves the
# previous one in place: a tree this install placed goes unrecorded, so the
# next install refuses it, and a record an earlier install wrote can outlive
# the tree it names.
harness_is_ours() {
    harness_marker="$1/.cerulion-provenance.json"
    [ -f "$harness_marker" ] && [ ! -L "$harness_marker" ] &&
        grep -Fq '"method":"install.sh"' "$harness_marker" 2>/dev/null &&
        grep -Fq '"harness":true' "$harness_marker" 2>/dev/null
}

# Where the staged tree went: <install dir>/harness when the move took that
# name, or <install dir>/harness/harness when a directory that appeared there
# first took the tree inside it, as a plain mv does. Each is told by the
# tree's own identity (device and inode, which a rename keeps), so a tree of
# the archive's own that holds a harness/ entry is never taken for either.
harness_moved_tree() {
    [ -n "${harness_staged_id:-}" ] || return 1
    for harness_candidate in "$install_dir/harness" "$install_dir/harness/harness"; do
        if [ "$(file_identity "$harness_candidate" 2>/dev/null || :)" = "$harness_staged_id" ]; then
            printf '%s\n' "$harness_candidate"
            return 0
        fi
    done
    return 1
}

# The install-provenance marker: one line of JSON beside the binaries naming
# this installer, which the CLI reports as its install method in usage
# telemetry. It is best effort; a failure warns and never fails the install.
write_install_marker() {
    marker_path="$install_dir/.cerulion-provenance.json"
    marker_harness=
    if [ "${archive_harness:-0}" -eq 1 ]; then
        marker_harness=',"harness":true'
    fi
    marker_tmp=$(mktemp "$install_dir/.cerulion-provenance.json.XXXXXX" 2>/dev/null || :)
    if [ -z "$marker_tmp" ]; then
        printf 'warning: could not write the install marker in %s\n' "$install_dir" >&2
        return 0
    fi
    if [ -L "$marker_path" ] || { [ -e "$marker_path" ] && [ ! -f "$marker_path" ]; } ||
        ! printf '{"method":"install.sh","version":"%s"%s}\n' "${version#v}" "$marker_harness" > "$marker_tmp" ||
        ! chmod 0644 "$marker_tmp" ||
        ! back_up_install_marker ||
        ! mv -f "$marker_tmp" "$marker_path"; then
        rm -f "$marker_tmp" || :
        printf 'warning: could not write the install marker in %s\n' "$install_dir" >&2
        return 0
    fi
    # A directory that took the marker's place before the move received the
    # file inside it instead; take it back out, keep the previous marker
    # beside the binaries under the temporary name, and warn. A link that
    # took its place sent the file into whatever it points at now: the
    # cleanup never follows a link, so the file stays where it went rather
    # than unlink whatever the link names by then.
    if [ -L "$marker_path" ] || [ ! -f "$marker_path" ]; then
        if [ -d "$marker_path" ] && [ ! -L "$marker_path" ]; then
            rm -f "$marker_path/${marker_tmp##*/}" || :
        fi
        marker_replaced=0
        if [ -f "$transaction_dir/backup/.cerulion-provenance.json" ] &&
            mv -f "$transaction_dir/backup/.cerulion-provenance.json" "$marker_tmp"; then
            printf 'warning: could not write the install marker in %s; the previous marker is kept as %s\n' \
                "$install_dir" "$marker_tmp" >&2
        else
            rm -f "$marker_tmp" || :
            printf 'warning: could not write the install marker in %s\n' "$install_dir" >&2
        fi
    fi
    # Moved into place, or kept on purpose: nothing left for the rollback.
    marker_tmp=""
}

# A failure after this point restores the previous marker (or removes the new
# one), so a rolled back install never reports itself as this installer's.
# Recorded before the move, like the binaries.
back_up_install_marker() {
    if [ -f "$marker_path" ] && [ ! -L "$marker_path" ]; then
        cp -p "$marker_path" "$transaction_dir/backup/.cerulion-provenance.json" ||
            return 1
    fi
    marker_replaced=1
}

self_test() {
    # The self-test installs into scratch directories many times over; none of
    # those installs may touch the profile files or the env file of the user
    # running it. The arms that exercise the PATH setup unset this again for
    # their own scratch homes.
    CERULION_NO_MODIFY_PATH=1
    export CERULION_NO_MODIFY_PATH
    # Nor may any install link into the real /usr/local/bin: the system link
    # directory names a path that does not exist unless an arm creates it.
    CERULION_SYSTEM_BIN_DIR="${TMPDIR:-/tmp}/cerulion-self-test-system-bin.$$"
    export CERULION_SYSTEM_BIN_DIR
    [ "$(platform_target Linux x86_64)" = "x86_64-unknown-linux-gnu" ] ||
        die "self-test: Linux x86_64 mapping failed"
    [ "$(platform_target Linux aarch64)" = "aarch64-unknown-linux-gnu" ] ||
        die "self-test: Linux aarch64 mapping failed"
    [ "$(platform_target Darwin x86_64)" = "x86_64-apple-darwin" ] ||
        die "self-test: macOS x86_64 mapping failed"
    [ "$(platform_target Darwin arm64)" = "aarch64-apple-darwin" ] ||
        die "self-test: macOS arm64 mapping failed"
    if platform_target Windows x86_64 >/dev/null 2>&1; then
        die "self-test: unsupported platform was accepted"
    fi
    if [ "${base_url_explicit:-0}" -eq 0 ]; then
        [ "$stable_base_url" = "$DEFAULT_STABLE_BASE_URL" ] ||
            die "self-test: the default release channel root is $stable_base_url"
        [ "$stable_base_url" = "https://github.com/$REPOSITORY/releases/latest/download" ] ||
            die "self-test: the release channel root is not GitHub's latest stable redirect"
        [ "$stable_base_url" != "$base_url" ] ||
            die "self-test: the release channel root must not be the archive root"
    fi
    valid_version "v0.1.0" ||
        die "self-test: valid version was rejected"
    valid_version "v0.1.0-rc1" ||
        die "self-test: prerelease version was rejected"
    valid_version "v1.2.3-rc-1" ||
        die "self-test: hyphenated prerelease version was rejected"
    if valid_version "0.1.0"; then
        die "self-test: version without v prefix was accepted"
    fi
    if valid_version "v0.1.0-"; then
        die "self-test: malformed prerelease version was accepted"
    fi
    if valid_version "v0.1.0-rc..1"; then
        die "self-test: empty prerelease identifier was accepted"
    fi
    if valid_version "v1.2.3
../../x"; then
        die "self-test: embedded-newline version was accepted"
    fi
    (
        unset HOME CERULION_INSTALL_DIR
        [ "$(resolve_install_dir 1 /explicit/path)" = "/explicit/path" ]
    ) || die "self-test: explicit directory required HOME"
    channel_test_dir=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-install-channel-test.XXXXXX") ||
        die "self-test: could not create release channel test directory"
    channel_test_tmpdir="$channel_test_dir/tmp"
    mkdir -p "$channel_test_tmpdir"
    channel_test_bin="$channel_test_dir/bin"
    mkdir -p "$channel_test_bin"
    channel_test_real_curl=$(command -v curl)
    cat > "$channel_test_bin/curl" <<'EOF'
#!/bin/sh
case "$*" in
    *stable.txt*)
        output=
        while [ "$#" -gt 0 ]; do
            case "$1" in
                -o) output=$2; shift 2 ;;
                -w) shift 2 ;;
                *) shift ;;
            esac
        done
        body=
        status=200
        wire_oversized=0
        case "${CERULION_SELF_TEST_CHANNEL_MODE:-valid}" in
            valid)
                body='v0.1.0
'
                ;;
            valid-no-newline) body='v0.1.0' ;;
            valid-newline)
                body='v0.1.0
'
                ;;
            404)
                status=404
                ;;
            403)
                status=403
                ;;
            transport)
                exit 7
                ;;
            blocked)
                : > "${CERULION_SELF_TEST_CHANNEL_MARKER:?}"
                printf '%s\n' "$$" > "${CERULION_SELF_TEST_CHANNEL_PID:?}"
                while :; do
                    sleep 1
                done
                ;;
            blocked-nested)
                printf '%s\n' "$$" > "${CERULION_SELF_TEST_CHANNEL_PID:?}"
                "${CERULION_SELF_TEST_CHANNEL_DESCENDANT:?}" 1 &
                wait
                ;;
            malformed)
                body='not-a-version
'
                ;;
            oversized)
                body='v0.1.0-aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa
'
                ;;
            wire-oversized)
                wire_oversized=1
                ;;
            trailing-blank)
                body='v0.1.0

'
                ;;
            multiline)
                body='v0.1.0
ignored
'
                ;;
            prerelease)
                body='v0.1.0-rc1
'
                ;;
            *)
                exit 1
                ;;
        esac
        if [ "$wire_oversized" -eq 1 ]; then
            if [ -n "$output" ]; then
                printf 'v0.1.0-%057d\n' 0 > "$output"
            else
                printf 'v0.1.0-%057d\n' 0
            fi
        elif [ -n "$output" ]; then
            printf '%s' "$body" > "$output"
        else
            printf '%s' "$body"
        fi
        printf '%s\n' "$status"
        ;;
    *)
        exec "$CERULION_SELF_TEST_REAL_CURL" "$@"
        ;;
esac
EOF
    cat > "$channel_test_bin/blocked-descendant" <<'EOF'
#!/bin/sh
printf '%s\n' "$$" >> "${CERULION_SELF_TEST_CHANNEL_PID:?}"
if [ "$1" -gt 0 ]; then
    "$0" "$(($1 - 1))" &
else
    sleep 30 &
    printf '%s\n' "$!" >> "$CERULION_SELF_TEST_CHANNEL_PID"
    : > "${CERULION_SELF_TEST_CHANNEL_MARKER:?}"
fi
wait
EOF
    chmod +x "$channel_test_bin/curl" "$channel_test_bin/blocked-descendant"
    channel_test_previous_path=$PATH
    PATH="$channel_test_bin:$PATH"
    export PATH CERULION_SELF_TEST_REAL_CURL="$channel_test_real_curl"
    assert_channel_case() {
        channel_case=$1
        channel_expected_status=$2
        channel_expected_text=$3
        if channel_output=$(CERULION_SELF_TEST_CHANNEL_MODE="$channel_case" \
            TMPDIR="$channel_test_tmpdir" \
            resolve_stable_release https://example.test/dist 2>&1); then
            channel_status=0
        else
            channel_status=$?
        fi
        [ "$channel_status" -eq "$channel_expected_status" ] ||
            die "self-test: release channel case $channel_case returned $channel_status, expected $channel_expected_status"
        if [ "$channel_expected_status" -eq 0 ]; then
            [ "$channel_output" = "v0.1.0" ] ||
                die "self-test: valid release channel case returned $channel_output"
        else
            printf '%s\n' "$channel_output" |
                grep -Fq "$channel_expected_text" ||
                die "self-test: release channel case $channel_case had the wrong diagnostic"
            printf '%s\n' "$channel_output" |
                grep -Fq 'base URL https://example.test/dist; a --base-url without stable.txt requires explicit --version' ||
                die "self-test: release channel case $channel_case omitted the queried base URL guidance"
        fi
        if find "$channel_test_tmpdir" -name 'cerulion-stable.*' -type f \
            -print -quit | grep -q .; then
            die "self-test: release channel case $channel_case left a temporary body"
        fi
    }
    assert_channel_case valid 0 ''
    assert_channel_case valid-no-newline 0 ''
    assert_channel_case valid-newline 0 ''
    assert_channel_case 404 1 'no stable release published yet'
    assert_channel_case 403 1 'no stable release published yet, or rejected/rate-limited'
    assert_channel_case transport 1 'could not reach the Cerulion release channel'
    assert_channel_case malformed 1 'returned no valid stable release tag'
    assert_channel_case oversized 1 'returned an oversized stable release body'
    assert_channel_case wire-oversized 1 'returned an oversized stable release body'
    assert_channel_case trailing-blank 1 'returned a malformed stable release tag'
    assert_channel_case multiline 1 'returned a malformed stable release tag'
    assert_channel_case prerelease 1 'returned no valid stable release tag'
    run_blocked_channel_case() {
        blocked_channel_case=$1
        blocked_channel_skip_pid=$2
        blocked_channel_dir="$channel_test_dir/$blocked_channel_case"
        blocked_channel_tmpdir="$blocked_channel_dir/tmp"
        blocked_channel_install_dir="$blocked_channel_dir/install"
        blocked_channel_marker="$blocked_channel_dir/started"
        blocked_channel_pid="$blocked_channel_dir/curl.pid"
        mkdir -p "$blocked_channel_tmpdir" "$blocked_channel_install_dir"
        blocked_channel_output="$blocked_channel_dir/output"
        blocked_channel_error="$blocked_channel_dir/error"
        TMPDIR="$blocked_channel_tmpdir" \
        CERULION_SELF_TEST_CHANNEL_MODE="${3:-blocked}" \
        CERULION_SELF_TEST_CHANNEL_DESCENDANT="$channel_test_bin/blocked-descendant" \
        CERULION_SELF_TEST_CHANNEL_MARKER="$blocked_channel_marker" \
        CERULION_SELF_TEST_CHANNEL_PID="$blocked_channel_pid" \
        CERULION_SELF_TEST_SKIP_CHILD_PID="$blocked_channel_skip_pid" \
        PATH="$channel_test_bin:$channel_test_previous_path" \
            "$0" --dir "$blocked_channel_install_dir" \
            --base-url https://example.test/dist --no-modify-path \
            >"$blocked_channel_output" 2>"$blocked_channel_error" &
        blocked_channel_installer_pid=$!
        blocked_channel_attempt=0
        while [ ! -f "$blocked_channel_marker" ]; do
            [ "$blocked_channel_attempt" -lt 100 ] ||
                die "self-test: blocked release channel $blocked_channel_case did not start before timeout"
            blocked_channel_attempt=$((blocked_channel_attempt + 1))
            sleep 0.1
        done
        kill -TERM "$blocked_channel_installer_pid" 2>/dev/null || :
        if wait "$blocked_channel_installer_pid"; then
            blocked_channel_status=0
        else
            blocked_channel_status=$?
        fi
        [ "$blocked_channel_status" -ne 0 ] ||
            die "self-test: blocked release channel $blocked_channel_case ignored TERM"
        if find "$blocked_channel_tmpdir" -name 'cerulion-stable.*' -type f \
            -print -quit | grep -q .; then
            die "self-test: blocked release channel $blocked_channel_case left a temporary body"
        fi
        while IFS= read -r blocked_channel_curl_pid; do
            blocked_channel_attempt=0
            while kill -0 "$blocked_channel_curl_pid" 2>/dev/null; do
                if [ "$blocked_channel_attempt" -ge 100 ]; then
                    # Clean up failed regressions, including orphaned descendants.
                    while IFS= read -r blocked_channel_cleanup_pid; do
                        kill -TERM "$blocked_channel_cleanup_pid" 2>/dev/null || :
                    done < "$blocked_channel_pid"
                    die "self-test: blocked release channel $blocked_channel_case left curl or a descendant running"
                fi
                blocked_channel_attempt=$((blocked_channel_attempt + 1))
                sleep 0.1
            done
        done < "$blocked_channel_pid"
        rm -rf "$blocked_channel_dir"
    }
    run_blocked_channel_case blocked 0
    run_blocked_channel_case blocked-skip-pid 1
    run_blocked_channel_case blocked-nested 0 blocked-nested
    run_blocked_channel_case blocked-nested-skip-pid 1 blocked-nested
    PATH=$channel_test_previous_path
    export PATH
    rm -rf "$channel_test_dir"
    # Every arm above stubs curl, so none of them proves the reader's own curl
    # invocation works. A file:// fixture directory does, without a network:
    # `--base-url` points the reader at a directory holding a `stable.txt`.
    if command -v curl >/dev/null 2>&1; then
        channel_file_dir=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-install-channel-file.XXXXXX") ||
            die "self-test: could not create release channel fixture directory"
        channel_file_root="$channel_file_dir/root"
        channel_file_tmpdir="$channel_file_dir/tmp"
        mkdir -p "$channel_file_root" "$channel_file_tmpdir"
        printf 'v0.1.0\n' > "$channel_file_root/stable.txt"
        channel_file_tag=$(TMPDIR="$channel_file_tmpdir" \
            resolve_stable_release "file://$channel_file_root") ||
            die "self-test: a file:// release channel fixture was refused"
        [ "$channel_file_tag" = "v0.1.0" ] ||
            die "self-test: a file:// release channel fixture returned $channel_file_tag"
        printf 'not-a-version\n' > "$channel_file_root/stable.txt"
        if TMPDIR="$channel_file_tmpdir" \
            resolve_stable_release "file://$channel_file_root" >/dev/null 2>&1; then
            die "self-test: a malformed file:// release channel body was accepted"
        fi
        printf 'v0.1.0-rc1\n' > "$channel_file_root/stable.txt"
        if TMPDIR="$channel_file_tmpdir" \
            resolve_stable_release "file://$channel_file_root" >/dev/null 2>&1; then
            die "self-test: a prerelease file:// release channel body was accepted"
        fi
        rm -f "$channel_file_root/stable.txt"
        if TMPDIR="$channel_file_tmpdir" \
            resolve_stable_release "file://$channel_file_root" >/dev/null 2>&1; then
            die "self-test: a missing file:// release channel body was accepted"
        fi
        # A spawned installer proves --base-url moves the channel root and not
        # only the archive root. It stays offline: the fixture answers with its
        # own tag, and the run then fails on the archive that is not there.
        channel_wiring_dir="$channel_file_dir/wiring"
        channel_wiring_root="$channel_wiring_dir/root"
        mkdir -p "$channel_wiring_root" "$channel_wiring_dir/install"
        printf 'v0.1.0\n' > "$channel_wiring_root/stable.txt"
        channel_wiring_error="$channel_wiring_dir/error"
        if TMPDIR="$channel_wiring_dir" "$0" \
            --base-url "file://$channel_wiring_root" \
            --dir "$channel_wiring_dir/install" --no-modify-path \
            >/dev/null 2>"$channel_wiring_error"; then
            die "self-test: an archive-less release channel fixture installed"
        fi
        grep -Fq "file://$channel_wiring_root/v0.1.0/" "$channel_wiring_error" ||
            die "self-test: --base-url did not move the release channel root"
        if find "$channel_file_tmpdir" -name 'cerulion-stable.*' -type f \
            -print -quit | grep -q .; then
            die "self-test: a file:// release channel arm left a temporary body"
        fi
        rm -rf "$channel_file_dir"
    else
        printf '%s\n' \
            'install.sh self-test: skipping the file:// release channel arms because curl is unavailable' >&2
    fi
    owner_test_dir=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-install-owner-test.XXXXXX") ||
        die "self-test: could not create owner classification directory"
    # A TMPDIR with a trailing slash (the macOS default) makes mktemp return a
    # path with "//"; the installer links to the cd-and-pwd form, so the
    # expected link targets below use that form too.
    owner_test_dir=$(CDPATH='' cd -- "$owner_test_dir" && pwd) ||
        die "self-test: could not resolve owner classification directory"
    owner_test_path="$owner_test_dir/lock"
    cleanup_owner_test() {
        rm -rf "$owner_test_dir"
    }
    trap cleanup_owner_test 0
    printf '%s\n' "$$" > "$owner_test_path"
    [ "$(classify_lock_owner "$owner_test_path")" = "live" ] ||
        die "self-test: live owner was not classified as live"
    (
        :
    ) &
    dead_owner=$!
    wait "$dead_owner"
    printf '%s\n' "$dead_owner" > "$owner_test_path"
    [ "$(classify_lock_owner "$owner_test_path")" = "dead" ] ||
        die "self-test: dead owner was not classified as dead"
    : > "$owner_test_path"
    [ "$(classify_lock_owner "$owner_test_path")" = "invalid" ] ||
        die "self-test: empty owner was not classified as invalid"
    printf '%s\n' 'not-a-pid' > "$owner_test_path"
    [ "$(classify_lock_owner "$owner_test_path")" = "invalid" ] ||
        die "self-test: malformed owner was not classified as invalid"
    printf '%s\n' "$$" > "$owner_test_path"
    second_claim_path="$owner_test_dir/second-claim"
    printf '%s\n' "$$" > "$second_claim_path"
    if ln "$second_claim_path" "$owner_test_path" 2>/dev/null; then
        die "self-test: second live-owner acquisition succeeded"
    fi
    [ "$(classify_lock_owner "$owner_test_path")" = "live" ] ||
        die "self-test: live lock was changed by a failed acquisition"
    nonregular_lock_path="$owner_test_dir/lock-directory"
    mkdir "$nonregular_lock_path"
    if lock_path_is_regular_or_absent "$nonregular_lock_path"; then
        die "self-test: non-regular lock path was accepted"
    fi
    install_dir="$owner_test_dir"
    lock_path="$owner_test_path"
    lock_temp_path="$owner_test_dir/lock.$$"
    printf '%s\n' "$$" > "$lock_path"
    [ "$(classify_lock_owner "$lock_path")" = "live" ] ||
        die "self-test: live lock was not classified as live"
    assert_lock_expiration() {
        expiration_state=$1
        expected_message=$2
        if expiration_output=$(die_stranded_lock "$expiration_state" 2>&1); then
            die "self-test: $expiration_state expiration unexpectedly succeeded"
        fi
        [ "$expiration_output" = "error: $expected_message" ] ||
            die "self-test: unexpected $expiration_state expiration message: $expiration_output"
    }
    assert_lock_expiration live \
        "another Cerulion installation is in progress: $lock_path (lock is held by a live PID)"
    assert_lock_expiration dead \
        "could not acquire installer lock at $lock_path: owner PID is no longer running; delete $lock_path if no installation is running"
    assert_lock_expiration invalid \
        "could not acquire installer lock at $lock_path: owner contents are unreadable; delete $lock_path if no installation is running"
    assert_lock_expiration unexpected \
        "could not acquire installer lock at $lock_path: unexpected owner state: unexpected"

    cleanup_fault_dir="$owner_test_dir/cleanup-fault"
    cleanup_fault_workdir="$cleanup_fault_dir/work"
    cleanup_fault_transaction="$cleanup_fault_dir/transaction"
    cleanup_fault_bin="$cleanup_fault_dir/bin"
    mkdir -p "$cleanup_fault_workdir" "$cleanup_fault_transaction" "$cleanup_fault_bin"
    printf '%s\n' "$$" > "$cleanup_fault_dir/lock"
    cat > "$cleanup_fault_bin/rm" <<'EOF'
#!/bin/sh
if [ "${1:-}" = "-rf" ] && [ "${2:-}" = "$CERULION_SELF_TEST_FAIL_PATH" ]; then
    if [ ! -e "$CERULION_SELF_TEST_FAIL_MARKER" ]; then
        : > "$CERULION_SELF_TEST_FAIL_MARKER"
        exit 1
    fi
fi
if [ "${1:-}" = "-f" ] && [ "${2:-}" = "$CERULION_SELF_TEST_FAIL_LOCK_PATH" ]; then
    if [ ! -e "$CERULION_SELF_TEST_FAIL_LOCK_MARKER" ]; then
        : > "$CERULION_SELF_TEST_FAIL_LOCK_MARKER"
        exit 1
    fi
fi
exec "$CERULION_SELF_TEST_REAL_RM" "$@"
EOF
    chmod +x "$cleanup_fault_bin/rm"
    cleanup_fault_real_rm=$(command -v rm)
    cleanup_fault_previous_path=$PATH
    export CERULION_SELF_TEST_FAIL_PATH="$cleanup_fault_transaction"
    export CERULION_SELF_TEST_FAIL_MARKER="$cleanup_fault_dir/fail-once"
    export CERULION_SELF_TEST_FAIL_LOCK_PATH=
    export CERULION_SELF_TEST_FAIL_LOCK_MARKER=
    export CERULION_SELF_TEST_REAL_RM="$cleanup_fault_real_rm"
    PATH="$cleanup_fault_bin:$PATH"
    export PATH
    workdir="$cleanup_fault_workdir"
    transaction_dir="$cleanup_fault_transaction"
    install_dir="$cleanup_fault_dir"
    lock_path="$cleanup_fault_dir/lock"
    lock_temp_path=
    if cleanup_staging "$cleanup_fault_transaction" "$cleanup_fault_workdir" 2>/dev/null; then
        die "self-test: cleanup failure unexpectedly succeeded"
    fi
    PATH=$cleanup_fault_previous_path
    export PATH
    [ ! -e "$cleanup_fault_dir/lock" ] ||
        die "self-test: cleanup failure stranded the install lock"

    export CERULION_SELF_TEST_FAIL_LOCK_PATH="$cleanup_fault_dir/lock"
    export CERULION_SELF_TEST_FAIL_LOCK_MARKER="$cleanup_fault_dir/fail-lock-once"
    PATH="$cleanup_fault_bin:$cleanup_fault_previous_path"
    export PATH
    printf '%s\n' "$$" > "$cleanup_fault_dir/lock"
    if cleanup_lock_output=$(cleanup_staging "$cleanup_fault_transaction" \
        "$cleanup_fault_workdir" 2>&1); then
        die "self-test: lock-release failure unexpectedly succeeded"
    fi
    printf '%s\n' "$cleanup_lock_output" |
        grep -Fq "could not release installer lock: $cleanup_fault_dir/lock" ||
        die "self-test: lock-release failure was not reported"
    [ -f "$cleanup_fault_dir/lock" ] ||
        die "self-test: lock-release fault unexpectedly removed the lock"
    "$cleanup_fault_real_rm" -f "$cleanup_fault_dir/lock"
    PATH=$cleanup_fault_previous_path
    export PATH
    rm -rf "$cleanup_fault_dir"

    signal_fixture_dir="$owner_test_dir/signal-fixture"
    signal_source_dir="$signal_fixture_dir/v0.1.0"
    signal_archive_stem="cerulion-0.1.0-$(platform_target "$(uname -s)" "$(uname -m)")"
    signal_archive_name="$signal_archive_stem.tar.gz"
    signal_archive_root="$signal_fixture_dir/$signal_archive_stem"
    signal_bin="$owner_test_dir/signal-bin"
    mkdir -p "$signal_source_dir" "$signal_archive_root" "$signal_bin"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        printf '%s\n' "new-$binary" > "$signal_archive_root/$binary"
    done
    printf '%s\n' 'license' > "$signal_archive_root/LICENSE"
    tar -czf "$signal_source_dir/$signal_archive_name" \
        -C "$signal_fixture_dir" "$signal_archive_stem"
    # The archive of a release that predates cerulion-remoted: the other
    # three programs only.
    legacy_fixture_dir="$owner_test_dir/legacy-fixture"
    legacy_archive_root="$legacy_fixture_dir/$signal_archive_stem"
    mkdir -p "$legacy_fixture_dir/v0.1.0" "$legacy_archive_root"
    for binary in cerulion cerulion-netd cerulion-connectd; do
        printf '%s\n' "new-$binary" > "$legacy_archive_root/$binary"
    done
    printf '%s\n' 'license' > "$legacy_archive_root/LICENSE"
    tar -czf "$legacy_fixture_dir/v0.1.0/$signal_archive_name" \
        -C "$legacy_fixture_dir" "$signal_archive_stem"
    legacy_checksum=$(sha256_digest "$legacy_fixture_dir/v0.1.0/$signal_archive_name") ||
        die "self-test: could not checksum the legacy archive"
    printf '%s\n' "$legacy_checksum" > "$legacy_fixture_dir/v0.1.0/$signal_archive_name.sha256"
    if ! signal_checksum=$(sha256_digest "$signal_source_dir/$signal_archive_name"); then
        die "neither sha256sum nor shasum is available; self-test cannot run without a checksum tool"
    fi
    printf '%s\n' "$signal_checksum" > "$signal_source_dir/$signal_archive_name.sha256"
    signal_real_mv=$(command -v mv)
    signal_perl=$(command -v perl || true)
    cat > "$signal_bin/mv" <<'EOF'
#!/bin/sh
case "${3:-}" in
    */cerulion)
        printf '%s\n' "$$" > "$CERULION_SELF_TEST_SIGNAL_CHILD_PID"
        : > "$CERULION_SELF_TEST_SIGNAL_READY"
        while [ ! -e "$CERULION_SELF_TEST_SIGNAL_RELEASE" ]; do
            sleep 1 &
            signal_sleep_pid=$!
            printf '%s\n' "$signal_sleep_pid" >> "$CERULION_SELF_TEST_SIGNAL_CHILD_PID"
            wait "$signal_sleep_pid" || :
        done
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_MV" "$@"
EOF
    cat > "$signal_bin/launch" <<'EOF'
#!/bin/sh
trap - HUP INT TERM
if [ -n "${CERULION_SELF_TEST_PERL:-}" ]; then
    exec "$CERULION_SELF_TEST_PERL" -e \
        '$SIG{HUP} = "DEFAULT"; $SIG{INT} = "DEFAULT"; $SIG{TERM} = "DEFAULT"; exec @ARGV' "$@"
fi
exec "$@"
EOF
    chmod +x "$signal_bin/mv"
    chmod +x "$signal_bin/launch"
    signal_previous_path=$PATH
    for signal in HUP INT TERM; do
        signal_dir="$owner_test_dir/signal-$signal"
        signal_install_dir="$signal_dir/install"
        signal_ready="$signal_dir/ready"
        signal_release="$signal_dir/release"
        signal_child_pid="$signal_dir/child.pid"
        mkdir -p "$signal_dir" "$signal_install_dir"
        rm -f "$signal_child_pid"
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            printf '%s\n' "old-$binary" > "$signal_install_dir/$binary"
        done
        PATH="$signal_bin:$signal_previous_path"
        export PATH
        export CERULION_SELF_TEST_REAL_MV="$signal_real_mv"
        export CERULION_SELF_TEST_PERL="$signal_perl"
        export CERULION_SELF_TEST_SIGNAL_READY="$signal_ready"
        export CERULION_SELF_TEST_SIGNAL_RELEASE="$signal_release"
        export CERULION_SELF_TEST_SIGNAL_CHILD_PID="$signal_child_pid"
        if [ "$signal" = INT ] && [ -z "$signal_perl" ]; then
            printf '%s\n' \
                "install.sh self-test: skipping INT signal arm because perl is unavailable to reset inherited signal dispositions" >&2
            continue
        fi
        "$signal_bin/launch" "$0" --version v0.1.0 \
            --dir "$signal_install_dir" \
            --base-url "file://$signal_fixture_dir" \
            >"$signal_dir/output" 2>"$signal_dir/error" &
        signal_pid=$!
        signal_ready_seen=0
        signal_attempt=0
        while [ "$signal_attempt" -lt 100 ]; do
            if [ -e "$signal_ready" ]; then
                signal_ready_seen=1
                break
            fi
            if ! kill -0 "$signal_pid" 2>/dev/null; then
                break
            fi
            signal_attempt=$((signal_attempt + 1))
            sleep 1
        done
        [ "$signal_ready_seen" -eq 1 ] ||
            die "self-test: $signal install did not reach its in-progress state"
        # The stub writes its own pid as the first line of the pid file before
        # it creates the ready file, so that line names the held child here.
        # It is read before the signal is sent: the install's rollback moves
        # the old `cerulion` back through the same stub, and that run rewrites
        # the file with its own pid.
        signal_held_pid=$(sed -n 1p "$signal_child_pid")
        case "$signal_held_pid" in
        '' | *[!0-9]*)
            die "self-test: $signal install recorded no held child pid"
            ;;
        esac
        kill "-$signal" "$signal_pid"
        # The install acts on the signal by terminating its foreground child,
        # the held stub. Wait for that child to end, up to the same ceiling as
        # the ready wait, instead of releasing the hold after a fixed delay.
        # The release is needed either way, because the rollback's `mv` also
        # holds on the stub. `is_running_pid` reads the process state, so a
        # reaped or zombie child counts as ended.
        signal_attempt=0
        while [ "$signal_attempt" -lt 100 ] && is_running_pid "$signal_held_pid"; do
            signal_attempt=$((signal_attempt + 1))
            sleep 1
        done
        signal_acted=1
        is_running_pid "$signal_held_pid" && signal_acted=0
        : > "$signal_release"
        if [ "$signal_acted" -eq 0 ]; then
            wait "$signal_pid" || :
            printf '%s\n' "--- $signal install output" >&2
            cat "$signal_dir/output" "$signal_dir/error" >&2 2>/dev/null || :
            die "self-test: $signal install did not act on the signal within $signal_attempt s"
        fi
        if wait "$signal_pid"; then
            printf '%s\n' "--- $signal install output" >&2
            cat "$signal_dir/output" "$signal_dir/error" >&2 2>/dev/null || :
            die "self-test: $signal install unexpectedly succeeded"
        else
            signal_status=$?
        fi
        case "$signal" in
        HUP) signal_expected_status=129 ;;
        INT) signal_expected_status=130 ;;
        TERM) signal_expected_status=143 ;;
        esac
        if [ "$signal_status" -ne "$signal_expected_status" ]; then
            printf '%s\n' "--- $signal install output" >&2
            cat "$signal_dir/output" "$signal_dir/error" >&2 2>/dev/null || :
            die "self-test: $signal install returned status $signal_status, expected $signal_expected_status"
        fi
        if has_descendant "$signal_pid"; then
            die "self-test: $signal install left a descendant process running"
        fi
        [ -s "$signal_child_pid" ] ||
            die "self-test: $signal install did not record its foreground child"
        while IFS= read -r signal_child; do
            if is_running_pid "$signal_child"; then
                die "self-test: $signal install left a descendant process running"
            fi
        done < "$signal_child_pid"
        [ ! -e "$signal_install_dir/.cerulion-install.lock" ] ||
            die "self-test: $signal install stranded its lock"
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            [ "$(cat "$signal_install_dir/$binary")" = "old-$binary" ] ||
                die "self-test: $signal install did not restore old $binary bytes"
        done
        for leftover_path in "$signal_install_dir"/.cerulion-install.* \
            "$signal_install_dir"/.cerulion-install-lock.*; do
            [ -e "$leftover_path" ] ||
                continue
            die "self-test: $signal install left temporary files"
        done
    done
    signal_dir="$owner_test_dir/signal-double"
    signal_install_dir="$signal_dir/install"
    signal_ready="$signal_dir/ready"
    signal_release="$signal_dir/release"
    signal_child_pid="$signal_dir/child.pid"
    mkdir -p "$signal_dir" "$signal_install_dir"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        printf '%s\n' "old-$binary" > "$signal_install_dir/$binary"
    done
    PATH="$signal_bin:$signal_previous_path"
    export PATH
    export CERULION_SELF_TEST_SIGNAL_READY="$signal_ready"
    export CERULION_SELF_TEST_SIGNAL_RELEASE="$signal_release"
    export CERULION_SELF_TEST_SIGNAL_CHILD_PID="$signal_child_pid"
    "$signal_bin/launch" "$0" --version v0.1.0 \
        --dir "$signal_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$signal_dir/output" 2>"$signal_dir/error" &
    signal_pid=$!
    signal_ready_seen=0
    signal_attempt=0
    while [ "$signal_attempt" -lt 100 ]; do
        if [ -e "$signal_ready" ]; then
            signal_ready_seen=1
            break
        fi
        if ! kill -0 "$signal_pid" 2>/dev/null; then
            break
        fi
        signal_attempt=$((signal_attempt + 1))
        sleep 1
    done
    [ "$signal_ready_seen" -eq 1 ] ||
        die "self-test: double-signal install did not reach its in-progress state"
    kill -HUP "$signal_pid"
    kill -TERM "$signal_pid" 2>/dev/null || :
    sleep 1
    : > "$signal_release"
    wait "$signal_pid" || :
    if has_descendant "$signal_pid"; then
        die "self-test: double-signal install left a descendant process running"
    fi
    [ -s "$signal_child_pid" ] ||
        die "self-test: double-signal install did not record its foreground child"
    while IFS= read -r signal_child; do
        if is_running_pid "$signal_child"; then
            die "self-test: double-signal install left a descendant process running"
        fi
    done < "$signal_child_pid"
    [ ! -e "$signal_install_dir/.cerulion-install.lock" ] ||
        die "self-test: double-signal install stranded its lock"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ "$(cat "$signal_install_dir/$binary")" = "old-$binary" ] ||
            die "self-test: double-signal install did not restore old $binary bytes"
    done
    for leftover_path in "$signal_install_dir"/.cerulion-install.* \
        "$signal_install_dir"/.cerulion-install-lock.*; do
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: double-signal install left temporary files"
    done
    PATH=$signal_previous_path
    export PATH

    run_wsl_self_test_case() {
        wsl_case=$1
        wsl_case_osrelease=$2
        wsl_case_proc_version=$3
        wsl_case_install_dir="$owner_test_dir/wsl-$wsl_case-install"
        wsl_case_osrelease_path="$owner_test_dir/wsl-$wsl_case-osrelease"
        wsl_case_proc_version_path="$owner_test_dir/wsl-$wsl_case-proc-version"
        wsl_case_output="$owner_test_dir/wsl-$wsl_case-output"
        wsl_case_error="$owner_test_dir/wsl-$wsl_case-error"
        mkdir -p "$wsl_case_install_dir"
        printf '%s\n' "$wsl_case_osrelease" > "$wsl_case_osrelease_path"
        printf '%s\n' "$wsl_case_proc_version" > "$wsl_case_proc_version_path"
        if ! CERULION_WSL_OSRELEASE_PATH="$wsl_case_osrelease_path" \
            CERULION_WSL_PROC_VERSION_PATH="$wsl_case_proc_version_path" \
            CERULION_WSL_KERNEL_OS=Linux "$0" \
            --version v0.1.0 \
            --dir "$wsl_case_install_dir" \
            --base-url "file://$signal_fixture_dir" \
            >"$wsl_case_output" 2>"$wsl_case_error"; then
            die "self-test: WSL $wsl_case warning arm failed to install"
        fi
        grep -F 'warning: WSL2 is unverified and unsupported; proceeding with the Linux artifact' \
            "$wsl_case_error" >/dev/null ||
            die "self-test: WSL $wsl_case warning was not emitted"
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            [ "$(cat "$wsl_case_install_dir/$binary")" = "new-$binary" ] ||
                die "self-test: WSL $wsl_case warning arm did not install $binary"
        done
    }
    run_wsl_self_test_case osrelease \
        'Linux version 6.1.0-microsoft-standard-WSL2' \
        'Linux version 6.1.0-generic'
    run_wsl_self_test_case proc-version \
        'Linux version 6.1.0-generic' \
        'Linux version 4.4.0-Microsoft'

    # The C toolchain note, on the archive shape that does not provision Rust,
    # which is also the shape that says least on its own. The probe is named
    # rather than assumed so both arms are reachable on a host that has a
    # linker and on one that does not.
    run_c_toolchain_self_test_case() {
        toolchain_case=$1
        toolchain_case_compiler=$2
        toolchain_case_os=$3
        toolchain_case_os_release=$4
        toolchain_case_expected=$5
        toolchain_case_xcode_select=$6
        toolchain_case_install_dir="$owner_test_dir/cc-$toolchain_case-install"
        toolchain_case_os_release_path="$owner_test_dir/cc-$toolchain_case-os-release"
        toolchain_case_output="$owner_test_dir/cc-$toolchain_case-output"
        toolchain_case_error="$owner_test_dir/cc-$toolchain_case-error"
        mkdir -p "$toolchain_case_install_dir"
        printf '%s\n' "$toolchain_case_os_release" > "$toolchain_case_os_release_path"
        if ! CERULION_C_COMPILER="$toolchain_case_compiler" \
            CERULION_TOOLCHAIN_KERNEL_OS="$toolchain_case_os" \
            CERULION_XCODE_SELECT="$toolchain_case_xcode_select" \
            CERULION_OS_RELEASE_PATH="$toolchain_case_os_release_path" "$0" \
            --version v0.1.0 \
            --dir "$toolchain_case_install_dir" \
            --base-url "file://$signal_fixture_dir" \
            >"$toolchain_case_output" 2>"$toolchain_case_error"; then
            cat "$toolchain_case_error" >&2
            die "self-test: C toolchain $toolchain_case arm failed to install"
        fi
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            [ "$(cat "$toolchain_case_install_dir/$binary")" = "new-$binary" ] ||
                die "self-test: C toolchain $toolchain_case arm did not install $binary"
        done
        if [ -z "$toolchain_case_expected" ]; then
            if grep -Fq 'NOTE: no C linker' "$toolchain_case_error"; then
                cat "$toolchain_case_error" >&2
                die "self-test: C toolchain $toolchain_case arm warned with a linker present"
            fi
            return 0
        fi
        grep -Fq 'NOTE: no C linker' "$toolchain_case_error" ||
            die "self-test: C toolchain $toolchain_case arm did not report the missing linker"
        grep -Fq "$toolchain_case_expected" "$toolchain_case_error" || {
            cat "$toolchain_case_error" >&2
            die "self-test: C toolchain $toolchain_case arm did not name its remedy"
        }
    }
    # `sh` stands in for a linker that is present: away from Darwin the
    # installer only asks whether the named command resolves on PATH.
    run_c_toolchain_self_test_case present sh Linux \
        'ID=ubuntu' \
        '' \
        cerulion-self-test-absent-xcode-select
    run_c_toolchain_self_test_case debian cerulion-self-test-absent-linker Linux \
        'ID=ubuntu' \
        'sudo apt-get install -y build-essential git' \
        cerulion-self-test-absent-xcode-select
    # The two Darwin arms carry the production shape: a compiler command that
    # RESOLVES, because every Mac ships one, with the developer directory as
    # the only difference between them. An arm that named an unresolvable
    # compiler would pass whether Darwin read PATH or the developer directory.
    run_c_toolchain_self_test_case macos sh Darwin \
        '' \
        'xcode-select --install' \
        cerulion-self-test-absent-xcode-select
    run_c_toolchain_self_test_case macos-tools-present cerulion-self-test-absent-linker Darwin \
        '' \
        '' \
        true
    run_c_toolchain_self_test_case other cerulion-self-test-absent-linker Linux \
        'ID=alpine' \
        'install your system C compiler and linker before building nodes' \
        cerulion-self-test-absent-xcode-select

    upgrade_install_dir="$owner_test_dir/upgrade-install"
    upgrade_output="$owner_test_dir/upgrade-output"
    upgrade_error="$owner_test_dir/upgrade-error"
    mkdir -p "$upgrade_install_dir"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        printf '%s\n' "old-$binary" > "$upgrade_install_dir/$binary"
    done
    if ! "$0" --version v0.1.0 \
        --dir "$upgrade_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$upgrade_output" 2>"$upgrade_error"; then
        die "self-test: existing installation upgrade failed"
    fi
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ "$(cat "$upgrade_install_dir/$binary")" = "new-$binary" ] ||
            die "self-test: upgrade did not install new $binary bytes"
    done
    for leftover_path in "$upgrade_install_dir"/.cerulion-install.* \
        "$upgrade_install_dir"/.cerulion-install-lock.*; do
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: successful upgrade left temporary files"
    done
    [ "$(cat "$upgrade_install_dir/.cerulion-provenance.json")" = \
        '{"method":"install.sh","version":"0.1.0"}' ] ||
        die "self-test: the install marker was not written"
    for leftover_path in "$upgrade_install_dir"/.cerulion-provenance.json.*; do
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: the install marker left a temporary file"
    done

    # The marker belongs to the install transaction. One shim per point of the
    # marker write blocks there so a TERM lands with the marker in that state:
    # its temporary file written, or the marker in place while the PATH setup
    # runs. The rollback must leave the directory as the run found it. The
    # directory arms stand in for another writer that puts a directory where
    # the marker goes while the installer holds its temporary file.
    marker_bin="$owner_test_dir/marker-bin"
    mkdir -p "$marker_bin"
    marker_real_chmod=$(command -v chmod)
    marker_real_mkdir=$(command -v mkdir)
    marker_real_mv=$(command -v mv)
    marker_previous_content='{"method":"install.sh","version":"0.0.9"}'
    cat > "$marker_bin/block" <<'EOF'
printf '%s\n' "$$" > "$CERULION_SELF_TEST_MARKER_CHILD_PID"
: > "$CERULION_SELF_TEST_MARKER_READY"
while [ ! -e "$CERULION_SELF_TEST_MARKER_RELEASE" ]; do
    sleep 1 &
    marker_sleep_pid=$!
    printf '%s\n' "$marker_sleep_pid" >> "$CERULION_SELF_TEST_MARKER_CHILD_PID"
    wait "$marker_sleep_pid" || :
done
EOF
    cat > "$marker_bin/chmod" <<'EOF'
#!/bin/sh
# Blocks on the marker's temporary file: a signal here lands before its move.
case "${CERULION_SELF_TEST_MARKER_MODE:-}:${2:-}" in
    temporary:*/.cerulion-provenance.json.*)
        . "$CERULION_SELF_TEST_MARKER_BLOCK"
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_CHMOD" "$@"
EOF
    cat > "$marker_bin/mv" <<'EOF'
#!/bin/sh
# Acts on the marker's move only; the binaries' moves pass straight through.
case "${CERULION_SELF_TEST_MARKER_MODE:-}:${3:-}" in
    directory:*/.cerulion-provenance.json)
        rm -f "$3"
        "$CERULION_SELF_TEST_REAL_MKDIR" "$3" || exit 1
        ;;
    directory-at-rollback:*/.cerulion-provenance.json)
        . "$CERULION_SELF_TEST_MARKER_BLOCK"
        "$CERULION_SELF_TEST_REAL_MV" "$@" || exit 1
        rm -f "$3"
        "$CERULION_SELF_TEST_REAL_MKDIR" "$3" || exit 1
        exit 0
        ;;
    link:*/.cerulion-provenance.json)
        # A link to a directory in the marker's place at the move: the file
        # lands inside the target. The link is then pointed at a directory
        # holding an unrelated, empty file of the moved file's name, which a
        # cleanup that followed the link would delete.
        rm -f "$3"
        "$CERULION_SELF_TEST_REAL_MKDIR" "${3%/*}/marker-link-target" \
            "${3%/*}/marker-link-decoy" || exit 1
        ln -s "${3%/*}/marker-link-target" "$3" || exit 1
        "$CERULION_SELF_TEST_REAL_MV" "$@" || exit 1
        : > "${3%/*}/marker-link-decoy/${2##*/}" || exit 1
        rm -f "$3"
        ln -s "${3%/*}/marker-link-decoy" "$3" || exit 1
        exit 0
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_MV" "$@"
EOF
    cat > "$marker_bin/mkdir" <<'EOF'
#!/bin/sh
# Blocks on the PATH setup's first step: the marker is in place and the
# install has not finished.
case "${CERULION_SELF_TEST_MARKER_MODE:-}:${2:-}" in
    path-setup:*/.cerulion)
        . "$CERULION_SELF_TEST_MARKER_BLOCK"
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_MKDIR" "$@"
EOF
    chmod +x "$marker_bin/chmod" "$marker_bin/mv" "$marker_bin/mkdir"
    # run_marker_case <name> <mode> <previous marker or ''> <signal or ''>:
    # installs over three old binaries with the shims on PATH and leaves the
    # exit status in marker_case_status and the run's files under
    # marker_case_install, marker_case_output and marker_case_error.
    run_marker_case() {
        marker_case=$1
        marker_case_mode=$2
        marker_case_previous=$3
        marker_case_signal=$4
        marker_case_dir="$owner_test_dir/marker-$marker_case"
        marker_case_install="$marker_case_dir/install"
        marker_case_home="$marker_case_dir/home"
        marker_case_output="$marker_case_dir/output"
        marker_case_error="$marker_case_dir/error"
        marker_case_ready="$marker_case_dir/ready"
        marker_case_release="$marker_case_dir/release"
        marker_case_child_pid="$marker_case_dir/child.pid"
        mkdir -p "$marker_case_install" "$marker_case_home"
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            printf '%s\n' "old-$binary" > "$marker_case_install/$binary"
        done
        if [ -n "$marker_case_previous" ]; then
            printf '%s\n' "$marker_case_previous" > \
                "$marker_case_install/.cerulion-provenance.json"
        fi
        "$signal_bin/launch" env -u CERULION_HOME -u CERULION_INSTALL_DIR \
            -u CERULION_NO_MODIFY_PATH \
            PATH="$marker_bin:$PATH" \
            HOME="$marker_case_home" \
            ZDOTDIR="$marker_case_home" \
            XDG_CONFIG_HOME="$marker_case_home/.config" \
            CERULION_SELF_TEST_MARKER_MODE="$marker_case_mode" \
            CERULION_SELF_TEST_MARKER_BLOCK="$marker_bin/block" \
            CERULION_SELF_TEST_MARKER_READY="$marker_case_ready" \
            CERULION_SELF_TEST_MARKER_RELEASE="$marker_case_release" \
            CERULION_SELF_TEST_MARKER_CHILD_PID="$marker_case_child_pid" \
            CERULION_SELF_TEST_REAL_CHMOD="$marker_real_chmod" \
            CERULION_SELF_TEST_REAL_MKDIR="$marker_real_mkdir" \
            CERULION_SELF_TEST_REAL_MV="$marker_real_mv" \
            "$0" --version v0.1.0 \
            --dir "$marker_case_install" \
            --base-url "file://$signal_fixture_dir" \
            >"$marker_case_output" 2>"$marker_case_error" &
        marker_case_pid=$!
        if [ -n "$marker_case_signal" ]; then
            marker_case_ready_seen=0
            marker_case_attempt=0
            while [ "$marker_case_attempt" -lt 100 ]; do
                if [ -e "$marker_case_ready" ]; then
                    marker_case_ready_seen=1
                    break
                fi
                if ! kill -0 "$marker_case_pid" 2>/dev/null; then
                    break
                fi
                marker_case_attempt=$((marker_case_attempt + 1))
                sleep 1
            done
            [ "$marker_case_ready_seen" -eq 1 ] ||
                die "self-test: marker $marker_case install did not reach its in-progress state"
            kill "-$marker_case_signal" "$marker_case_pid"
            sleep 1
            : > "$marker_case_release"
        fi
        if wait "$marker_case_pid"; then
            marker_case_status=0
        else
            marker_case_status=$?
        fi
        if [ -n "$marker_case_signal" ]; then
            if has_descendant "$marker_case_pid"; then
                die "self-test: marker $marker_case install left a descendant process running"
            fi
            [ -s "$marker_case_child_pid" ] ||
                die "self-test: marker $marker_case install did not record its blocked child"
            while IFS= read -r marker_case_child; do
                if is_running_pid "$marker_case_child"; then
                    die "self-test: marker $marker_case install left a descendant process running"
                fi
            done < "$marker_case_child_pid"
        fi
        [ ! -e "$marker_case_install/.cerulion-install.lock" ] ||
            die "self-test: marker $marker_case install stranded its lock"
    }
    # Every binary carries its previous bytes again after a rolled back run.
    assert_marker_case_rolled_back() {
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            [ "$(cat "$marker_case_install/$binary")" = "old-$binary" ] ||
                die "self-test: marker $marker_case install did not restore old $binary bytes"
        done
    }
    assert_marker_case_no_leftovers() {
        for leftover_path in "$marker_case_install"/.cerulion-install.* \
            "$marker_case_install"/.cerulion-install-lock.* \
            "$marker_case_install"/.cerulion-provenance.json.*; do
            [ -e "$leftover_path" ] ||
                continue
            die "self-test: marker $marker_case install left temporary files"
        done
    }

    # A signal while the temporary file exists: the rollback removes it and
    # nothing of the marker remains.
    run_marker_case temporary temporary '' TERM
    [ "$marker_case_status" -eq 143 ] ||
        die "self-test: marker temporary install returned status $marker_case_status, expected 143"
    assert_marker_case_rolled_back
    assert_marker_case_no_leftovers
    [ ! -e "$marker_case_install/.cerulion-provenance.json" ] ||
        die "self-test: marker temporary install left the marker behind"

    # A signal after the marker is in place, during the PATH setup: a first
    # install removes the marker, an upgrade restores the previous one, so a
    # restored binary never reports this run.
    run_marker_case path-setup path-setup '' TERM
    [ "$marker_case_status" -eq 143 ] ||
        die "self-test: marker path-setup install returned status $marker_case_status, expected 143"
    assert_marker_case_rolled_back
    assert_marker_case_no_leftovers
    [ ! -e "$marker_case_install/.cerulion-provenance.json" ] ||
        die "self-test: marker path-setup install left the marker behind"
    run_marker_case path-setup-upgrade path-setup "$marker_previous_content" TERM
    [ "$marker_case_status" -eq 143 ] ||
        die "self-test: marker path-setup-upgrade install returned status $marker_case_status, expected 143"
    assert_marker_case_rolled_back
    assert_marker_case_no_leftovers
    [ "$(cat "$marker_case_install/.cerulion-provenance.json")" = "$marker_previous_content" ] ||
        die "self-test: marker path-setup-upgrade install did not restore the previous marker"

    # A directory in the marker's place at the move: the install succeeds, the
    # directory is left alone and emptied of the marker, and the run warns.
    run_marker_case directory directory '' ''
    [ "$marker_case_status" -eq 0 ] ||
        die "self-test: marker directory install returned status $marker_case_status, expected 0"
    assert_marker_case_no_leftovers
    [ -d "$marker_case_install/.cerulion-provenance.json" ] ||
        die "self-test: marker directory install replaced the directory"
    [ -z "$(ls -A "$marker_case_install/.cerulion-provenance.json")" ] ||
        die "self-test: marker directory install left the marker inside the directory"
    grep -Fq 'warning: could not write the install marker in' "$marker_case_error" ||
        die "self-test: marker directory install did not warn"
    # The same with a previous marker: it is kept beside the binaries under
    # the temporary name, and the warning names it.
    run_marker_case directory-upgrade directory "$marker_previous_content" ''
    [ "$marker_case_status" -eq 0 ] ||
        die "self-test: marker directory-upgrade install returned status $marker_case_status, expected 0"
    [ -d "$marker_case_install/.cerulion-provenance.json" ] ||
        die "self-test: marker directory-upgrade install replaced the directory"
    [ -z "$(ls -A "$marker_case_install/.cerulion-provenance.json")" ] ||
        die "self-test: marker directory-upgrade install left the marker inside the directory"
    marker_kept_count=0
    for marker_kept_path in "$marker_case_install"/.cerulion-provenance.json.*; do
        [ -f "$marker_kept_path" ] ||
            continue
        marker_kept_count=$((marker_kept_count + 1))
        [ "$(cat "$marker_kept_path")" = "$marker_previous_content" ] ||
            die "self-test: marker directory-upgrade install kept the wrong previous marker"
        grep -Fq "the previous marker is kept as $marker_kept_path" "$marker_case_error" ||
            die "self-test: marker directory-upgrade install did not name the kept marker"
    done
    [ "$marker_kept_count" -eq 1 ] ||
        die "self-test: marker directory-upgrade install kept $marker_kept_count previous markers, expected 1"

    # A link to a directory in the marker's place at the move: the install
    # succeeds and warns, the moved file stays where the link sent it, and
    # the cleanup does not follow the link, so the unrelated file of the same
    # name behind it survives.
    run_marker_case link link '' ''
    [ "$marker_case_status" -eq 0 ] ||
        die "self-test: marker link install returned status $marker_case_status, expected 0"
    assert_marker_case_no_leftovers
    [ -L "$marker_case_install/.cerulion-provenance.json" ] ||
        die "self-test: marker link install replaced the link"
    grep -Fq 'warning: could not write the install marker in' "$marker_case_error" ||
        die "self-test: marker link install did not warn"
    marker_link_count=0
    for marker_link_path in "$marker_case_install"/marker-link-decoy/.cerulion-provenance.json.*; do
        [ -f "$marker_link_path" ] ||
            continue
        marker_link_count=$((marker_link_count + 1))
        [ ! -s "$marker_link_path" ] ||
            die "self-test: marker link install moved the marker into the decoy"
    done
    [ "$marker_link_count" -eq 1 ] ||
        die "self-test: marker link install followed the link and removed the unrelated file"
    marker_link_count=0
    for marker_link_path in "$marker_case_install"/marker-link-target/.cerulion-provenance.json.*; do
        [ -f "$marker_link_path" ] ||
            continue
        marker_link_count=$((marker_link_count + 1))
        grep -Fq '"method":"install.sh"' "$marker_link_path" ||
            die "self-test: marker link install left the wrong file behind the link"
    done
    [ "$marker_link_count" -eq 1 ] ||
        die "self-test: marker link install left $marker_link_count files behind the link, expected 1"

    # A directory in the marker's place when the rollback runs: the binaries
    # are restored, the previous marker stays in the retained transaction, and
    # the run reports what it could not restore.
    run_marker_case directory-at-rollback directory-at-rollback "$marker_previous_content" TERM
    [ "$marker_case_status" -eq 1 ] ||
        die "self-test: marker directory-at-rollback install returned status $marker_case_status, expected 1"
    assert_marker_case_rolled_back
    grep -Fq 'binary was not restored: .cerulion-provenance.json' "$marker_case_error" ||
        die "self-test: marker directory-at-rollback install did not report the marker"
    marker_retained_count=0
    for marker_retained_path in "$marker_case_install"/.cerulion-install.*; do
        [ -d "$marker_retained_path" ] ||
            continue
        marker_retained_count=$((marker_retained_count + 1))
        [ "$(cat "$marker_retained_path/backup/.cerulion-provenance.json")" = "$marker_previous_content" ] ||
            die "self-test: marker directory-at-rollback install lost the previous marker"
    done
    [ "$marker_retained_count" -eq 1 ] ||
        die "self-test: marker directory-at-rollback install retained $marker_retained_count transactions, expected 1"

    # An archive that carries the ROS 2 Jazzy rmw and the heap hook installs
    # both beside the CLI and says so; the library-less upgrade archive above
    # is the control that older releases and macOS archives still install
    # without a word about either.
    rmw_fixture_dir="$owner_test_dir/rmw-fixture"
    rmw_source_dir="$rmw_fixture_dir/v0.1.0"
    rmw_archive_root="$rmw_fixture_dir/$signal_archive_stem"
    rmw_install_dir="$owner_test_dir/rmw-install"
    rmw_output="$owner_test_dir/rmw-output"
    rmw_error="$owner_test_dir/rmw-error"
    mkdir -p "$rmw_source_dir" "$rmw_archive_root" "$rmw_install_dir"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd \
        librmw_cerulion.so libcerulion_heaphook.so; do
        printf '%s\n' "new-$binary" > "$rmw_archive_root/$binary"
    done
    printf '%s\n' 'license' > "$rmw_archive_root/LICENSE"
    tar -czf "$rmw_source_dir/$signal_archive_name" \
        -C "$rmw_fixture_dir" "$signal_archive_stem"
    if ! rmw_checksum=$(sha256_digest "$rmw_source_dir/$signal_archive_name"); then
        die "neither sha256sum nor shasum is available; self-test cannot run without a checksum tool"
    fi
    printf '%s\n' "$rmw_checksum" > "$rmw_source_dir/$signal_archive_name.sha256"
    if ! "$0" --version v0.1.0 \
        --dir "$rmw_install_dir" \
        --base-url "file://$rmw_fixture_dir" \
        >"$rmw_output" 2>"$rmw_error"; then
        cat "$rmw_error" >&2
        die "self-test: install of an archive carrying the rmw library failed"
    fi
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd \
        librmw_cerulion.so libcerulion_heaphook.so; do
        [ "$(cat "$rmw_install_dir/$binary")" = "new-$binary" ] ||
            die "self-test: rmw archive install did not place new $binary bytes"
    done
    for library in librmw_cerulion.so libcerulion_heaphook.so; do
        grep -Fq "$library" "$rmw_output" ||
            die "self-test: rmw archive install did not report $library"
        if grep -Fq "$library" "$upgrade_output"; then
            die "self-test: library-less archive install reported $library"
        fi
        [ ! -e "$upgrade_install_dir/$library" ] ||
            die "self-test: library-less archive install produced $library"
    done

    # The agent harness tree. An archive that carries harness/ installs it
    # beside the CLI with its bytes and its executable bit, records it in the
    # marker and says so; a second install replaces the tree whole; a failure
    # or a TERM after the binaries moved in puts the previous binaries and tree
    # back; a directory that appears at the name during the install keeps its
    # contents; an archive without harness/ removes a recorded tree and leaves
    # any other alone; a tree the marker does not record, a link or a file at
    # the name, and an archive whose tree is not a plain tree, are refused
    # before Rust is provisioned and before anything changes; --uninstall
    # removes a recorded tree only, and keeps the marker while the tree stays.
    # The library-less upgrade archive above is the control: it carries no
    # harness/, installs none and says nothing about one.
    harness_root="$owner_test_dir/harness"
    mkdir -p "$harness_root"
    harness_archive() {
        harness_fixture="$harness_root/fixture-$1"
        harness_stage="$harness_fixture/$signal_archive_stem"
        mkdir -p "$harness_fixture/v0.1.0" "$harness_stage"
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            printf '%s\n' "$1-$binary" > "$harness_stage/$binary"
        done
        printf '%s\n' 'license' > "$harness_stage/LICENSE"
        case "$1" in
            first|second|link|nested|loose)
                mkdir -p "$harness_stage/harness/sim"
                printf '%s\n' "$1 readme" > "$harness_stage/harness/README.md"
                printf '%s\n' '#!/bin/sh' > "$harness_stage/harness/sim/run.sh"
                chmod 0644 "$harness_stage/harness/README.md"
                chmod 0755 "$harness_stage/harness/sim/run.sh"
                ;;
            file)
                printf '%s\n' 'not a tree' > "$harness_stage/harness"
                ;;
            toplink)
                mkdir -p "$harness_stage/elsewhere"
                ln -s elsewhere "$harness_stage/harness"
                ;;
        esac
        if [ "$1" = first ]; then
            printf '%s\n' 'first only' > "$harness_stage/harness/sim/first-only.txt"
        fi
        case "$1" in
            first|link|file|toplink)
                # A Rust setup helper that leaves a sentinel, so an arm can
                # tell whether the install reached provisioning.
                cat > "$harness_stage/install_rust.sh" <<'RUST_EOF'
#!/bin/sh
[ -z "${CERULION_SELF_TEST_RUST_SENTINEL:-}" ] || : > "$CERULION_SELF_TEST_RUST_SENTINEL"
exit 0
RUST_EOF
                ;;
        esac
        if [ "$1" = loose ]; then
            # A tree any user could write, as an archive made under umask 000
            # carries it.
            chmod 0777 "$harness_stage/harness" "$harness_stage/harness/sim" \
                "$harness_stage/harness/sim/run.sh"
            chmod 0666 "$harness_stage/harness/README.md"
        fi
        if [ "$1" = nested ]; then
            # The archive's own tree holds a harness/ entry, which no
            # destination check may take for a move nested into another tree.
            mkdir -p "$harness_stage/harness/harness"
            printf '%s\n' 'inner' > "$harness_stage/harness/harness/inner.txt"
        fi
        if [ "$1" = link ]; then
            ln -s README.md "$harness_stage/harness/link"
        fi
        tar -czf "$harness_fixture/v0.1.0/$signal_archive_name" \
            -C "$harness_fixture" "$signal_archive_stem"
        harness_checksum=$(sha256_digest "$harness_fixture/v0.1.0/$signal_archive_name") ||
            die "self-test: could not checksum the $1 harness archive"
        printf '%s\n' "$harness_checksum" > "$harness_fixture/v0.1.0/$signal_archive_name.sha256"
    }
    harness_install() {
        "$0" --version v0.1.0 --dir "$2" --base-url "file://$harness_root/fixture-$1" \
            >"$harness_root/$3-output" 2>"$harness_root/$3-error"
    }
    harness_assert_clean() {
        for harness_leftover in "$1"/.cerulion-install.*; do
            [ -e "$harness_leftover" ] ||
                continue
            die "self-test: $2: left $harness_leftover behind"
        done
    }
    harness_assert_tree() {
        [ "$(cat "$1/harness/README.md" 2>/dev/null)" = "$2 readme" ] ||
            die "self-test: $3: harness/README.md does not hold the $2 bytes"
        [ -x "$1/harness/sim/run.sh" ] ||
            die "self-test: $3: harness/sim/run.sh lost its executable bit"
        if [ "$2" = first ]; then
            [ -f "$1/harness/sim/first-only.txt" ] ||
                die "self-test: $3: the first harness tree is incomplete"
        elif [ -e "$1/harness/sim/first-only.txt" ]; then
            die "self-test: $3: a file of the replaced harness tree survived"
        fi
        if [ -e "$1/harness/harness" ]; then
            die "self-test: $3: the harness tree was moved inside another"
        fi
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            [ "$(cat "$1/$binary")" = "$2-$binary" ] ||
                die "self-test: $3: $binary does not hold the $2 bytes"
        done
        harness_assert_clean "$1" "$3"
    }
    # An install that must be refused before anything changes: the named
    # diagnostic, no binary, and the destination's own harness entry as it was.
    harness_assert_refused() {
        CERULION_SELF_TEST_RUST_SENTINEL="$harness_root/$3-rust"
        export CERULION_SELF_TEST_RUST_SENTINEL
        if harness_install "$1" "$2" "$3"; then
            die "self-test: $3: the install was not refused"
        fi
        unset CERULION_SELF_TEST_RUST_SENTINEL
        if [ -e "$harness_root/$3-rust" ]; then
            die "self-test: $3: the install provisioned Rust before refusing"
        fi
        grep -Fq "$4" "$harness_root/$3-error" ||
            die "self-test: $3: the refusal had the wrong diagnostic: $(cat "$harness_root/$3-error")"
        if [ -e "$2/cerulion" ]; then
            die "self-test: $3: the refused install activated a binary"
        fi
        harness_assert_clean "$2" "$3"
    }
    for harness_shape in first second none link file toplink nested loose; do
        harness_archive "$harness_shape"
    done

    harness_dir="$harness_root/install"
    CERULION_SELF_TEST_RUST_SENTINEL="$harness_root/first-rust"
    export CERULION_SELF_TEST_RUST_SENTINEL
    harness_install first "$harness_dir" first ||
        die "self-test: install of an archive carrying harness/ failed: $(cat "$harness_root/first-error")"
    unset CERULION_SELF_TEST_RUST_SENTINEL
    [ -e "$harness_root/first-rust" ] ||
        die "self-test: the first harness install did not run the archive's Rust setup"
    harness_assert_tree "$harness_dir" first 'first harness install'
    grep -Fq 'The agent harness (harness/) is installed beside the CLI' "$harness_root/first-output" ||
        die "self-test: the harness install did not say where the harness went"
    grep -Fq '"harness":true' "$harness_dir/.cerulion-provenance.json" ||
        die "self-test: the install marker does not record the harness tree"
    if grep -Fq 'harness' "$upgrade_output"; then
        die "self-test: an archive without harness/ reported one"
    fi
    if [ -e "$upgrade_install_dir/harness" ] ||
        grep -Fq '"harness"' "$upgrade_install_dir/.cerulion-provenance.json"; then
        die "self-test: an archive without harness/ produced or recorded one"
    fi

    harness_install second "$harness_dir" second ||
        die "self-test: the harness upgrade failed: $(cat "$harness_root/second-error")"
    harness_assert_tree "$harness_dir" second 'harness upgrade'

    # An archive tree that holds harness/harness installs as it is.
    harness_install nested "$harness_root/nested-install" nested ||
        die "self-test: an archive tree holding harness/harness was refused: $(cat "$harness_root/nested-error")"
    [ "$(cat "$harness_root/nested-install/harness/harness/inner.txt")" = inner ] ||
        die "self-test: an archive tree holding harness/harness lost its inner tree"

    # Under umask 000, from an archive whose tree any user could write, the
    # installed tree and the directory the install creates carry no group or
    # other write: `cerulion rcp` takes the harness beside the CLI only when no
    # user but its owner can write either. The extracted archive is the
    # control that the fixture is that loose.
    harness_loose_control="$harness_root/loose-control"
    mkdir -p "$harness_loose_control"
    (umask 000 && tar -xzf "$harness_root/fixture-loose/v0.1.0/$signal_archive_name" \
        -C "$harness_loose_control")
    [ -n "$(find "$harness_loose_control" -perm -0002 -print)" ] ||
        die "self-test: the loose harness fixture extracts with no entry others can write"
    # The install directory and the two folders above it are all new, so
    # each must come out without group or other write.
    harness_loose_dir="$harness_root/loose-parent/nested/install"
    (umask 000 && harness_install loose "$harness_loose_dir" loose) ||
        die "self-test: the install of a loose harness tree failed: $(cat "$harness_root/loose-error")"
    for harness_loose_new in "$harness_root/loose-parent" "$harness_root/loose-parent/nested" \
        "$harness_loose_dir"; do
        if [ -n "$(find "$harness_loose_new" -prune \( -perm -0020 -o -perm -0002 \) -print)" ]; then
            die "self-test: $harness_loose_new, created under umask 000, is writable by group or others"
        fi
    done
    harness_loose_writable=$(find "$harness_loose_dir/harness" \( -perm -0020 -o -perm -0002 \) -print)
    [ -z "$harness_loose_writable" ] ||
        die "self-test: group or others can write the installed $harness_loose_writable"
    [ -x "$harness_loose_dir/harness/sim/run.sh" ] ||
        die "self-test: the loose harness install dropped an executable bit"
    # An install directory others can already write is left as it is and named.
    harness_open_dir="$harness_root/open-install"
    mkdir -p "$harness_open_dir"
    chmod 0777 "$harness_open_dir"
    harness_install first "$harness_open_dir" open ||
        die "self-test: the install into a directory others can write failed: $(cat "$harness_root/open-error")"
    grep -Fq "every user can write $harness_open_dir, so cerulion rcp will not use the harness installed there; run chmod o-w $harness_open_dir to use it" \
        "$harness_root/open-error" ||
        die "self-test: the install did not name a directory others can write: $(cat "$harness_root/open-error")"
    chmod 0755 "$harness_open_dir"
    # A sticky one, such as /tmp, is named too, with no chmod to offer.
    harness_sticky_dir="$harness_root/sticky-install"
    mkdir -p "$harness_sticky_dir"
    chmod 1777 "$harness_sticky_dir"
    harness_install first "$harness_sticky_dir" sticky ||
        die "self-test: the install into a sticky directory every user can write failed: $(cat "$harness_root/sticky-error")"
    grep -Fq "every user can write $harness_sticky_dir, so cerulion rcp will not use the harness installed there" \
        "$harness_root/sticky-error" ||
        die "self-test: the install did not name a sticky directory every user can write: $(cat "$harness_root/sticky-error")"
    if grep -Fq 'chmod o-w' "$harness_root/sticky-error"; then
        die "self-test: the install offered a chmod for a sticky directory: $(cat "$harness_root/sticky-error")"
    fi
    chmod 0755 "$harness_sticky_dir"
    # A --dir that is a link to a directory only its owner can write is read
    # through the link: the link's own mode, which Linux reports as 0777,
    # names nothing.
    harness_link_target="$harness_root/link-target-install"
    mkdir -p "$harness_link_target"
    chmod 0755 "$harness_link_target"
    ln -s "$harness_link_target" "$harness_root/link-dir-install"
    harness_install first "$harness_root/link-dir-install" link-dir ||
        die "self-test: the install through a linked --dir failed: $(cat "$harness_root/link-dir-error")"
    if grep -Fq 'so cerulion rcp will not use the harness installed there' "$harness_root/link-dir-error"; then
        die "self-test: a linked --dir only its owner can write was named as one every user can write"
    fi
    # A --dir whose path climbs out of a new folder with `..` reaches a folder
    # that already exists; the install creates the rest and leaves that
    # folder's mode as it found it, even one every user can write.
    harness_dotdot_home="$harness_root/dotdot-home"
    mkdir -p "$harness_dotdot_home"
    chmod 0777 "$harness_dotdot_home"
    (umask 000 && harness_install first "$harness_dotdot_home/missing/../made" dotdot) ||
        die "self-test: the install through a --dir with .. failed: $(cat "$harness_root/dotdot-error")"
    [ -n "$(find "$harness_dotdot_home" -prune -perm -0777 -print)" ] ||
        die "self-test: the install changed the mode of an existing folder its --dir reaches with .."
    for harness_dotdot_new in "$harness_dotdot_home/missing" "$harness_dotdot_home/made"; do
        if [ -n "$(find "$harness_dotdot_new" -prune \( -perm -0020 -o -perm -0002 \) -print)" ]; then
            die "self-test: $harness_dotdot_new, created under umask 000, is writable by group or others"
        fi
    done
    chmod 0755 "$harness_dotdot_home"

    # The move of the staged tree fails, before it moves and after it, and a
    # TERM arrives just after it: each rolls the binaries and the previous
    # tree back.
    harness_fault_bin="$harness_root/fault-bin"
    mkdir -p "$harness_fault_bin"
    cat > "$harness_fault_bin/mv" <<'MV_EOF'
#!/bin/sh
harness_dest=
for harness_arg in "$@"; do
    harness_dest=$harness_arg
done
for harness_arg in "$@"; do
    case "${CERULION_SELF_TEST_HARNESS_FAULT:-}:$harness_arg" in
        before:*/staged/harness)
            exit 1
            ;;
        after:*/staged/harness)
            "$CERULION_SELF_TEST_REAL_MV" "$@" || exit 1
            exit 1
            ;;
        term:*/staged/harness)
            "$CERULION_SELF_TEST_REAL_MV" "$@" || exit 1
            kill -TERM "$PPID"
            sleep 5
            exit 0
            ;;
        appear:*/staged/harness)
            mkdir "$harness_dest" && printf '%s\n' mine > "$harness_dest/notes.txt"
            exec "$CERULION_SELF_TEST_REAL_MV" "$@"
            ;;
        early:*/staged/cerulion-remoted)
            "$CERULION_SELF_TEST_REAL_MV" "$@" || exit 1
            mkdir "${harness_dest%/*}/harness" &&
                printf '%s\n' mine > "${harness_dest%/*}/harness/notes.txt"
            exit 0
            ;;
        backuprace:*/backup/harness|backupracekeep:*/backup/harness)
            "$CERULION_SELF_TEST_REAL_MV" "$@" || exit 1
            mkdir "$1" && printf '%s\n' mine > "$1/notes.txt"
            exit 0
            ;;
        backupracekeep:*/.cerulion-provenance.json.*)
            exit 1
            ;;
        vanish:*/staged/harness)
            "$CERULION_SELF_TEST_REAL_MV" "$@" || exit 1
            "$CERULION_SELF_TEST_REAL_MV" "$harness_dest" "${harness_dest%/*}/moved-away" || exit 1
            exit 1
            ;;
    esac
done
exec "$CERULION_SELF_TEST_REAL_MV" "$@"
MV_EOF
    chmod +x "$harness_fault_bin/mv"
    CERULION_SELF_TEST_REAL_MV=$(command -v mv)
    export CERULION_SELF_TEST_REAL_MV
    harness_previous_path=$PATH
    # Run one install with a fault mode armed; leaves its exit status in
    # harness_status.
    harness_faulted_install() {
        CERULION_SELF_TEST_HARNESS_FAULT=$1
        export CERULION_SELF_TEST_HARNESS_FAULT
        PATH="$harness_fault_bin:$harness_previous_path"
        export PATH
        harness_status=0
        harness_install "$2" "$3" "$4" || harness_status=$?
        PATH=$harness_previous_path
        export PATH
        unset CERULION_SELF_TEST_HARNESS_FAULT
    }
    for harness_fault in before after term; do
        harness_fault_dir="$harness_root/fault-$harness_fault-install"
        harness_install first "$harness_fault_dir" "fault-$harness_fault-first" ||
            die "self-test: the harness $harness_fault rollback setup failed"
        harness_faulted_install "$harness_fault" second "$harness_fault_dir" "fault-$harness_fault"
        if [ "$harness_status" -eq 0 ]; then
            die "self-test: a harness move that failed ($harness_fault) did not fail the install"
        fi
        if [ "$harness_fault" = term ]; then
            [ "$harness_status" -eq 143 ] ||
                die "self-test: a TERM after the harness move exited $harness_status, expected 143"
            if grep -Fq 'could not activate harness' "$harness_root/fault-term-error"; then
                die "self-test: the TERM arm failed the move instead of signalling after it"
            fi
        else
            grep -Fq 'could not activate harness' "$harness_root/fault-$harness_fault-error" ||
                die "self-test: the failed harness move ($harness_fault) was not reported: $(cat "$harness_root/fault-$harness_fault-error")"
        fi
        harness_assert_tree "$harness_fault_dir" first "harness $harness_fault rollback"
    done

    # A directory that appears at the name keeps its contents: just before the
    # move of an archive tree that holds harness/harness (a plain mv nests the
    # tree inside it, GNU mv -T refuses it), and before the destination is
    # checked again after the binaries moved in. Both installs fail and leave
    # no binary in their fresh directories.
    for harness_fault in appear early; do
        harness_race_dir="$harness_root/race-$harness_fault-install"
        harness_shape=nested
        [ "$harness_fault" = appear ] || harness_shape=first
        harness_faulted_install "$harness_fault" "$harness_shape" "$harness_race_dir" "race-$harness_fault"
        if [ "$harness_status" -eq 0 ]; then
            die "self-test: a harness/ that appeared during the install ($harness_fault) did not fail it"
        fi
        # A directory there before the move meets the check made just before
        # it; one the move itself meets fails it (GNU mv -T) or is found by
        # the tree's identity (a plain mv).
        harness_race_message='could not activate harness'
        [ "$harness_fault" = appear ] ||
            harness_race_message="could not activate harness: $harness_race_dir/harness appeared during the install"
        grep -Fq "$harness_race_message" "$harness_root/race-$harness_fault-error" ||
            die "self-test: the harness/ that appeared ($harness_fault) was not reported: $(cat "$harness_root/race-$harness_fault-error")"
        [ "$(cat "$harness_race_dir/harness/notes.txt")" = mine ] ||
            die "self-test: the install removed or changed a harness/ that appeared ($harness_fault)"
        if [ -e "$harness_race_dir/harness/harness" ] || [ -e "$harness_race_dir/harness/README.md" ]; then
            die "self-test: the install left its tree inside a harness/ that appeared ($harness_fault)"
        fi
        if [ -e "$harness_race_dir/cerulion" ]; then
            die "self-test: the failed install ($harness_fault) left a binary behind"
        fi
        harness_assert_clean "$harness_race_dir" "race-$harness_fault"
    done
    # A directory that takes the name right after the recorded tree moved to
    # the backup stops the install, and the rollback keeps the backup in the
    # transaction rather than move it over that directory.
    harness_race_dir="$harness_root/race-backup-install"
    harness_install first "$harness_race_dir" race-backup-first ||
        die "self-test: the harness backup race setup failed"
    harness_faulted_install backuprace second "$harness_race_dir" race-backup
    [ "$harness_status" -ne 0 ] ||
        die "self-test: a harness/ that took the name after the backup did not fail the install"
    grep -Fq "the harness tree was not restored: $harness_race_dir/harness" "$harness_root/race-backup-error" ||
        die "self-test: the unrestorable harness tree was not reported: $(cat "$harness_root/race-backup-error")"
    [ "$(cat "$harness_race_dir/harness/notes.txt")" = mine ] ||
        die "self-test: the rollback changed a harness/ that took the name after the backup"
    [ "$(cat "$harness_race_dir/cerulion")" = first-cerulion ] ||
        die "self-test: the harness backup race did not roll the binaries back"
    harness_kept=0
    for harness_retained in "$harness_race_dir"/.cerulion-install.*; do
        [ -d "$harness_retained" ] || continue
        [ "$(cat "$harness_retained/backup/harness/README.md")" = 'first readme' ] ||
            die "self-test: the retained transaction does not hold the previous harness tree"
        harness_kept=$((harness_kept + 1))
    done
    [ "$harness_kept" -eq 1 ] ||
        die "self-test: the harness backup race retained $harness_kept transactions, expected 1"
    if grep -Fq '"harness":true' "$harness_race_dir/.cerulion-provenance.json"; then
        die "self-test: the marker still records a harness tree after the backup race"
    fi
    grep -Fq '"method":"install.sh"' "$harness_race_dir/.cerulion-provenance.json" ||
        die "self-test: the backup race rollback lost the install marker"
    if harness_install second "$harness_race_dir" race-backup-again; then
        die "self-test: the install after the backup race replaced the harness/ that took the name"
    fi
    grep -Fq "installation destination $harness_race_dir/harness was not installed by this installer" \
        "$harness_root/race-backup-again-error" ||
        die "self-test: the install after the backup race had the wrong diagnostic: $(cat "$harness_root/race-backup-again-error")"
    [ "$(cat "$harness_race_dir/harness/notes.txt")" = mine ] ||
        die "self-test: the install after the backup race changed the harness/ that took the name"
    # A staged tree moved away after it moved in cannot be found by its
    # identity, but the previous tree still goes back, so the record stands.
    harness_race_dir="$harness_root/race-vanish-install"
    harness_install first "$harness_race_dir" race-vanish-first ||
        die "self-test: the vanished harness setup failed"
    harness_faulted_install vanish second "$harness_race_dir" race-vanish
    [ "$harness_status" -ne 0 ] ||
        die "self-test: a staged harness moved away after it moved in did not fail the install"
    [ "$(cat "$harness_race_dir/harness/README.md")" = 'first readme' ] ||
        die "self-test: the rollback did not put the previous harness tree back after the staged one moved away"
    grep -Fq '"harness":true' "$harness_race_dir/.cerulion-provenance.json" ||
        die "self-test: the rollback dropped the record of a harness tree it put back"
    # When that rewrite of the marker fails too, the record stands and the
    # rollback says so, with no temporary marker left behind.
    harness_race_dir="$harness_root/race-backup-keep-install"
    harness_install first "$harness_race_dir" race-backup-keep-first ||
        die "self-test: the harness backup race (marker kept) setup failed"
    harness_faulted_install backupracekeep second "$harness_race_dir" race-backup-keep
    [ "$harness_status" -ne 0 ] ||
        die "self-test: a harness/ that took the name after the backup did not fail the install (marker kept)"
    grep -Fq "warning: the install marker still records a harness tree at $harness_race_dir/harness; move that folder away before the next install" \
        "$harness_root/race-backup-keep-error" ||
        die "self-test: a marker the rollback could not rewrite was not reported: $(cat "$harness_root/race-backup-keep-error")"
    grep -Fq '"harness":true' "$harness_race_dir/.cerulion-provenance.json" ||
        die "self-test: a marker the rollback could not rewrite changed anyway"
    for harness_leftover in "$harness_race_dir"/.cerulion-provenance.json.*; do
        [ -e "$harness_leftover" ] || continue
        die "self-test: the failed marker rewrite left $harness_leftover behind"
    done
    [ "$(cat "$harness_race_dir/harness/notes.txt")" = mine ] ||
        die "self-test: the rollback changed a harness/ that took the name after the backup (marker kept)"

    harness_install none "$harness_dir" none ||
        die "self-test: the harness-less downgrade failed: $(cat "$harness_root/none-error")"
    if [ -e "$harness_dir/harness" ] || [ -L "$harness_dir/harness" ]; then
        die "self-test: the harness-less downgrade left the harness tree"
    fi
    [ "$(cat "$harness_dir/cerulion")" = none-cerulion ] ||
        die "self-test: the harness-less downgrade did not install its binaries"
    grep -Fq 'Removed the agent harness (harness/)' "$harness_root/none-output" ||
        die "self-test: the harness-less downgrade did not say it removed the tree"
    harness_assert_clean "$harness_dir" 'harness-less downgrade'

    # Trees the marker does not record: an unmarked directory, a marker of
    # this installer from before it placed trees, a marker naming another
    # method, and a marker that is a link to one recording a tree.
    for harness_owner in unmarked unrecorded deb linked; do
        harness_foreign_dir="$harness_root/foreign-$harness_owner"
        mkdir -p "$harness_foreign_dir/harness"
        printf '%s\n' 'mine' > "$harness_foreign_dir/harness/notes.txt"
        case "$harness_owner" in
            unrecorded)
                printf '%s\n' '{"method":"install.sh","version":"2.0.0"}' \
                    > "$harness_foreign_dir/.cerulion-provenance.json"
                ;;
            deb)
                printf '%s\n' '{"method":"deb","version":"2.1.0","harness":true}' \
                    > "$harness_foreign_dir/.cerulion-provenance.json"
                ;;
            linked)
                printf '%s\n' '{"method":"install.sh","version":"2.1.0","harness":true}' \
                    > "$harness_root/linked-marker.json"
                ln -s "$harness_root/linked-marker.json" \
                    "$harness_foreign_dir/.cerulion-provenance.json"
                ;;
        esac
        harness_assert_refused first "$harness_foreign_dir" "foreign-$harness_owner" \
            "$harness_foreign_dir/harness was not installed by this installer"
        [ "$(cat "$harness_foreign_dir/harness/notes.txt")" = mine ] ||
            die "self-test: foreign-$harness_owner: the refused install changed the tree"
    done
    # An archive without harness/ leaves such a tree alone, and so does
    # --uninstall afterwards, which removes everything else it installed.
    harness_install none "$harness_root/foreign-unmarked" foreign-older ||
        die "self-test: an archive without harness/ was refused over an unrecorded tree: $(cat "$harness_root/foreign-older-error")"
    [ "$(cat "$harness_root/foreign-unmarked/harness/notes.txt")" = mine ] ||
        die "self-test: an archive without harness/ changed an unrecorded tree"
    if grep -Fq 'Removed the agent harness' "$harness_root/foreign-older-output"; then
        die "self-test: an archive without harness/ claimed to remove an unrecorded tree"
    fi

    # A link or a file at the name: refused for an archive that carries
    # harness/, left alone by one that does not.
    for harness_squatter in link file; do
        harness_squat_dir="$harness_root/squat-$harness_squatter"
        mkdir -p "$harness_squat_dir"
        if [ "$harness_squatter" = link ]; then
            mkdir -p "$harness_root/squat-target"
            ln -s "$harness_root/squat-target" "$harness_squat_dir/harness"
            harness_squat_message="installation destination is a symbolic link: $harness_squat_dir/harness"
        else
            printf '%s\n' 'a file' > "$harness_squat_dir/harness"
            harness_squat_message="installation destination is not a directory: $harness_squat_dir/harness"
        fi
        harness_assert_refused first "$harness_squat_dir" "squat-$harness_squatter" \
            "$harness_squat_message"
        harness_install none "$harness_squat_dir" "squat-$harness_squatter-older" ||
            die "self-test: an archive without harness/ was refused over a $harness_squatter: $(cat "$harness_root/squat-$harness_squatter-older-error")"
        if [ "$harness_squatter" = link ]; then
            [ -L "$harness_squat_dir/harness" ] ||
                die "self-test: an archive without harness/ removed a link named harness"
        else
            [ "$(cat "$harness_squat_dir/harness")" = 'a file' ] ||
                die "self-test: an archive without harness/ changed a file named harness"
        fi
    done

    # Archive trees that are not a plain tree are refused before anything
    # is installed.
    harness_assert_refused link "$harness_root/link-install" link \
        "archive's harness holds an entry that is not a regular file or a directory"
    harness_assert_refused file "$harness_root/file-install" archive-file \
        "archive's harness is not a directory"
    harness_assert_refused toplink "$harness_root/toplink-install" archive-toplink \
        "archive's harness is not a directory"

    harness_home="$harness_root/home"
    mkdir -p "$harness_home"
    harness_uninstall() {
        env -u CERULION_HOME -u CERULION_INSTALL_DIR \
            HOME="$harness_home" ZDOTDIR="$harness_home" \
            XDG_CONFIG_HOME="$harness_home/.config" \
            CERULION_SYSTEM_BIN_DIR="$harness_home/no-system-bin" \
            "$0" --uninstall --dir "$1" \
            >"$harness_root/$2-output" 2>"$harness_root/$2-error"
    }
    # --uninstall leaves a link that took the name beside a recorded marker.
    harness_link_uninstall="$harness_root/uninstall-link"
    harness_install second "$harness_link_uninstall" uninstall-link-install ||
        die "self-test: the uninstall link setup failed"
    rm -rf "$harness_link_uninstall/harness"
    ln -s "$harness_root/squat-target" "$harness_link_uninstall/harness"
    harness_uninstall "$harness_link_uninstall" uninstall-link ||
        die "self-test: --uninstall beside a link named harness failed: $(cat "$harness_root/uninstall-link-error")"
    [ -L "$harness_link_uninstall/harness" ] ||
        die "self-test: --uninstall removed a link named harness"
    # A recorded tree that cannot be removed keeps its marker, so a second
    # --uninstall finishes. Root removes it regardless, so the arm needs an
    # unprivileged run.
    if [ "$(id -u)" -ne 0 ]; then
        harness_stuck="$harness_root/uninstall-stuck"
        harness_install second "$harness_stuck" uninstall-stuck-install ||
            die "self-test: the uninstall failure setup failed"
        chmod 0555 "$harness_stuck/harness/sim"
        if harness_uninstall "$harness_stuck" uninstall-stuck; then
            chmod 0755 "$harness_stuck/harness/sim"
            die "self-test: --uninstall reported success with the harness tree still there"
        fi
        chmod 0755 "$harness_stuck/harness/sim"
        grep -Fq '"harness":true' "$harness_stuck/.cerulion-provenance.json" ||
            die "self-test: --uninstall removed the marker of a tree it could not remove"
        harness_uninstall "$harness_stuck" uninstall-stuck-again ||
            die "self-test: the second --uninstall failed: $(cat "$harness_root/uninstall-stuck-again-error")"
        if [ -e "$harness_stuck" ]; then
            die "self-test: the second --uninstall left the install directory"
        fi
    else
        printf '%s\n' 'install.sh self-test: skipping the stuck harness uninstall arm because root removes it'
    fi

    harness_install second "$harness_dir" reinstall ||
        die "self-test: the harness reinstall failed: $(cat "$harness_root/reinstall-error")"
    harness_uninstall "$harness_dir" uninstall ||
        die "self-test: --uninstall of a harness install failed: $(cat "$harness_root/uninstall-error")"
    if [ -e "$harness_dir/harness" ] || [ -e "$harness_dir" ]; then
        die "self-test: --uninstall left the harness tree"
    fi
    harness_uninstall "$harness_root/foreign-unmarked" uninstall-foreign ||
        die "self-test: --uninstall beside an unrecorded tree failed: $(cat "$harness_root/uninstall-foreign-error")"
    [ "$(cat "$harness_root/foreign-unmarked/harness/notes.txt")" = mine ] ||
        die "self-test: --uninstall removed a tree the marker did not record"
    if [ -e "$harness_root/foreign-unmarked/cerulion" ]; then
        die "self-test: --uninstall beside an unrecorded tree left the programs"
    fi

    retry_install_dir="$owner_test_dir/retry-install"
    retry_bin="$owner_test_dir/retry-bin"
    retry_marker="$owner_test_dir/retry-lock-failed"
    mkdir -p "$retry_install_dir" "$retry_bin"
    retry_real_ln=$(command -v ln)
    cat > "$retry_bin/ln" <<'EOF'
#!/bin/sh
if [ ! -e "$CERULION_SELF_TEST_RETRY_MARKER" ]; then
    : > "$CERULION_SELF_TEST_RETRY_MARKER"
    "$CERULION_SELF_TEST_REAL_LN" "$@" || exit 1
    exit 1
fi
rm -f "$2"
exec "$CERULION_SELF_TEST_REAL_LN" "$@"
EOF
    chmod +x "$retry_bin/ln"
    export CERULION_SELF_TEST_REAL_LN="$retry_real_ln"
    export CERULION_SELF_TEST_RETRY_MARKER="$retry_marker"
    PATH="$retry_bin:$signal_previous_path"
    export PATH
    if ! "$0" --version v0.1.0 \
        --dir "$retry_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$owner_test_dir/retry-output" 2>"$owner_test_dir/retry-error"; then
        die "self-test: lock-claim retry failed"
    fi
    [ -e "$retry_marker" ] ||
        die "self-test: lock-claim retry did not exercise its failed attempt"
    [ ! -e "$retry_install_dir/.cerulion-install.lock" ] ||
        die "self-test: lock-claim retry stranded its lock"
    for leftover_path in "$retry_install_dir"/.cerulion-install.* \
        "$retry_install_dir"/.cerulion-install-lock.*; do
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: lock-claim retry left temporary files"
    done
    PATH=$signal_previous_path
    export PATH

    directory_lock_install_dir="$owner_test_dir/directory-lock-install"
    directory_lock_bin="$owner_test_dir/directory-lock-bin"
    directory_lock_marker="$owner_test_dir/directory-lock-created"
    mkdir -p "$directory_lock_install_dir" "$directory_lock_bin"
    directory_lock_real_ln=$(command -v ln)
    cat > "$directory_lock_bin/ln" <<'EOF'
#!/bin/sh
if [ ! -e "$CERULION_SELF_TEST_DIRECTORY_LOCK_MARKER" ]; then
    : > "$CERULION_SELF_TEST_DIRECTORY_LOCK_MARKER"
    mkdir "$2"
fi
exec "$CERULION_SELF_TEST_REAL_DIRECTORY_LOCK_LN" "$@"
EOF
    chmod +x "$directory_lock_bin/ln"
    export CERULION_SELF_TEST_REAL_DIRECTORY_LOCK_LN="$directory_lock_real_ln"
    export CERULION_SELF_TEST_DIRECTORY_LOCK_MARKER="$directory_lock_marker"
    PATH="$directory_lock_bin:$signal_previous_path"
    export PATH
    if "$0" --version v0.1.0 \
        --dir "$directory_lock_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$owner_test_dir/directory-lock-output" \
        2>"$owner_test_dir/directory-lock-error"; then
        die "self-test: directory lock claim unexpectedly succeeded"
    fi
    [ -e "$directory_lock_marker" ] ||
        die "self-test: directory lock claim did not exercise the race"
    [ -d "$directory_lock_install_dir/.cerulion-install.lock" ] ||
        die "self-test: directory lock race did not create its directory"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ ! -e "$directory_lock_install_dir/$binary" ] ||
            die "self-test: directory lock race installed $binary"
    done
    for leftover_path in "$directory_lock_install_dir"/.cerulion-install.* \
        "$directory_lock_install_dir"/.cerulion-install-lock.*; do
        [ "$leftover_path" = "$directory_lock_install_dir/.cerulion-install.lock" ] &&
            continue
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: directory lock race left temporary files"
    done
    for leftover_path in "$directory_lock_install_dir/.cerulion-install.lock"/*; do
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: directory lock race left a stray link"
    done
    PATH=$signal_previous_path
    export PATH

    replacement_install_dir="$owner_test_dir/replacement-lock-install"
    replacement_bin="$owner_test_dir/replacement-lock-bin"
    replacement_marker="$owner_test_dir/replacement-lock-replaced"
    mkdir -p "$replacement_install_dir" "$replacement_bin"
    replacement_real_cp=$(command -v cp)
    cat > "$replacement_bin/cp" <<'EOF'
#!/bin/sh
case "${2:-}" in
    */staged/cerulion)
        if [ ! -e "$CERULION_SELF_TEST_REPLACEMENT_MARKER" ]; then
            : > "$CERULION_SELF_TEST_REPLACEMENT_MARKER"
            rm -f "$CERULION_SELF_TEST_REPLACEMENT_LOCK"
            printf '%s\n' 'replacement-owner' > "$CERULION_SELF_TEST_REPLACEMENT_LOCK"
        fi
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_REPLACEMENT_CP" "$@"
EOF
    chmod +x "$replacement_bin/cp"
    export CERULION_SELF_TEST_REAL_REPLACEMENT_CP="$replacement_real_cp"
    export CERULION_SELF_TEST_REPLACEMENT_MARKER="$replacement_marker"
    export CERULION_SELF_TEST_REPLACEMENT_LOCK="$replacement_install_dir/.cerulion-install.lock"
    PATH="$replacement_bin:$signal_previous_path"
    export PATH
    if "$0" --version v0.1.0 \
        --dir "$replacement_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$owner_test_dir/replacement-lock-output" \
        2>"$owner_test_dir/replacement-lock-error"; then
        die "self-test: replaced lock claim unexpectedly proceeded"
    fi
    [ -e "$replacement_marker" ] ||
        die "self-test: replaced lock claim did not exercise the race"
    [ "$(cat "$replacement_install_dir/.cerulion-install.lock")" = "replacement-owner" ] ||
        die "self-test: replaced lock claim was removed"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ ! -e "$replacement_install_dir/$binary" ] ||
            die "self-test: replaced lock claim installed $binary"
    done
    PATH=$signal_previous_path
    export PATH

    partial_install_dir="$owner_test_dir/partial-upgrade-install"
    partial_bin="$owner_test_dir/partial-upgrade-bin"
    partial_marker="$owner_test_dir/partial-upgrade-failed"
    partial_output="$owner_test_dir/partial-upgrade-output"
    partial_error="$owner_test_dir/partial-upgrade-error"
    mkdir -p "$partial_install_dir" "$partial_bin"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        printf '%s\n' "old-$binary" > "$partial_install_dir/$binary"
    done
    partial_real_mv=$(command -v mv)
    cat > "$partial_bin/mv" <<'EOF'
#!/bin/sh
destination=
for argument do
    destination=$argument
done
case "$destination" in
    */cerulion-netd)
        if [ ! -e "$CERULION_SELF_TEST_PARTIAL_MARKER" ]; then
            : > "$CERULION_SELF_TEST_PARTIAL_MARKER"
            exit 1
        fi
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_MV" "$@"
EOF
    chmod +x "$partial_bin/mv"
    export CERULION_SELF_TEST_REAL_MV="$partial_real_mv"
    export CERULION_SELF_TEST_PARTIAL_MARKER="$partial_marker"
    PATH="$partial_bin:$signal_previous_path"
    export PATH
    if "$0" --version v0.1.0 \
        --dir "$partial_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$partial_output" 2>"$partial_error"; then
        die "self-test: partial activation failure unexpectedly succeeded"
    fi
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ "$(cat "$partial_install_dir/$binary")" = "old-$binary" ] ||
            die "self-test: rollback did not restore old $binary bytes"
    done
    [ ! -e "$partial_install_dir/.cerulion-install.lock" ] ||
        die "self-test: partial activation failure stranded its lock"
    for leftover_path in "$partial_install_dir"/.cerulion-install.* \
        "$partial_install_dir"/.cerulion-install-lock.*; do
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: failed upgrade left temporary files"
    done
    # The same failure while installing an archive without cerulion-remoted
    # puts back the cerulion-remoted that the install had removed.
    rm -f "$partial_marker"
    if "$0" --version v0.1.0 \
        --dir "$partial_install_dir" \
        --base-url "file://$legacy_fixture_dir" \
        >"$partial_output.legacy" 2>"$partial_error.legacy"; then
        die "self-test: partial activation failure of the legacy archive unexpectedly succeeded"
    fi
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ "$(cat "$partial_install_dir/$binary")" = "old-$binary" ] ||
            die "self-test: legacy rollback did not restore old $binary bytes"
    done
    rm -f "$partial_output.legacy" "$partial_error.legacy"
    grep -F 'could not activate cerulion-netd' "$partial_error" >/dev/null ||
        die "self-test: activation failure did not report its binary"
    PATH=$signal_previous_path
    export PATH

    directory_install_dir="$owner_test_dir/activation-directory-install"
    directory_bin="$owner_test_dir/activation-directory-bin"
    directory_marker="$owner_test_dir/activation-directory-created"
    directory_output="$owner_test_dir/activation-directory-output"
    directory_error="$owner_test_dir/activation-directory-error"
    mkdir -p "$directory_install_dir" "$directory_bin"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        printf '%s\n' "old-$binary" > "$directory_install_dir/$binary"
    done
    directory_real_mv=$(command -v mv)
    cat > "$directory_bin/mv" <<'EOF'
#!/bin/sh
destination=
for argument do
    destination=$argument
done
case "$destination" in
    */cerulion)
        if [ ! -e "$CERULION_SELF_TEST_DIRECTORY_MARKER" ]; then
            : > "$CERULION_SELF_TEST_DIRECTORY_MARKER"
            rm -f "$destination"
            mkdir "$destination"
        fi
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_DIRECTORY_MV" "$@"
EOF
    chmod +x "$directory_bin/mv"
    export CERULION_SELF_TEST_REAL_DIRECTORY_MV="$directory_real_mv"
    export CERULION_SELF_TEST_DIRECTORY_MARKER="$directory_marker"
    PATH="$directory_bin:$signal_previous_path"
    export PATH
    if "$0" --version v0.1.0 \
        --dir "$directory_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$directory_output" 2>"$directory_error"; then
        die "self-test: activation directory race unexpectedly succeeded"
    fi
    [ -e "$directory_marker" ] ||
        die "self-test: activation directory race did not exercise the race"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ "$(cat "$directory_install_dir/$binary")" = "old-$binary" ] ||
            die "self-test: activation directory race did not restore old $binary bytes"
        if [ -d "$directory_install_dir/$binary" ]; then
            die "self-test: activation directory race left a destination directory"
        fi
    done
    [ ! -e "$directory_install_dir/.cerulion-install.lock" ] ||
        die "self-test: activation directory race stranded its lock"
    for leftover_path in "$directory_install_dir"/.cerulion-install.* \
        "$directory_install_dir"/.cerulion-install-lock.*; do
        [ -e "$leftover_path" ] ||
            continue
        die "self-test: activation directory race left temporary files"
    done
    PATH=$signal_previous_path
    export PATH

    checksum_install_dir="$owner_test_dir/activation-checksum-install"
    checksum_bin="$owner_test_dir/activation-checksum-bin"
    checksum_marker="$owner_test_dir/activation-checksum-created"
    checksum_output="$owner_test_dir/activation-checksum-output"
    checksum_error="$owner_test_dir/activation-checksum-error"
    mkdir -p "$checksum_install_dir" "$checksum_bin"
    for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
        printf '%s\n' "old-$binary" > "$checksum_install_dir/$binary"
    done
    checksum_real_mv=$(command -v mv)
    checksum_real_sha256sum=$(command -v sha256sum || true)
    [ -n "$checksum_real_sha256sum" ] ||
        die "self-test: checksum-failure arm requires sha256sum"
    cat > "$checksum_bin/mv" <<'EOF'
#!/bin/sh
if [ "$1" = --version ]; then
    printf '%s\n' 'portable mv'
    exit 0
fi
destination=
for argument do
    destination=$argument
done
case "$destination" in
    */cerulion)
        if [ ! -e "$CERULION_SELF_TEST_CHECKSUM_MARKER" ]; then
            : > "$CERULION_SELF_TEST_CHECKSUM_MARKER"
            rm -f "$destination"
            mkdir "$destination"
        fi
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_CHECKSUM_MV" "$@"
EOF
    cat > "$checksum_bin/sha256sum" <<'EOF'
#!/bin/sh
case "$1" in
    */activation-checksum-install/cerulion/cerulion)
        exit 1
        ;;
esac
exec "$CERULION_SELF_TEST_REAL_SHA256SUM" "$@"
EOF
    chmod +x "$checksum_bin/mv" "$checksum_bin/sha256sum"
    export CERULION_SELF_TEST_REAL_CHECKSUM_MV="$checksum_real_mv"
    export CERULION_SELF_TEST_REAL_SHA256SUM="$checksum_real_sha256sum"
    export CERULION_SELF_TEST_CHECKSUM_MARKER="$checksum_marker"
    PATH="$checksum_bin:$signal_previous_path"
    export PATH
    if "$0" --version v0.1.0 \
        --dir "$checksum_install_dir" \
        --base-url "file://$signal_fixture_dir" \
        >"$checksum_output" 2>"$checksum_error"; then
        die "self-test: checksum-failure cleanup unexpectedly succeeded"
    fi
    [ -e "$checksum_marker" ] ||
        die "self-test: checksum-failure cleanup did not exercise the race"
    if [ ! -d "$checksum_install_dir/cerulion" ] ||
        [ ! -f "$checksum_install_dir/cerulion/cerulion" ]; then
        die "self-test: checksum-failure cleanup removed the unverified file"
    fi
    grep -F 'installation rollback did not complete' "$checksum_error" >/dev/null ||
        die "self-test: checksum-failure cleanup did not fail closed"
    [ ! -e "$checksum_install_dir/.cerulion-install.lock" ] ||
        die "self-test: checksum-failure cleanup stranded its lock"
    PATH=$signal_previous_path
    export PATH

    if command -v mkfifo >/dev/null 2>&1; then
        fifo_install_dir="$owner_test_dir/fifo-install"
        fifo_output="$owner_test_dir/fifo-output"
        fifo_error="$owner_test_dir/fifo-error"
        mkdir -p "$fifo_install_dir"
        mkfifo "$fifo_install_dir/cerulion" ||
            die "self-test: could not create FIFO destination"
        if "$0" --version v0.1.0 \
            --dir "$fifo_install_dir" \
            --base-url "file://$signal_fixture_dir" \
            >"$fifo_output" 2>"$fifo_error"; then
            die "self-test: FIFO destination was accepted"
        fi
        grep -F "installation destination is a non-regular, non-symlink file (fifo): $fifo_install_dir/cerulion" \
            "$fifo_error" >/dev/null ||
            die "self-test: FIFO destination error did not name its type and path"
        [ ! -e "$fifo_install_dir/.cerulion-install.lock" ] ||
            die "self-test: FIFO refusal stranded its lock"
        for leftover_path in "$fifo_install_dir"/.cerulion-install.* \
            "$fifo_install_dir"/.cerulion-install-lock.*; do
            [ -e "$leftover_path" ] ||
                continue
            die "self-test: FIFO refusal left temporary files"
        done
    else
        printf '%s\n' \
            "install.sh self-test: skipping FIFO destination arm because mkfifo is unavailable" >&2
    fi

    # tar applies the umask to the programs it extracts, and a group-writable
    # program is never linked into the system bin directory, so the arms up to
    # the system link uninstall run under 022 whatever umask started the
    # self-test.
    self_test_umask=$(umask)
    umask 022
    path_setup_root="$owner_test_dir/path-setup"
    mkdir -p "$path_setup_root"
    # The PATH of the shell the arms pretend to run in: this one's, minus any
    # directory holding a `cerulion`, so a copy installed on the machine
    # running the self-test cannot decide which next step an arm prints.
    path_clean=
    path_rest="$PATH:"
    while [ -n "$path_rest" ]; do
        path_entry=${path_rest%%:*}
        path_rest=${path_rest#*:}
        [ -n "$path_entry" ] || continue
        [ -e "$path_entry/cerulion" ] && continue
        path_clean="${path_clean:+$path_clean:}$path_entry"
    done
    path_run_path=$path_clean
    path_run_shell=/bin/sh
    path_run_system="$path_setup_root/no-system-bin"
    path_run_reach_root=/
    path_run_base_url="file://$signal_fixture_dir"
    run_path_setup_install() {
        path_run_home=$1
        path_run_install=$2
        path_run_output=$3
        path_run_error=$4
        shift 4
        # env rather than a subshell assignment: the installer under test is a
        # separate process, and this keeps the harness from appearing to change
        # the variables the script itself reads.
        if [ "$path_run_reach_root" != / ]; then
            set -- --self-test-reach-root "$path_run_reach_root" "$@"
        fi
        env -u CERULION_HOME -u CERULION_INSTALL_DIR -u CERULION_NO_MODIFY_PATH \
            HOME="$path_run_home" \
            ZDOTDIR="$path_run_home" \
            XDG_CONFIG_HOME="$path_run_home/.config" \
            PATH="$path_run_path" \
            SHELL="$path_run_shell" \
            CERULION_SYSTEM_BIN_DIR="$path_run_system" \
            "$0" --version v0.1.0 \
            --dir "$path_run_install" \
            --base-url "$path_run_base_url" \
            "$@" \
            >"$path_run_output" 2>"$path_run_error"
    }

    first_home="$path_setup_root/first-home"
    first_install="$path_setup_root/first-install"
    first_output="$path_setup_root/first-output"
    first_error="$path_setup_root/first-error"
    mkdir -p "$first_home/.config/fish" "$first_install"
    : > "$first_home/.bashrc"
    run_path_setup_install "$first_home" "$first_install" "$first_output" "$first_error" ||
        die "self-test: the PATH setup install failed"
    first_env="$first_home/.cerulion/env"
    first_env_fish="$first_home/.cerulion/env.fish"
    [ -f "$first_env" ] ||
        die "self-test: PATH setup wrote no env file"
    [ -f "$first_env_fish" ] ||
        die "self-test: PATH setup wrote no fish env file"
    grep -Fq "$first_install" "$first_env" ||
        die "self-test: the env file does not name the install directory"
    if grep -Fq '.cargo' "$first_env"; then
        die "self-test: the env file names Cargo for an archive that provisioned no Rust"
    fi
    grep -Fq 'set -gx PATH' "$first_env_fish" ||
        die "self-test: the fish env file does not set PATH"
    grep -Fq "$first_install" "$first_env_fish" ||
        die "self-test: the fish env file does not name the install directory"
    for path_profile in "$first_home/.profile" "$first_home/.zshenv" "$first_home/.bashrc"; do
        [ -f "$path_profile" ] ||
            die "self-test: PATH setup skipped $path_profile"
        grep -Fq "$PROFILE_MARKER" "$path_profile" ||
            die "self-test: $path_profile carries no marked line"
        grep -Fq "$first_env" "$path_profile" ||
            die "self-test: $path_profile does not source the env file"
    done
    for path_absent in "$first_home/.bash_profile" "$first_home/.bash_login"; do
        if [ -e "$path_absent" ]; then
            die "self-test: PATH setup created $path_absent"
        fi
    done
    first_fish_profile="$first_home/.config/fish/conf.d/cerulion.fish"
    [ -f "$first_fish_profile" ] ||
        die "self-test: PATH setup wrote no fish profile"
    grep -Fq "$first_env_fish" "$first_fish_profile" ||
        die "self-test: the fish profile does not source the fish env file"
    grep -Fq "PATH setup written to $first_env" "$first_output" ||
        die "self-test: PATH setup did not report the env file it wrote"
    grep -Fq "PATH line added to $first_home/.profile" "$first_output" ||
        die "self-test: PATH setup did not report the profile it edited"
    first_last=$(tail -n 1 "$first_output")
    [ "$first_last" = "To use cerulion in this terminal, run . $(sh_quote "$first_env") (new terminals already have it), then sign in once with cerulion login" ] ||
        die "self-test: an install off this PATH ended with: $first_last"
    for path_program in $LINKED_PROGRAMS; do
        [ -L "$first_home/.local/bin/$path_program" ] ||
            die "self-test: PATH setup did not link $path_program into ~/.local/bin"
        [ "$(readlink "$first_home/.local/bin/$path_program")" = "$first_install/$path_program" ] ||
            die "self-test: the ~/.local/bin link for $path_program does not name the install"
    done
    for path_library in librmw_cerulion.so libcerulion_heaphook.so; do
        [ ! -e "$first_home/.local/bin/$path_library" ] ||
            die "self-test: PATH setup linked $path_library into ~/.local/bin"
    done
    grep -Fq "Linked the Cerulion programs into $first_home/.local/bin" "$first_output" ||
        die "self-test: PATH setup did not report the links it made"
    [ ! -e "$path_run_system" ] ||
        die "self-test: an absent system bin directory was created"
    if grep -Fq 'Add tools to PATH' "$first_output"; then
        die "self-test: PATH setup still printed the manual export line"
    fi
    first_path_value=$(PATH=/usr/bin:/bin sh -c '. "$1"; . "$1"; printf "%s\n" "$PATH"' \
        sh "$first_env") ||
        die "self-test: the env file could not be sourced"
    first_occurrences=$(printf '%s\n' "$first_path_value" | tr ':' '\n' |
        grep -cxF "$first_install" || true)
    [ "$first_occurrences" = "1" ] ||
        die "self-test: sourcing the env file twice put the directory on PATH $first_occurrences times"
    if command -v fish >/dev/null 2>&1; then
        first_env_fish_quoted=$(fish_quote "$first_env_fish")
        first_fish_path=$(fish -c \
            "source $first_env_fish_quoted; source $first_env_fish_quoted; printf '%s\n' \$PATH") ||
            die "self-test: the fish env file could not be sourced"
        first_fish_occurrences=$(printf '%s\n' "$first_fish_path" |
            grep -cxF "$first_install" || true)
        [ "$first_fish_occurrences" = "1" ] ||
            die "self-test: sourcing the fish env file twice put the directory on PATH $first_fish_occurrences times"
    else
        printf '%s\n' \
            "install.sh self-test: skipping the fish sourcing arm because fish is unavailable" >&2
    fi

    second_output="$path_setup_root/second-output"
    second_error="$path_setup_root/second-error"
    for path_profile in .profile .zshenv .bashrc; do
        cp "$first_home/$path_profile" "$path_setup_root/before-$path_profile"
    done
    cp "$first_fish_profile" "$path_setup_root/before-fish"
    run_path_setup_install "$first_home" "$first_install" "$second_output" "$second_error" ||
        die "self-test: the second PATH setup install failed"
    for path_profile in .profile .zshenv .bashrc; do
        cmp -s "$path_setup_root/before-$path_profile" "$first_home/$path_profile" ||
            die "self-test: the second run changed $path_profile"
    done
    cmp -s "$path_setup_root/before-fish" "$first_fish_profile" ||
        die "self-test: the second run changed the fish profile"
    grep -Fq "PATH line already in $first_home/.profile" "$second_output" ||
        die "self-test: the second run did not report the line it found"
    if grep -Fq 'Linked the Cerulion programs' "$second_output"; then
        die "self-test: the second run linked the programs again"
    fi
    if grep -Eq 'leaving .* alone|could not (link|create)' "$second_error"; then
        die "self-test: the second run warned about its own links: $(cat "$second_error")"
    fi
    for path_program in $LINKED_PROGRAMS; do
        [ "$(readlink "$first_home/.local/bin/$path_program")" = "$first_install/$path_program" ] ||
            die "self-test: the second run changed the $path_program link"
    done

    # An archive from a release that predates cerulion-remoted carries the
    # other three programs only. It installs, and links those three, with no
    # cerulion-remoted file and no link that names a missing program.
    legacy_home="$path_setup_root/legacy-home"
    legacy_install="$path_setup_root/legacy-install"
    mkdir -p "$legacy_home" "$legacy_install"
    path_run_base_url="file://$legacy_fixture_dir"
    run_path_setup_install "$legacy_home" "$legacy_install" \
        "$path_setup_root/legacy-output" "$path_setup_root/legacy-error" ||
        die "self-test: the install of an archive without cerulion-remoted failed: $(cat "$path_setup_root/legacy-error")"
    path_run_base_url="file://$signal_fixture_dir"
    for binary in cerulion cerulion-netd cerulion-connectd; do
        [ "$(cat "$legacy_install/$binary")" = "new-$binary" ] ||
            die "self-test: the archive without cerulion-remoted did not install $binary"
        [ "$(readlink "$legacy_home/.local/bin/$binary")" = "$legacy_install/$binary" ] ||
            die "self-test: the archive without cerulion-remoted did not link $binary"
    done
    for optional_binary in cerulion-remoted cerulion-rcpd; do
        if [ -e "$legacy_install/$optional_binary" ] ||
            [ -e "$legacy_home/.local/bin/$optional_binary" ] ||
            [ -L "$legacy_home/.local/bin/$optional_binary" ]; then
            die "self-test: an archive without $optional_binary produced a $optional_binary file or link"
        fi
        if grep -Fq "$optional_binary" "$path_setup_root/legacy-error"; then
            die "self-test: an archive without $optional_binary warned about it: $(cat "$path_setup_root/legacy-error")"
        fi
    done

    # Installing that archive over a release that carried cerulion-remoted and
    # cerulion-rcpd removes both files and this installer's links to them.
    downgrade_home="$path_setup_root/downgrade-home"
    downgrade_install="$path_setup_root/downgrade-install"
    mkdir -p "$downgrade_home" "$downgrade_install"
    run_path_setup_install "$downgrade_home" "$downgrade_install" \
        "$path_setup_root/downgrade-first-output" "$path_setup_root/downgrade-first-error" ||
        die "self-test: the install before the downgrade failed"
    for optional_binary in cerulion-remoted cerulion-rcpd; do
        [ "$(readlink "$downgrade_home/.local/bin/$optional_binary")" = "$downgrade_install/$optional_binary" ] ||
            die "self-test: the install before the downgrade did not link $optional_binary"
    done
    path_run_base_url="file://$legacy_fixture_dir"
    run_path_setup_install "$downgrade_home" "$downgrade_install" \
        "$path_setup_root/downgrade-output" "$path_setup_root/downgrade-error" ||
        die "self-test: the downgrade to an archive without cerulion-remoted failed: $(cat "$path_setup_root/downgrade-error")"
    path_run_base_url="file://$signal_fixture_dir"
    for optional_binary in cerulion-remoted cerulion-rcpd; do
        if [ -e "$downgrade_install/$optional_binary" ] ||
            [ -L "$downgrade_home/.local/bin/$optional_binary" ]; then
            die "self-test: the downgrade left $optional_binary or its link in place"
        fi
    done
    for binary in cerulion cerulion-netd cerulion-connectd; do
        [ "$(readlink "$downgrade_home/.local/bin/$binary")" = "$downgrade_install/$binary" ] ||
            die "self-test: the downgrade changed the $binary link"
    done

    # A TERM that arrives while the downgrade removes the cerulion-remoted link
    # rolls the install back: the file and the link both come back. The rm
    # stub signals the installer that ran it, which handles the TERM once the
    # stub exits.
    downgrade_term_home="$path_setup_root/downgrade-term-home"
    downgrade_term_install="$path_setup_root/downgrade-term-install"
    downgrade_term_bin="$path_setup_root/downgrade-term-bin"
    mkdir -p "$downgrade_term_home" "$downgrade_term_install" "$downgrade_term_bin"
    run_path_setup_install "$downgrade_term_home" "$downgrade_term_install" \
        "$path_setup_root/downgrade-term-first-output" "$path_setup_root/downgrade-term-first-error" ||
        die "self-test: the install before the interrupted downgrade failed"
    downgrade_term_real_rm=$(command -v rm)
    cat > "$downgrade_term_bin/rm" <<'EOF'
#!/bin/sh
for argument do
    if [ "$argument" = "$CERULION_SELF_TEST_TERM_LINK" ]; then
        kill -TERM "$PPID"
    fi
done
exec "$CERULION_SELF_TEST_REAL_RM" "$@"
EOF
    chmod +x "$downgrade_term_bin/rm"
    export CERULION_SELF_TEST_REAL_RM="$downgrade_term_real_rm"
    export CERULION_SELF_TEST_TERM_LINK="$downgrade_term_home/.local/bin/cerulion-remoted"
    downgrade_term_previous_path=$path_run_path
    path_run_path="$downgrade_term_bin:$path_clean"
    path_run_base_url="file://$legacy_fixture_dir"
    if run_path_setup_install "$downgrade_term_home" "$downgrade_term_install" \
        "$path_setup_root/downgrade-term-output" "$path_setup_root/downgrade-term-error"; then
        die "self-test: the interrupted downgrade unexpectedly succeeded"
    fi
    path_run_base_url="file://$signal_fixture_dir"
    path_run_path=$downgrade_term_previous_path
    unset CERULION_SELF_TEST_REAL_RM CERULION_SELF_TEST_TERM_LINK
    for optional_binary in cerulion-remoted cerulion-rcpd; do
        [ "$(cat "$downgrade_term_install/$optional_binary")" = "new-$optional_binary" ] ||
            die "self-test: the interrupted downgrade did not restore $optional_binary"
        [ "$(readlink "$downgrade_term_home/.local/bin/$optional_binary")" = "$downgrade_term_install/$optional_binary" ] ||
            die "self-test: the interrupted downgrade did not restore the $optional_binary link"
    done

    # A shell that already searches ~/.local/bin runs cerulion straight away,
    # and the installer says so in one line instead of naming the env file.
    onpath_home="$path_setup_root/onpath-home"
    onpath_install="$path_setup_root/onpath-install"
    mkdir -p "$onpath_home" "$onpath_install"
    path_run_path="$onpath_home/.local/bin:$path_clean"
    run_path_setup_install "$onpath_home" "$onpath_install" \
        "$path_setup_root/onpath-output" "$path_setup_root/onpath-error" ||
        die "self-test: the install with ~/.local/bin on PATH failed"
    [ "$(tail -n 1 "$path_setup_root/onpath-output")" = 'cerulion is ready in this terminal; sign in once with cerulion login' ] ||
        die "self-test: an install already on PATH ended with: $(tail -n 1 "$path_setup_root/onpath-output")"
    [ "$(PATH="$path_run_path" command -v cerulion)" = "$onpath_home/.local/bin/cerulion" ] ||
        die "self-test: cerulion does not resolve through the ~/.local/bin link"

    # Something else already named cerulion in ~/.local/bin is left alone,
    # and the next step says which copy this PATH runs.
    foreign_home="$path_setup_root/foreign-home"
    foreign_install="$path_setup_root/foreign-install"
    mkdir -p "$foreign_home/.local/bin" "$foreign_install"
    printf '#!/bin/sh\necho foreign\n' > "$foreign_home/.local/bin/cerulion"
    chmod +x "$foreign_home/.local/bin/cerulion"
    ln -s "$path_setup_root/elsewhere/cerulion-netd" "$foreign_home/.local/bin/cerulion-netd"
    path_run_path="$foreign_home/.local/bin:$path_clean"
    run_path_setup_install "$foreign_home" "$foreign_install" \
        "$path_setup_root/foreign-output" "$path_setup_root/foreign-error" ||
        die "self-test: the install over a foreign ~/.local/bin/cerulion failed"
    [ "$(cat "$foreign_home/.local/bin/cerulion")" = "$(printf '#!/bin/sh\necho foreign')" ] ||
        die "self-test: a foreign ~/.local/bin/cerulion was replaced"
    [ "$(readlink "$foreign_home/.local/bin/cerulion-netd")" = "$path_setup_root/elsewhere/cerulion-netd" ] ||
        die "self-test: a foreign ~/.local/bin/cerulion-netd link was replaced"
    [ "$(readlink "$foreign_home/.local/bin/cerulion-connectd")" = "$foreign_install/cerulion-connectd" ] ||
        die "self-test: a free name beside a foreign one was not linked"
    grep -Fq "leaving $foreign_home/.local/bin/cerulion alone: it is not a link this installer made" \
        "$path_setup_root/foreign-error" ||
        die "self-test: the foreign file was not reported"
    grep -Fq "leaving $foreign_home/.local/bin/cerulion-netd alone: it links to" \
        "$path_setup_root/foreign-error" ||
        die "self-test: the foreign link was not reported"
    [ "$(tail -n 1 "$path_setup_root/foreign-output")" = "Another cerulion ($foreign_home/.local/bin/cerulion) comes first on this PATH; run . $(sh_quote "$foreign_home/.cerulion/env") to put this install first, then sign in once with cerulion login" ] ||
        die "self-test: a shadowed install ended with: $(tail -n 1 "$path_setup_root/foreign-output")"

    # With ~/.local/bin off this PATH, a writable system bin directory that is
    # on it gets the links too; fish is told to source the fish env file.
    system_home="$path_setup_root/system-home"
    system_install="$path_setup_root/system-install"
    path_run_system="$path_setup_root/system-bin"
    mkdir -p "$system_home" "$system_install" "$path_run_system"
    path_run_path="$path_run_system:$path_clean"
    path_run_reach_root=$path_setup_root
    # An install directory other accounts cannot enter (root's 0700 home) is
    # never linked into the shared directory: the link would fail for them.
    private_home="$path_setup_root/private-home"
    private_install="$path_setup_root/private-home/bin"
    mkdir -p "$private_install"
    chmod 0700 "$private_home"
    run_path_setup_install "$private_home" "$private_install" \
        "$path_setup_root/private-output" "$path_setup_root/private-error" ||
        die "self-test: the install into a private directory failed"
    if [ -e "$path_run_system/cerulion" ] || [ -L "$path_run_system/cerulion" ]; then
        die "self-test: an install other accounts cannot reach was linked into the system bin directory"
    fi
    rm -rf "$private_home"
    chmod 0755 "$path_setup_root" "$system_install"
    # Nor when ~/.local/bin is already on this PATH, nor when a different
    # cerulion on this PATH would be hidden by a link in the shared directory.
    guard_system="$path_setup_root/guard-system-bin"
    guard_other="$path_setup_root/guard-other-bin"
    mkdir -p "$guard_system" "$guard_other"
    printf '#!/bin/sh\necho other\n' > "$guard_other/cerulion"
    chmod +x "$guard_other/cerulion"
    path_run_system=$guard_system
    for guard_case in onpath shadow; do
        guard_home="$path_setup_root/guard-$guard_case-home"
        guard_install="$path_setup_root/guard-$guard_case-install"
        mkdir -p "$guard_home" "$guard_install"
        chmod 0755 "$guard_install"
        case "$guard_case" in
            onpath) path_run_path="$guard_home/.local/bin:$guard_system:$path_clean" ;;
            shadow) path_run_path="$guard_system:$guard_other:$path_clean" ;;
        esac
        run_path_setup_install "$guard_home" "$guard_install" \
            "$path_setup_root/guard-$guard_case-output" "$path_setup_root/guard-$guard_case-error" ||
            die "self-test: the $guard_case guard install failed"
        [ ! -L "$guard_system/cerulion" ] ||
            die "self-test: the $guard_case case still linked into the system bin directory"
    done
    # Nor when another account could change what the shared links run: a
    # group- or world-writable directory on the way to the install directory,
    # a world-writable sticky one included, or a group-writable system bin
    # directory. The skip is a warning that names the directory.
    unsafe_system="$path_setup_root/unsafe-system-bin"
    mkdir -p "$unsafe_system"
    chmod 0755 "$unsafe_system"
    path_run_system=$unsafe_system
    path_run_path="$unsafe_system:$path_clean"
    for unsafe_case in group-parent world-sticky-parent group-install group-system; do
        unsafe_home="$path_setup_root/unsafe-$unsafe_case-home"
        unsafe_parent="$path_setup_root/unsafe-$unsafe_case-parent"
        unsafe_install="$unsafe_parent/install"
        mkdir -p "$unsafe_home" "$unsafe_install"
        chmod 0755 "$unsafe_parent" "$unsafe_install"
        case "$unsafe_case" in
            group-parent) unsafe_named=$unsafe_parent && chmod 0775 "$unsafe_parent" ;;
            world-sticky-parent) unsafe_named=$unsafe_parent && chmod 1777 "$unsafe_parent" ;;
            group-install) unsafe_named=$unsafe_install && chmod 0775 "$unsafe_install" ;;
            group-system) unsafe_named=$unsafe_system && chmod 0775 "$unsafe_system" ;;
        esac
        run_path_setup_install "$unsafe_home" "$unsafe_install" \
            "$path_setup_root/unsafe-$unsafe_case-output" "$path_setup_root/unsafe-$unsafe_case-error" ||
            die "self-test: the $unsafe_case install failed"
        for path_program in $LINKED_PROGRAMS; do
            if [ -e "$unsafe_system/$path_program" ] || [ -L "$unsafe_system/$path_program" ]; then
                die "self-test: the $unsafe_case case linked $path_program into the system bin directory"
            fi
            [ -L "$unsafe_home/.local/bin/$path_program" ] ||
                die "self-test: the $unsafe_case case did not link $path_program into ~/.local/bin"
        done
        grep -Fq "warning: not linking the Cerulion programs into $unsafe_system: another account can change $unsafe_named" \
            "$path_setup_root/unsafe-$unsafe_case-error" ||
            die "self-test: the $unsafe_case case did not warn about $unsafe_named: $(cat "$path_setup_root/unsafe-$unsafe_case-error")"
        grep -Fq "add $unsafe_home/.local/bin to PATH" "$path_setup_root/unsafe-$unsafe_case-error" ||
            die "self-test: the $unsafe_case warning did not name the ~/.local/bin fix"
        chmod 0755 "$unsafe_parent" "$unsafe_system"
    done
    # A program file another account can write is refused the same way. The
    # arm calls the linking step directly on stub programs, so no install
    # rewrites the file mode it sets.
    (
        file_home="$path_setup_root/unsafe-group-file-home"
        file_install="$path_setup_root/unsafe-group-file-install"
        mkdir -p "$file_home" "$file_install"
        chmod 0755 "$file_install"
        for path_program in $LINKED_PROGRAMS; do
            printf '#!/bin/sh\n' > "$file_install/$path_program"
            chmod 0755 "$file_install/$path_program"
        done
        chmod 0775 "$file_install/cerulion-netd"
        self_test_reach_root=$path_setup_root
        HOME=$file_home PATH="$unsafe_system:$path_clean" \
            CERULION_SYSTEM_BIN_DIR=$unsafe_system \
            link_into_path_dirs "$file_install" \
            >"$path_setup_root/unsafe-group-file-output" 2>"$path_setup_root/unsafe-group-file-error"
        for path_program in $LINKED_PROGRAMS; do
            if [ -e "$unsafe_system/$path_program" ] || [ -L "$unsafe_system/$path_program" ]; then
                die "self-test: a group-writable program let $path_program be linked into the system bin directory"
            fi
        done
        grep -Fq "another account can change $(CDPATH='' cd -P -- "$file_install" && pwd)/cerulion-netd" \
            "$path_setup_root/unsafe-group-file-error" ||
            die "self-test: the group-writable program case did not warn: $(cat "$path_setup_root/unsafe-group-file-error")"
    ) || exit 1
    # A linked program that is itself a symlink to a safe (0755) file inside a
    # group-writable (0775) directory is refused, including across multiple
    # symlink hops, and the warning names the unsafe target directory.
    (
        prog_link_home="$path_setup_root/unsafe-prog-link-home"
        prog_link_install="$path_setup_root/unsafe-prog-link-install"
        prog_link_target_dir="$path_setup_root/unsafe-prog-link-target"
        prog_link_hop_dir="$path_setup_root/unsafe-prog-link-hop"
        mkdir -p "$prog_link_home" "$prog_link_install" "$prog_link_target_dir" "$prog_link_hop_dir"
        chmod 0755 "$prog_link_install" "$prog_link_hop_dir"
        for path_program in $LINKED_PROGRAMS; do
            printf '#!/bin/sh\n' > "$prog_link_install/$path_program"
            chmod 0755 "$prog_link_install/$path_program"
        done
        printf '#!/bin/sh\n' > "$prog_link_target_dir/real-cerulion-netd"
        chmod 0755 "$prog_link_target_dir/real-cerulion-netd"
        chmod 0775 "$prog_link_target_dir"
        rm -f "$prog_link_install/cerulion-netd"
        ln -s "$prog_link_target_dir/real-cerulion-netd" "$prog_link_install/cerulion-netd"
        self_test_reach_root=$path_setup_root
        HOME=$prog_link_home PATH="$unsafe_system:$path_clean" \
            CERULION_SYSTEM_BIN_DIR=$unsafe_system \
            link_into_path_dirs "$prog_link_install" \
            >"$path_setup_root/unsafe-prog-link-output" 2>"$path_setup_root/unsafe-prog-link-error"
        for path_program in $LINKED_PROGRAMS; do
            if [ -e "$unsafe_system/$path_program" ] || [ -L "$unsafe_system/$path_program" ]; then
                die "self-test: a symlinked program in a group-writable directory let $path_program be linked"
            fi
        done
        grep -Fq "another account can change $prog_link_target_dir" \
            "$path_setup_root/unsafe-prog-link-error" ||
            die "self-test: the symlinked program case did not name $prog_link_target_dir: $(cat "$path_setup_root/unsafe-prog-link-error")"
        # Multi-hop relative symlink: install -> hop_dir/link -> ../target/real.
        ln -s "../unsafe-prog-link-target/real-cerulion-netd" "$prog_link_hop_dir/netd-hop"
        rm -f "$prog_link_install/cerulion-netd"
        ln -s "$prog_link_hop_dir/netd-hop" "$prog_link_install/cerulion-netd"
        if system_link_safe "$unsafe_system" "$prog_link_install"; then
            die "self-test: a multi-hop symlinked program into a group-writable directory was reported safe"
        fi
        chmod 0755 "$prog_link_target_dir"
    ) || exit 1
    # Refusing system links on a reinstall removes existing links in the system
    # bin directory that belong to this install and leaves unrelated files and
    # links untouched.
    refusal_home="$path_setup_root/refusal-home"
    refusal_parent="$path_setup_root/refusal-parent"
    refusal_install="$refusal_parent/install"
    refusal_system="$path_setup_root/refusal-system-bin"
    mkdir -p "$refusal_home" "$refusal_install" "$refusal_system"
    chmod 0755 "$refusal_parent" "$refusal_install" "$refusal_system"
    printf '#!/bin/sh\necho unrelated\n' > "$refusal_system/unrelated-tool"
    chmod 0755 "$refusal_system/unrelated-tool"
    ln -s "$path_setup_root/elsewhere/cerulion-netd" "$refusal_system/cerulion-netd"
    path_run_system=$refusal_system
    path_run_path="$refusal_system:$path_clean"
    run_path_setup_install "$refusal_home" "$refusal_install" \
        "$path_setup_root/refusal-first-output" "$path_setup_root/refusal-first-error" ||
        die "self-test: the initial install before refusal cleanup failed"
    for path_program in cerulion cerulion-connectd cerulion-remoted cerulion-rcpd; do
        [ -L "$refusal_system/$path_program" ] ||
            die "self-test: the initial install did not link $path_program into $refusal_system"
    done
    chmod 0775 "$refusal_parent"
    run_path_setup_install "$refusal_home" "$refusal_install" \
        "$path_setup_root/refusal-second-output" "$path_setup_root/refusal-second-error" ||
        die "self-test: the reinstall on refusal cleanup failed"
    for path_program in cerulion cerulion-connectd cerulion-remoted cerulion-rcpd; do
        if [ -e "$refusal_system/$path_program" ] || [ -L "$refusal_system/$path_program" ]; then
            die "self-test: refusal left existing system link $path_program in place"
        fi
        [ -L "$refusal_home/.local/bin/$path_program" ] ||
            die "self-test: refusal did not keep ~/.local/bin/$path_program"
    done
    [ "$(cat "$refusal_system/unrelated-tool")" = "$(printf '#!/bin/sh\necho unrelated')" ] ||
        die "self-test: refusal touched an unrelated file in the system bin directory"
    [ "$(readlink "$refusal_system/cerulion-netd")" = "$path_setup_root/elsewhere/cerulion-netd" ] ||
        die "self-test: refusal touched an unrelated symlink in the system bin directory"
    grep -Fq "another account can change $refusal_parent" "$path_setup_root/refusal-second-error" ||
        die "self-test: refusal did not warn about $refusal_parent: $(cat "$path_setup_root/refusal-second-error")"
    grep -Fq "removed existing Cerulion links in $refusal_system that pointed at this install" \
        "$path_setup_root/refusal-second-error" ||
        die "self-test: refusal did not report removing existing links: $(cat "$path_setup_root/refusal-second-error")"
    chmod 0755 "$refusal_parent"
    # Even when ~/.local/bin IS on PATH (so creation guards skip creating new
    # system links), stale unsafe system links belonging to this install are
    # still detected and removed on reinstall.
    run_path_setup_install "$refusal_home" "$refusal_install" \
        "$path_setup_root/refusal-onpath-setup-output" "$path_setup_root/refusal-onpath-setup-error" ||
        die "self-test: setup install before ~/.local/bin-on-PATH stale-link cleanup failed"
    [ -L "$refusal_system/cerulion" ] ||
        die "self-test: setup install did not create $refusal_system/cerulion"
    chmod 0775 "$refusal_parent"
    path_run_path="$refusal_home/.local/bin:$refusal_system:$path_clean"
    run_path_setup_install "$refusal_home" "$refusal_install" \
        "$path_setup_root/refusal-onpath-output" "$path_setup_root/refusal-onpath-error" ||
        die "self-test: reinstall with ~/.local/bin on PATH failed"
    for path_program in cerulion cerulion-connectd cerulion-remoted cerulion-rcpd; do
        if [ -e "$refusal_system/$path_program" ] || [ -L "$refusal_system/$path_program" ]; then
            die "self-test: reinstall with ~/.local/bin on PATH left stale unsafe system link $path_program"
        fi
    done
    grep -Fq "existing Cerulion links in $refusal_system are unsafe: another account can change $refusal_parent" \
        "$path_setup_root/refusal-onpath-error" ||
        die "self-test: ~/.local/bin-on-PATH cleanup did not warn: $(cat "$path_setup_root/refusal-onpath-error")"
    grep -Fq "removed existing Cerulion links in $refusal_system that pointed at this install" \
        "$path_setup_root/refusal-onpath-error" ||
        die "self-test: ~/.local/bin-on-PATH cleanup did not report removal: $(cat "$path_setup_root/refusal-onpath-error")"
    chmod 0755 "$refusal_parent"
    # When the shared system bin directory itself is unsafe (0775), refusal
    # must NOT unlink through it; existing links stay in place with a warning.
    path_run_path="$refusal_system:$path_clean"
    run_path_setup_install "$refusal_home" "$refusal_install" \
        "$path_setup_root/refusal-sysunsafe-setup-output" "$path_setup_root/refusal-sysunsafe-setup-error" ||
        die "self-test: setup install before unsafe-system-dir arm failed"
    [ -L "$refusal_system/cerulion" ] ||
        die "self-test: setup install did not create $refusal_system/cerulion for unsafe-system-dir arm"
    chmod 0775 "$refusal_system"
    run_path_setup_install "$refusal_home" "$refusal_install" \
        "$path_setup_root/refusal-sysunsafe-output" "$path_setup_root/refusal-sysunsafe-error" ||
        die "self-test: reinstall with unsafe system bin dir failed"
    [ -L "$refusal_system/cerulion" ] ||
        die "self-test: refusal unlinked through an untrusted/group-writable system bin dir"
    grep -Fq "leaving existing Cerulion links in $refusal_system alone because another account can change $refusal_system" \
        "$path_setup_root/refusal-sysunsafe-error" ||
        die "self-test: unsafe system bin dir arm did not warn about leaving links alone: $(cat "$path_setup_root/refusal-sysunsafe-error")"
    chmod 0755 "$refusal_system"
    # An administrator-managed indirect selector symlink (e.g. current/cerulion
    # resolving to the same binary via inode -ef) is left untouched on refusal,
    # while direct installer links are still removed.
    ln -s "$refusal_install" "$refusal_parent/current"
    rm -f "$refusal_system/cerulion"
    ln -s "$refusal_parent/current/cerulion" "$refusal_system/cerulion"
    chmod 0775 "$refusal_parent"
    run_path_setup_install "$refusal_home" "$refusal_install" \
        "$path_setup_root/refusal-selector-output" "$path_setup_root/refusal-selector-error" ||
        die "self-test: reinstall with admin selector link failed"
    [ "$(readlink "$refusal_system/cerulion")" = "$refusal_parent/current/cerulion" ] ||
        die "self-test: refusal removed or changed an admin-managed indirect selector link"
    if [ -e "$refusal_system/cerulion-connectd" ] || [ -L "$refusal_system/cerulion-connectd" ]; then
        die "self-test: refusal did not remove direct installer link beside admin selector link"
    fi
    chmod 0755 "$refusal_parent"
    rm -f "$refusal_parent/current" "$refusal_system/cerulion"
    path_run_system=$unsafe_system
    path_run_path="$unsafe_system:$path_clean"
    # An inherited CERULION_SELF_TEST_REACH_ROOT (or self_test_reach_root) in a
    # normal install run is ignored and cannot shorten the safety walk past a
    # writable ancestor.
    env_reach_home="$path_setup_root/env-reach-home"
    env_reach_parent="$path_setup_root/env-reach-parent"
    env_reach_install="$env_reach_parent/install"
    env_reach_system="$env_reach_parent/sysbin"
    mkdir -p "$env_reach_home" "$env_reach_install" "$env_reach_system"
    chmod 0755 "$env_reach_install" "$env_reach_system"
    chmod 0775 "$env_reach_parent"
    env -u CERULION_HOME -u CERULION_INSTALL_DIR -u CERULION_NO_MODIFY_PATH \
        HOME="$env_reach_home" \
        ZDOTDIR="$env_reach_home" \
        XDG_CONFIG_HOME="$env_reach_home/.config" \
        PATH="$env_reach_system:$path_clean" \
        SHELL=/bin/sh \
        CERULION_SYSTEM_BIN_DIR="$env_reach_system" \
        CERULION_SELF_TEST_REACH_ROOT="$env_reach_parent" \
        self_test_reach_root="$env_reach_parent" \
        "$0" --version v0.1.0 \
        --dir "$env_reach_install" \
        --base-url "$path_run_base_url" \
        >"$path_setup_root/env-reach-output" 2>"$path_setup_root/env-reach-error" ||
        die "self-test: the inherited reach-root install failed"
    for path_program in $LINKED_PROGRAMS; do
        if [ -e "$env_reach_system/$path_program" ] || [ -L "$env_reach_system/$path_program" ]; then
            die "self-test: an inherited CERULION_SELF_TEST_REACH_ROOT let $path_program link through a writable ancestor"
        fi
    done
    (
        self_test_reach_root=
        CERULION_SELF_TEST_REACH_ROOT=$env_reach_parent
        export CERULION_SELF_TEST_REACH_ROOT
        if dir_safe_from_others "$env_reach_install"; then
            die "self-test: dir_safe_from_others honored CERULION_SELF_TEST_REACH_ROOT from env"
        fi
        [ "$unsafe_dir" = "$env_reach_parent" ] ||
            die "self-test: dir_safe_from_others named $unsafe_dir instead of $env_reach_parent"
    ) || exit 1
    chmod 0755 "$env_reach_parent"
    # Ownership: a directory another non-root account owns is refused. Only
    # root can hand a directory to another account, so the arm runs as root.
    if [ "$(id -u)" -eq 0 ]; then
        unsafe_home="$path_setup_root/unsafe-owner-home"
        unsafe_parent="$path_setup_root/unsafe-owner-parent"
        unsafe_install="$unsafe_parent/install"
        mkdir -p "$unsafe_home" "$unsafe_install"
        chmod 0755 "$unsafe_parent" "$unsafe_install"
        chown 65534 "$unsafe_parent"
        run_path_setup_install "$unsafe_home" "$unsafe_install" \
            "$path_setup_root/unsafe-owner-output" "$path_setup_root/unsafe-owner-error" ||
            die "self-test: the foreign-owner install failed"
        [ ! -L "$unsafe_system/cerulion" ] ||
            die "self-test: an install under another account's directory was linked into the system bin directory"
        grep -Fq "another account can change $unsafe_parent" \
            "$path_setup_root/unsafe-owner-error" ||
            die "self-test: the foreign-owner case did not warn"
        chown 0 "$unsafe_parent"
    else
        printf '%s\n' \
            "install.sh self-test: skipping the foreign-owner system link arm because it needs root" >&2
    fi
    # The check itself: / and a 0755 tree are safe, 0775 and 1777 are not.
    dir_safe_from_others / ||
        die "self-test: / was reported writable by another account: $unsafe_dir"
    (
        self_test_reach_root=$path_setup_root
        unit_dir="$path_setup_root/unit/a/b"
        mkdir -p "$unit_dir"
        chmod 0755 "$path_setup_root/unit" "$path_setup_root/unit/a" "$unit_dir"
        dir_safe_from_others "$unit_dir" ||
            die "self-test: a 0755 tree was reported writable by another account: $unsafe_dir"
        for unit_mode in 0775 0757 1777; do
            chmod "$unit_mode" "$path_setup_root/unit/a"
            if dir_safe_from_others "$unit_dir"; then
                die "self-test: a mode $unit_mode parent was reported safe"
            fi
            [ "$unsafe_dir" = "$path_setup_root/unit/a" ] ||
                die "self-test: the mode $unit_mode check named $unsafe_dir"
        done
        chmod 0755 "$path_setup_root/unit/a"
    ) || exit 1
    # A symlink on the way to the install directory is checked where it sits:
    # one inside a group-writable directory is refused, though the directory
    # it points at passes.
    unsafe_home="$path_setup_root/unsafe-symlink-home"
    unsafe_parent="$path_setup_root/unsafe-symlink-parent"
    unsafe_real="$path_setup_root/unsafe-symlink-real"
    mkdir -p "$unsafe_home" "$unsafe_parent" "$unsafe_real/install"
    chmod 0755 "$unsafe_real" "$unsafe_real/install"
    ln -s "$unsafe_real" "$unsafe_parent/link"
    chmod 0775 "$unsafe_parent"
    run_path_setup_install "$unsafe_home" "$unsafe_parent/link/install" \
        "$path_setup_root/unsafe-symlink-output" "$path_setup_root/unsafe-symlink-error" ||
        die "self-test: the install through a symlink failed"
    [ ! -L "$unsafe_system/cerulion" ] ||
        die "self-test: an install through a symlink in a group-writable directory was linked into the system bin directory"
    grep -Fq "another account can change $unsafe_parent" "$path_setup_root/unsafe-symlink-error" ||
        die "self-test: the symlink case did not name its directory: $(cat "$path_setup_root/unsafe-symlink-error")"
    chmod 0755 "$unsafe_parent"
    # In a tree nobody else can change, the same install is linked, and the
    # system links name the physical directory rather than the symlink.
    run_path_setup_install "$unsafe_home" "$unsafe_parent/link/install" \
        "$path_setup_root/safe-symlink-output" "$path_setup_root/safe-symlink-error" ||
        die "self-test: the install through a safe symlink failed"
    unsafe_real_physical=$(CDPATH='' cd -P -- "$unsafe_real/install" && pwd)
    for path_program in $LINKED_PROGRAMS; do
        [ "$(readlink "$unsafe_system/$path_program")" = "$unsafe_real_physical/$path_program" ] ||
            die "self-test: the $path_program system link through a safe symlink reads $(readlink "$unsafe_system/$path_program")"
    done
    # --uninstall through the symlink takes those links back, the one whose
    # program is already gone included.
    rm -f "$unsafe_real/install/cerulion-connectd"
    run_path_setup_install "$unsafe_home" "$unsafe_parent/link/install" \
        "$path_setup_root/safe-symlink-uninstall-output" "$path_setup_root/safe-symlink-uninstall-error" --uninstall ||
        die "self-test: --uninstall through a safe symlink failed: $(cat "$path_setup_root/safe-symlink-uninstall-error")"
    for path_program in $LINKED_PROGRAMS; do
        if [ -e "$unsafe_system/$path_program" ] || [ -L "$unsafe_system/$path_program" ]; then
            die "self-test: --uninstall through a symlink left the $path_program system link"
        fi
    done
    # --uninstall through the symlink still removes the physical-target system
    # links when the physical install directory itself has already been deleted,
    # and even when the symlink's target parent is gone (dangling symlink).
    run_path_setup_install "$unsafe_home" "$unsafe_parent/link/install" \
        "$path_setup_root/safe-symlink-reinstall-output" "$path_setup_root/safe-symlink-reinstall-error" ||
        die "self-test: the reinstall before deleted-target symlink uninstall failed"
    rm -rf "$unsafe_real/install"
    run_path_setup_install "$unsafe_home" "$unsafe_parent/link/install" \
        "$path_setup_root/gone-symlink-uninstall-output" "$path_setup_root/gone-symlink-uninstall-error" --uninstall ||
        die "self-test: --uninstall through a symlink with deleted install dir failed: $(cat "$path_setup_root/gone-symlink-uninstall-error")"
    for path_program in $LINKED_PROGRAMS; do
        if [ -e "$unsafe_system/$path_program" ] || [ -L "$unsafe_system/$path_program" ]; then
            die "self-test: --uninstall through a symlink after deleting install dir left the $path_program system link"
        fi
    done
    mkdir -p "$unsafe_real/install"
    chmod 0755 "$unsafe_real/install"
    run_path_setup_install "$unsafe_home" "$unsafe_parent/link/install" \
        "$path_setup_root/dangling-symlink-reinstall-output" "$path_setup_root/dangling-symlink-reinstall-error" ||
        die "self-test: the reinstall before dangling-symlink uninstall failed"
    rm -rf "$unsafe_real"
    run_path_setup_install "$unsafe_home" "$unsafe_parent/link/install" \
        "$path_setup_root/dangling-symlink-uninstall-output" "$path_setup_root/dangling-symlink-uninstall-error" --uninstall ||
        die "self-test: --uninstall through a dangling symlink failed: $(cat "$path_setup_root/dangling-symlink-uninstall-error")"
    for path_program in $LINKED_PROGRAMS; do
        if [ -e "$unsafe_system/$path_program" ] || [ -L "$unsafe_system/$path_program" ]; then
            die "self-test: --uninstall through a dangling symlink left the $path_program system link"
        fi
    done
    # --uninstall through a symlink whose target contains `..` (e.g.
    # tree/spare/../bin) normalizes the recovered physical path even after the
    # entire target tree has been deleted.
    dotdot_home="$path_setup_root/dotdot-home"
    dotdot_tree="$path_setup_root/dotdot-tree"
    dotdot_alias="$path_setup_root/dotdot-alias"
    mkdir -p "$dotdot_home" "$dotdot_tree/spare" "$dotdot_tree/bin"
    chmod 0755 "$dotdot_tree" "$dotdot_tree/spare" "$dotdot_tree/bin"
    ln -s "$dotdot_tree/spare/../bin" "$dotdot_alias"
    run_path_setup_install "$dotdot_home" "$dotdot_alias" \
        "$path_setup_root/dotdot-install-output" "$path_setup_root/dotdot-install-error" ||
        die "self-test: install through a ..-containing symlink failed"
    dotdot_physical=$(CDPATH='' cd -P -- "$dotdot_tree/bin" && pwd)
    for path_program in $LINKED_PROGRAMS; do
        [ "$(readlink "$unsafe_system/$path_program")" = "$dotdot_physical/$path_program" ] ||
            die "self-test: ..-symlink install did not link $path_program to $dotdot_physical"
    done
    rm -rf "$dotdot_tree"
    run_path_setup_install "$dotdot_home" "$dotdot_alias" \
        "$path_setup_root/dotdot-uninstall-output" "$path_setup_root/dotdot-uninstall-error" --uninstall ||
        die "self-test: --uninstall through a deleted ..-symlink failed: $(cat "$path_setup_root/dotdot-uninstall-error")"
    for path_program in $LINKED_PROGRAMS; do
        if [ -e "$unsafe_system/$path_program" ] || [ -L "$unsafe_system/$path_program" ]; then
            die "self-test: --uninstall through a deleted ..-symlink left the $path_program system link"
        fi
    done
    # A macOS ACL entry that lets another account write is refused although
    # the mode bits pass; the stock home entry (everyone deny delete) is not.
    acl_dir="$path_setup_root/unit-acl"
    mkdir -p "$acl_dir"
    chmod 0755 "$acl_dir"
    if chmod +a "everyone deny delete" "$acl_dir" 2>/dev/null; then
        # The entries come off before a failure exits: the deny entry would
        # stop the scratch tree's removal.
        acl_status=0
        (
            self_test_reach_root=$path_setup_root
            dir_safe_from_others "$acl_dir" ||
                die "self-test: a deny-only ACL was reported writable by another account"
            chmod +a "everyone allow add_file,delete_child" "$acl_dir" ||
                die "self-test: could not add an allow ACL entry"
            if dir_safe_from_others "$acl_dir"; then
                die "self-test: an ACL that lets everyone add files was reported safe"
            fi
        ) || acl_status=1
        chmod -N "$acl_dir"
        [ "$acl_status" -eq 0 ] || exit 1
    else
        printf '%s\n' \
            "install.sh self-test: skipping the macOS ACL arm because chmod +a is unavailable" >&2
    fi
    path_run_system="$path_setup_root/system-bin"
    chmod 0755 "$path_run_system"
    system_install_physical=$(CDPATH='' cd -P -- "$system_install" && pwd)
    path_run_path="$path_run_system:$path_clean"
    path_run_shell=/usr/bin/fish
    run_path_setup_install "$system_home" "$system_install" \
        "$path_setup_root/system-output" "$path_setup_root/system-error" ||
        die "self-test: the install with a writable system bin directory failed"
    for path_program in $LINKED_PROGRAMS; do
        [ "$(readlink "$path_run_system/$path_program")" = "$system_install_physical/$path_program" ] ||
            die "self-test: a writable system bin directory on PATH did not get the $path_program link"
        [ -L "$system_home/.local/bin/$path_program" ] ||
            die "self-test: the system bin links replaced the ~/.local/bin ones"
    done
    [ "$(tail -n 1 "$path_setup_root/system-output")" = 'cerulion is ready in this terminal; sign in once with cerulion login' ] ||
        die "self-test: an install linked into the system bin directory ended with: $(tail -n 1 "$path_setup_root/system-output")"
    fish_home="$path_setup_root/fish-home"
    fish_install="$path_setup_root/fish-install"
    mkdir -p "$fish_home" "$fish_install"
    path_run_path=$path_clean
    run_path_setup_install "$fish_home" "$fish_install" \
        "$path_setup_root/fish-output" "$path_setup_root/fish-error" ||
        die "self-test: the install under fish failed"
    [ "$(readlink "$path_run_system/cerulion")" = "$system_install_physical/cerulion" ] ||
        die "self-test: a system bin directory off this PATH was linked"
    if grep -Fq "$path_run_system" "$path_setup_root/fish-error"; then
        die "self-test: an install with the system bin directory off PATH tried to link there"
    fi
    [ "$(tail -n 1 "$path_setup_root/fish-output")" = "To use cerulion in this terminal, run source $(fish_quote "$fish_home/.cerulion/env.fish") (new terminals already have it), then sign in once with cerulion login" ] ||
        die "self-test: an install under fish ended with: $(tail -n 1 "$path_setup_root/fish-output")"
    path_run_shell=/bin/sh
    path_run_system="$path_setup_root/no-system-bin"
    path_run_reach_root=/

    # --uninstall takes back exactly what the install wrote: the user's own
    # profile lines, the sign-in data in ~/.cerulion and links that are not
    # this install's stay.
    printf '%s\n' 'alias keep=mine' >> "$first_home/.bashrc"
    : > "$first_home/.cerulion/credentials"
    run_path_setup_install "$first_home" "$first_install" \
        "$path_setup_root/uninstall-output" "$path_setup_root/uninstall-error" --uninstall ||
        die "self-test: --uninstall failed: $(cat "$path_setup_root/uninstall-error")"
    [ ! -e "$first_install" ] ||
        die "self-test: --uninstall left the install directory"
    for path_program in $LINKED_PROGRAMS; do
        if [ -e "$first_home/.local/bin/$path_program" ] || [ -L "$first_home/.local/bin/$path_program" ]; then
            die "self-test: --uninstall left the $path_program link"
        fi
    done
    for path_profile in "$first_home/.profile" "$first_home/.zshenv" "$first_home/.bashrc"; do
        if grep -Fq "$PROFILE_MARKER" "$path_profile"; then
            die "self-test: --uninstall left the PATH line in $path_profile"
        fi
    done
    grep -Fxq 'alias keep=mine' "$first_home/.bashrc" ||
        die "self-test: --uninstall removed a line it did not write"
    [ ! -e "$first_fish_profile" ] ||
        die "self-test: --uninstall left the fish profile"
    if [ -e "$first_env" ] || [ -e "$first_env_fish" ]; then
        die "self-test: --uninstall left an env file"
    fi
    [ -e "$first_home/.cerulion/credentials" ] ||
        die "self-test: --uninstall removed the sign-in data"
    grep -Fq 'keeps your sign-in and settings' "$path_setup_root/uninstall-output" ||
        die "self-test: --uninstall did not say what it kept"
    run_path_setup_install "$first_home" "$first_install" \
        "$path_setup_root/uninstall-again-output" "$path_setup_root/uninstall-again-error" --uninstall ||
        die "self-test: a second --uninstall failed"
    grep -Fq "Nothing installed in $first_install" "$path_setup_root/uninstall-again-output" ||
        die "self-test: a second --uninstall did not say there was nothing left"
    run_path_setup_install "$foreign_home" "$foreign_install" \
        "$path_setup_root/uninstall-foreign-output" "$path_setup_root/uninstall-foreign-error" --uninstall ||
        die "self-test: --uninstall beside foreign links failed"
    if ! [ -f "$foreign_home/.local/bin/cerulion" ] || ! [ -L "$foreign_home/.local/bin/cerulion-netd" ]; then
        die "self-test: --uninstall removed a link or file it did not make"
    fi
    [ ! -L "$foreign_home/.local/bin/cerulion-connectd" ] ||
        die "self-test: --uninstall left this install's own link beside foreign ones"
    path_run_system="$path_setup_root/system-bin"
    run_path_setup_install "$system_home" "$system_install" \
        "$path_setup_root/uninstall-system-output" "$path_setup_root/uninstall-system-error" --uninstall ||
        die "self-test: --uninstall of a system-linked install failed"
    [ ! -L "$path_run_system/cerulion" ] ||
        die "self-test: --uninstall left the system bin link"
    path_run_system="$path_setup_root/no-system-bin"
    umask "$self_test_umask"
    unmarked_home="$path_setup_root/unmarked-home"
    unmarked_install="$path_setup_root/unmarked-install"
    mkdir -p "$unmarked_home/.cerulion" "$unmarked_install"
    printf '%s\n' 'not ours' > "$unmarked_install/cerulion"
    profile_source_line "$unmarked_home/.cerulion/env" > "$unmarked_home/.profile"
    printf '%s\n' "$ENV_FILE_HEADER" > "$unmarked_home/.cerulion/env"
    if run_path_setup_install "$unmarked_home" "$unmarked_install" \
        "$path_setup_root/unmarked-output" "$path_setup_root/unmarked-error" --uninstall; then
        die "self-test: --uninstall of a directory without the marker succeeded"
    fi
    [ "$(cat "$unmarked_install/cerulion")" = 'not ours' ] ||
        die "self-test: --uninstall removed a program from a directory without the marker"
    if ! grep -Fq "$PROFILE_MARKER" "$unmarked_home/.profile" ||
        [ ! -f "$unmarked_home/.cerulion/env" ]; then
        die "self-test: a refused --uninstall still removed the PATH setup"
    fi
    if grep -Fq 'Cerulion is uninstalled' "$path_setup_root/unmarked-output"; then
        die "self-test: a refused --uninstall reported success"
    fi
    # A second install elsewhere: uninstalling it keeps the PATH setup that
    # names the first.
    second_copy="$path_setup_root/second-copy"
    mkdir -p "$second_copy"
    run_path_setup_install "$onpath_home" "$second_copy" \
        "$path_setup_root/second-copy-output" "$path_setup_root/second-copy-error" --no-modify-path ||
        die "self-test: the second copy install failed"
    run_path_setup_install "$onpath_home" "$second_copy" \
        "$path_setup_root/second-copy-un-output" "$path_setup_root/second-copy-un-error" --uninstall ||
        die "self-test: uninstalling the second copy failed"
    if [ ! -f "$onpath_home/.cerulion/env" ] ||
        ! grep -Fq "$PROFILE_MARKER" "$onpath_home/.profile"; then
        die "self-test: uninstalling a second copy removed the first copy's PATH setup"
    fi
    [ ! -e "$second_copy" ] ||
        die "self-test: uninstalling the second copy left it in place"
    # A typo that is a prefix of the real directory matches nothing.
    run_path_setup_install "$onpath_home" "${onpath_install%?}" \
        "$path_setup_root/typo-output" "$path_setup_root/typo-error" --uninstall ||
        die "self-test: an --uninstall of a missing directory failed"
    if [ ! -f "$onpath_home/.cerulion/env" ] ||
        ! grep -Fq "$PROFILE_MARKER" "$onpath_home/.profile"; then
        die "self-test: an --uninstall of a prefix typo removed the real install's PATH setup"
    fi
    grep -Fxq 'Nothing of this installer was found to remove' "$path_setup_root/typo-output" ||
        die "self-test: an --uninstall that removed nothing did not say so"
    path_run_path=$path_clean

    nomod_home="$path_setup_root/nomod-home"
    nomod_install="$path_setup_root/nomod-install"
    mkdir -p "$nomod_home" "$nomod_install"
    run_path_setup_install "$nomod_home" "$nomod_install" \
        "$path_setup_root/nomod-output" "$path_setup_root/nomod-error" --no-modify-path ||
        die "self-test: the --no-modify-path install failed"
    if [ -e "$nomod_home/.cerulion/env" ] || [ -e "$nomod_home/.profile" ] ||
        [ -e "$nomod_home/.local" ]; then
        die "self-test: --no-modify-path still changed the home directory"
    fi
    grep -Fq 'Add tools to PATH' "$path_setup_root/nomod-output" ||
        die "self-test: --no-modify-path printed no PATH to set"
    grep -Fq 'cerulion login' "$path_setup_root/nomod-output" ||
        die "self-test: --no-modify-path did not name the sign-in command"

    envvar_home="$path_setup_root/envvar-home"
    envvar_install="$path_setup_root/envvar-install"
    mkdir -p "$envvar_home" "$envvar_install"
    env -u CERULION_HOME -u CERULION_INSTALL_DIR \
        HOME="$envvar_home" \
        ZDOTDIR="$envvar_home" \
        XDG_CONFIG_HOME="$envvar_home/.config" \
        CERULION_NO_MODIFY_PATH=1 \
        "$0" --version v0.1.0 \
        --dir "$envvar_install" \
        --base-url "file://$signal_fixture_dir" \
        >"$path_setup_root/envvar-output" 2>"$path_setup_root/envvar-error" ||
        die "self-test: the CERULION_NO_MODIFY_PATH install failed"
    if [ -e "$envvar_home/.cerulion/env" ] || [ -e "$envvar_home/.profile" ]; then
        die "self-test: CERULION_NO_MODIFY_PATH still changed the home directory"
    fi
    grep -Fq 'Add tools to PATH' "$path_setup_root/envvar-output" ||
        die "self-test: CERULION_NO_MODIFY_PATH printed no PATH to set"

    link_home="$path_setup_root/link-home"
    link_install="$path_setup_root/link-install"
    link_outside="$path_setup_root/outside"
    mkdir -p "$link_home" "$link_install" "$link_outside"
    : > "$link_outside/profile"
    ln -s "$link_outside/profile" "$link_home/.profile"
    : > "$link_home/inside-bashrc"
    ln -s "$link_home/inside-bashrc" "$link_home/.bashrc"
    run_path_setup_install "$link_home" "$link_install" \
        "$path_setup_root/link-output" "$path_setup_root/link-error" ||
        die "self-test: the symlinked-profile install failed"
    if grep -Fq "$PROFILE_MARKER" "$link_outside/profile"; then
        die "self-test: a profile linked out of the home directory was edited"
    fi
    grep -Fq 'symlink out of your home directory' "$path_setup_root/link-error" ||
        die "self-test: the refusal to edit a linked profile was not reported"
    grep -Fq "$PROFILE_MARKER" "$link_home/inside-bashrc" ||
        die "self-test: a profile linked inside the home directory was skipped"
    if ! command -v fish >/dev/null 2>&1; then
        if [ -e "$link_home/.config/fish/conf.d/cerulion.fish" ]; then
            die "self-test: a fish profile was written on a host without fish"
        fi
    fi

    nohome_install="$path_setup_root/nohome-install"
    mkdir -p "$nohome_install"
    env -u HOME -u ZDOTDIR -u XDG_CONFIG_HOME -u CERULION_HOME \
        -u CERULION_INSTALL_DIR -u CERULION_NO_MODIFY_PATH \
        "$0" --version v0.1.0 \
        --dir "$nohome_install" \
        --base-url "file://$signal_fixture_dir" \
        >"$path_setup_root/nohome-output" 2>"$path_setup_root/nohome-error" ||
        die "self-test: the install without HOME failed"
    grep -Fq 'HOME is unset' "$path_setup_root/nohome-error" ||
        die "self-test: the install without HOME did not say why no profile changed"
    grep -Fq 'Add tools to PATH' "$path_setup_root/nohome-output" ||
        die "self-test: the install without HOME printed no PATH to set"

    cleanup_owner_test
    trap - 0
    printf '%s\n' "install.sh self-test passed"
}

resolve_install_dir() {
    requested_explicit=$1
    requested_dir=$2
    if [ "$requested_explicit" -eq 1 ]; then
        printf '%s\n' "$requested_dir"
    elif [ -n "${CERULION_INSTALL_DIR:-}" ]; then
        printf '%s\n' "$CERULION_INSTALL_DIR"
    elif [ -n "${HOME:-}" ]; then
        printf '%s\n' "$HOME/.cerulion/bin"
    else
        die "neither --dir nor CERULION_INSTALL_DIR was given and HOME is unset"
    fi
}

classify_lock_owner() {
    lock_path_to_classify=$1
    [ -f "$lock_path_to_classify" ] || {
        printf '%s\n' "invalid"
        return 0
    }
    owner=$(cat "$lock_path_to_classify" 2>/dev/null || true)
    case "$owner" in
        ''|0|*[!0-9]*)
            printf '%s\n' "invalid"
            ;;
        *)
            if kill -0 "$owner" 2>/dev/null; then
                printf '%s\n' "live"
            else
                printf '%s\n' "dead"
            fi
            ;;
    esac
}

lock_path_is_regular_or_absent() {
    lock_path_to_check=$1
    [ ! -e "$lock_path_to_check" ] || [ -f "$lock_path_to_check" ]
}

die_stranded_lock() {
    expiration_state=$1
    case "$expiration_state" in
    live)
        die "another Cerulion installation is in progress: $lock_path (lock is held by a live PID)"
        ;;
    dead)
        die "could not acquire installer lock at $lock_path: owner PID is no longer running; delete $lock_path if no installation is running"
        ;;
    invalid)
        die "could not acquire installer lock at $lock_path: owner contents are unreadable; delete $lock_path if no installation is running"
        ;;
    *)
        die "could not acquire installer lock at $lock_path: unexpected owner state: $expiration_state"
        ;;
    esac
}

download() {
    download_url=$1
    download_path=$2
    run_foreground curl -fL --retry 3 --retry-delay 1 --silent --show-error \
        "$download_url" -o "$download_path" ||
        die "download failed: $download_url"
}

verify_checksum() {
    checksum_path=$1
    archive_path=$2
    expected_checksum=$(awk 'NF { print $1; exit }' "$checksum_path")
    printf '%s' "$expected_checksum" | grep -Eq '^[[:xdigit:]]{64}$' ||
        die "invalid SHA-256 sidecar: $checksum_path"

    if ! actual_checksum=$(sha256_digest "$archive_path"); then
        die "neither sha256sum nor shasum is available; refusing an unverified download"
    fi
    [ "$actual_checksum" = "$expected_checksum" ] ||
        die "checksum mismatch for $(basename "$archive_path")"
}

version=""
install_dir=""
install_dir_explicit=0
base_url=$DEFAULT_BASE_URL
stable_base_url=$DEFAULT_STABLE_BASE_URL
base_url_explicit=0
self_test_requested=0
self_test_reach_root=""
uninstall_requested=0
modify_path=1
if [ -n "${CERULION_NO_MODIFY_PATH:-}" ]; then
    modify_path=0
fi

while [ "$#" -gt 0 ]; do
    case "$1" in
        --version)
            [ "$#" -ge 2 ] || die "--version requires vX.Y.Z[-PRERELEASE]"
            version=$2
            shift 2
            ;;
        --dir)
            [ "$#" -ge 2 ] || die "--dir requires a directory"
            install_dir=$2
            install_dir_explicit=1
            shift 2
            ;;
        --base-url)
            [ "$#" -ge 2 ] || die "--base-url requires a URL"
            base_url=${2%/}
            # One override moves both roots: the channel file is served from
            # the same place as the archives, so a fixture directory holding a
            # `stable.txt` resolves its own version.
            stable_base_url=$base_url
            base_url_explicit=1
            shift 2
            ;;
        --no-modify-path)
            modify_path=0
            shift
            ;;
        --uninstall)
            uninstall_requested=1
            shift
            ;;
        --self-test)
            self_test_requested=1
            shift
            ;;
        --self-test-reach-root)
            [ "$#" -ge 2 ] || die "--self-test-reach-root requires a directory"
            self_test_reach_root=$2
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            usage >&2
            die "unknown option: $1"
            ;;
    esac
done

if [ "$self_test_requested" -eq 1 ]; then
    self_test
    exit 0
fi

install_dir=$(resolve_install_dir "$install_dir_explicit" "$install_dir")

if [ "$uninstall_requested" -eq 1 ]; then
    uninstall_cerulion "$install_dir"
    exit $?
fi

command -v curl >/dev/null 2>&1 ||
    die "curl is required to install Cerulion"
command -v tar >/dev/null 2>&1 ||
    die "tar is required to install Cerulion"

if [ -z "$version" ]; then
    stable_channel_quiet=1
    resolve_stable_release "$stable_base_url" ||
        exit 1
    version=$stable_tag
elif ! valid_version "$version"; then
    die "invalid version '$version'; expected vX.Y.Z[-PRERELEASE]"
fi

target=$(platform_target "$(uname -s)" "$(uname -m)") || {
    printf '%s\n' \
        "error: unsupported platform; build from source" >&2
    exit 1
}
if is_wsl2; then
    printf '%s\n' \
        "warning: WSL2 is unverified and unsupported; proceeding with the Linux artifact" >&2
fi

archive_name="cerulion-${version#v}-${target}.tar.gz"
archive_stem=${archive_name%.tar.gz}
workdir=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-install.XXXXXX") ||
    die "could not create a temporary directory"
foreground_child_pid=""
cleanup() {
    status=$?
    rm -rf "$workdir" || status=1
    release_lock || status=1
    exit "$status"
}
interrupt_install() {
    interrupt_status=$1
    trap '' HUP INT TERM
    if [ -n "${foreground_child_pid:-}" ]; then
        terminate_process_tree "$foreground_child_pid"
        wait "$foreground_child_pid" 2>/dev/null || :
        foreground_child_pid=""
    fi
    exit "$interrupt_status"
}
trap cleanup EXIT
trap 'interrupt_install 129' HUP
trap 'interrupt_install 130' INT
trap 'interrupt_install 143' TERM

download "${base_url}/${version}/${archive_name}" "$workdir/$archive_name"
download "${base_url}/${version}/${archive_name}.sha256" "$workdir/$archive_name.sha256"
verify_checksum "$workdir/$archive_name.sha256" "$workdir/$archive_name"

run_foreground tar -xzf "$workdir/$archive_name" -C "$workdir" ||
    die "could not extract $archive_name"
archive_dir="$workdir/$archive_stem"
archive_files="cerulion cerulion-netd cerulion-connectd"
for binary in $archive_files; do
    [ -f "$archive_dir/$binary" ] ||
        die "archive is missing $binary"
done
# cerulion-remoted (remote-access daemon) and cerulion-rcpd (Robot Context
# Protocol daemon) are installed beside the other programs. Each is taken when
# the archive carries it rather than required, so releases that predate it
# still install.
for optional_binary in cerulion-remoted cerulion-rcpd; do
    if [ -f "$archive_dir/$optional_binary" ]; then
        archive_files="$archive_files $optional_binary"
    fi
done
# The ROS 2 Jazzy rmw and the heap hook ship in the Linux archives and are
# installed beside the CLI, where `cerulion ros2 run` looks for both. Each is
# taken when the archive carries it rather than required, so releases that
# predate them and the macOS archives (ROS 2 Jazzy has no macOS binaries)
# still install.
installed_libraries=
for library in librmw_cerulion.so libcerulion_heaphook.so; do
    if [ -f "$archive_dir/$library" ]; then
        archive_files="$archive_files $library"
        installed_libraries="$installed_libraries $library"
    fi
done

# harness/, the agent harness tree, ships in every archive from 2.1.0 and is
# installed beside the CLI, where the CLI looks for it. It is taken when the
# archive carries it rather than required, so releases that predate it still
# install. It must hold regular files and directories only.
archive_harness=0
if [ -e "$archive_dir/harness" ] || [ -L "$archive_dir/harness" ]; then
    if [ -L "$archive_dir/harness" ] || [ ! -d "$archive_dir/harness" ]; then
        die "archive's harness is not a directory"
    fi
    harness_odd=$(find "$archive_dir/harness" ! -type f ! -type d -print) ||
        die "could not read the archive's harness"
    [ -z "$harness_odd" ] ||
        die "archive's harness holds an entry that is not a regular file or a directory"
    archive_harness=1
fi

# The archive's own provisioning helper runs, inside the verified archive.
# From 2.0.0 it is install_rust.sh alone, which installs current stable Rust.
# A 1.x archive pairs it with rustc-version.txt, the compiler metadata its
# helper takes as an argument, so an explicit --version keeps that release's
# compiler. Older archives contain binaries only.
rust_setup=0
rust_metadata=
if [ -e "$archive_dir/install_rust.sh" ]; then
    [ -f "$archive_dir/install_rust.sh" ] ||
        die "archive is missing part of its Rust/Cargo setup"
    if [ -e "$archive_dir/rustc-version.txt" ]; then
        [ -f "$archive_dir/rustc-version.txt" ] ||
            die "archive is missing part of its Rust/Cargo setup"
        rust_metadata=$archive_dir/rustc-version.txt
    fi
    rust_setup=1
elif [ -e "$archive_dir/rustc-version.txt" ]; then
    die "archive is missing part of its Rust/Cargo setup"
else
    printf '%s\n' 'warning: this older release archive does not include automatic Rust/Cargo setup' >&2
fi

# `cerulion rcp` never takes the harness beside the CLI when every user can
# write the CLI's directory or the harness, so the install directory and the
# folders above it that mkdir makes for it get no group or other write
# whatever the umask, and an install directory every user can already write
# is named. The umask, not a chmod afterwards, keeps a directory that already
# exists (one a `..` in the path reaches, say) as it is, and leaves no moment
# when a new one is open.
install_dir_existed=0
if [ -d "$install_dir" ]; then
    install_dir_existed=1
fi
(umask go-w && mkdir -p "$install_dir") ||
    die "could not create the install directory $install_dir"
if [ "$install_dir_existed" -eq 1 ] && [ "$archive_harness" -eq 1 ] &&
    [ -n "$(find -H "$install_dir" -prune -perm -0002 -print 2>/dev/null)" ]; then
    # A sticky directory such as /tmp is meant to be writable by every user,
    # so the warning offers no chmod for it.
    if [ -n "$(find -H "$install_dir" -prune -perm -1000 -print 2>/dev/null)" ]; then
        printf 'warning: every user can write %s, so cerulion rcp will not use the harness installed there\n' \
            "$install_dir" >&2
    else
        printf 'warning: every user can write %s, so cerulion rcp will not use the harness installed there; run chmod o-w %s to use it\n' \
            "$install_dir" "$install_dir" >&2
    fi
fi
lock_path="$install_dir/.cerulion-install.lock"
lock_temp_path=
lock_claim_identity=
lock_released=0
owner_invalid_since=0
lock_attempt=1
lock_absent_attempts=0
# The hardlink is the only ownership operation: stale locks fail closed because
# release_lock covers normal exit and ordinary signals, while SIGKILL or machine
# death can leave one clearly named file for the user to delete.
while :; do
    lock_temp_path=$(mktemp "$install_dir/.cerulion-install-lock.XXXXXX") ||
        die "could not prepare ownership of install lock: $lock_path"
    printf '%s\n' "$$" > "$lock_temp_path" ||
        die "could not prepare ownership of install lock: $lock_path"
    if ! lock_path_is_regular_or_absent "$lock_path"; then
        die "could not create the install lock at $lock_path: lock path is not a regular file"
    fi
    lock_ln_error=$(ln "$lock_temp_path" "$lock_path" 2>&1) &&
    lock_claimed=1 || lock_claimed=0
    if [ "$lock_claimed" -eq 1 ]; then
        if lock_claim_matches "$lock_temp_path" "$lock_path"; then
            lock_claim_identity=$(file_identity "$lock_path") ||
                die "could not identify the acquired installer lock: $lock_path"
            rm -f "$lock_temp_path"
            break
        fi
        if [ -d "$lock_path" ]; then
            lock_stray_path="$lock_path/${lock_temp_path##*/}"
            if lock_claim_matches "$lock_temp_path" "$lock_stray_path"; then
                rm -f "$lock_stray_path" ||
                    die "could not clean up stray installer lock link: $lock_stray_path"
            fi
        fi
        rm -f "$lock_temp_path"
        die "could not create the install lock at $lock_path: lock claim changed during acquisition"
    fi
    rm -f "$lock_temp_path"
    if [ -e "$lock_path" ]; then
        lock_absent_attempts=0
    else
        lock_absent_attempts=$((lock_absent_attempts + 1))
        if [ "$lock_absent_attempts" -ge 3 ]; then
            lock_ln_error=${lock_ln_error:-unknown hardlink error}
            die "could not create the install lock at $lock_path; hardlinks may be unsupported there: $lock_ln_error"
        fi
    fi
    if [ "$lock_attempt" -ge 60 ]; then
        owner_state=$(classify_lock_owner "$lock_path")
        if [ "$owner_state" = invalid ]; then
            now=$(date +%s)
            if [ "$owner_invalid_since" -eq 0 ]; then
                owner_invalid_since=$now
            fi
            if [ "$((now - owner_invalid_since))" -lt 10 ]; then
                sleep 1
                continue
            fi
        fi
        die_stranded_lock "$owner_state"
    fi
    lock_attempt=$((lock_attempt + 1))
    owner_state=$(classify_lock_owner "$lock_path")
    case "$owner_state" in
    live|dead)
        owner_invalid_since=0
        ;;
    invalid)
        now=$(date +%s)
        if [ "$owner_invalid_since" -eq 0 ]; then
            owner_invalid_since=$now
        fi
        ;;
    esac
    sleep 1
done
cleanup_lock() {
    status=$?
    cleanup_failed=0
    rm -rf "$workdir" || cleanup_failed=1
    [ "$cleanup_failed" -eq 0 ] || status=1
    if ! release_lock; then
        status=1
    fi
    exit "$status"
}
trap cleanup_lock EXIT
# The harness destination is read here, under the lock and before anything is
# provisioned or replaced. An archive that carries harness/ replaces a tree
# this installer placed and refuses anything else at that name; an archive
# without one removes a tree this installer placed and leaves anything else
# alone.
harness_replace=0
harness_replace_id=
if [ -L "$install_dir/harness" ]; then
    [ "$archive_harness" -eq 0 ] ||
        die "installation destination is a symbolic link: $install_dir/harness; move it away and run the install again"
elif [ -d "$install_dir/harness" ]; then
    if harness_is_ours "$install_dir"; then
        harness_replace=1
        harness_replace_id=$(file_identity "$install_dir/harness") ||
            die "could not read installation destination: $install_dir/harness"
    elif [ "$archive_harness" -eq 1 ]; then
        die "installation destination $install_dir/harness was not installed by this installer; move it away and run the install again"
    fi
elif [ -e "$install_dir/harness" ]; then
    [ "$archive_harness" -eq 0 ] ||
        die "installation destination is not a directory: $install_dir/harness; move it away and run the install again"
fi
# Provision only while owning the install lock, before staging any binaries.
if [ "$rust_setup" -eq 1 ]; then
    # rustup fetches its own installer and one minimal toolchain here, which is
    # several times the size of the Cerulion archive and the slow part of the
    # install on a metered or tethered link. Say so before it starts. The
    # helper this step runs fetches nothing when a Rust it accepts is already
    # installed, which a returning user usually has, so the size is stated as
    # the case it applies to rather than as a promise.
    printf '%s\n' \
        'Setting up Rust and Cargo for building nodes; where the Rust it needs is not already installed this downloads about 140 MB'
    run_foreground sh "$archive_dir/install_rust.sh" ${rust_metadata:+"$rust_metadata"} ||
        die "Rust/Cargo setup failed; Cerulion binaries have not been replaced"
fi
transaction_dir=""
replaced_binaries=""
activation_validated_binaries=""
destination_type() {
    # shellcheck disable=SC2012
    destination_mode=$(ls -ld "$1" 2>/dev/null | awk 'NR == 1 { print substr($1, 1, 1) }')
    case "$destination_mode" in
        p) printf '%s\n' fifo ;;
        s) printf '%s\n' socket ;;
        c) printf '%s\n' character-device ;;
        b) printf '%s\n' block-device ;;
        *) printf '%s\n' special-file ;;
    esac
}
cleanup_install() {
    trap '' HUP INT TERM
    status=$cleanup_status
    rollback_failed=0
    not_restored=""
    # Every destination write replaces a link or regular file; it never
    # follows a link or writes inside a real directory.
    if [ "$status" -ne 0 ] && [ -n "$transaction_dir" ] && [ -n "$replaced_binaries" ]; then
        for binary in $replaced_binaries; do
            if [ -f "$transaction_dir/backup/$binary" ] ||
                [ -L "$transaction_dir/backup/$binary" ]; then
                if [ -L "$install_dir/$binary" ]; then
                    rm -f "$install_dir/$binary" || {
                        rollback_failed=1
                        not_restored="$not_restored $binary"
                        continue
                    }
                elif [ -d "$install_dir/$binary" ]; then
                    if printf ' %s ' "$activation_validated_binaries" |
                        grep -qF " $binary "; then
                        if ! raced_activation_directory_cleanup "$binary"; then
                            printf 'error: installation destination is a directory: %s\n' \
                                "$install_dir/$binary" >&2
                            rollback_failed=1
                            not_restored="$not_restored $binary"
                            continue
                        fi
                    else
                        printf 'error: installation destination is a directory: %s\n' \
                            "$install_dir/$binary" >&2
                        rollback_failed=1
                        not_restored="$not_restored $binary"
                        continue
                    fi
                fi
                if ! mv -f "$transaction_dir/backup/$binary" "$install_dir/$binary"; then
                    rollback_failed=1
                    not_restored="$not_restored $binary"
                fi
            else
                if [ -L "$install_dir/$binary" ]; then
                    if ! rm -f "$install_dir/$binary"; then
                        rollback_failed=1
                        not_restored="$not_restored $binary"
                    fi
                elif [ -d "$install_dir/$binary" ]; then
                    if printf ' %s ' "$activation_validated_binaries" |
                        grep -qF " $binary "; then
                        if ! raced_activation_directory_cleanup "$binary"; then
                            printf 'error: installation destination is a directory: %s\n' \
                                "$install_dir/$binary" >&2
                            rollback_failed=1
                            not_restored="$not_restored $binary"
                        fi
                    else
                        printf 'error: installation destination is a directory: %s\n' \
                            "$install_dir/$binary" >&2
                        rollback_failed=1
                        not_restored="$not_restored $binary"
                    fi
                elif ! rm -f "$install_dir/$binary"; then
                    rollback_failed=1
                    not_restored="$not_restored $binary"
                fi
            fi
        done
    fi
    # The harness tree: the staged tree comes back out of the install
    # directory if it moved in, then the tree it replaced moves back.
    # Only the tree this install moved in is removed, found by its identity:
    # a move onto a directory that appeared meanwhile put it inside that one.
    harness_not_restored=0
    harness_backup_restored=0
    if [ "$status" -ne 0 ] && [ -n "$transaction_dir" ]; then
        if [ "$harness_activated" -eq 1 ] && [ ! -e "$transaction_dir/staged/harness" ]; then
            if harness_moved_in=$(harness_moved_tree); then
                rm -rf "$harness_moved_in" || harness_not_restored=1
            else
                harness_not_restored=1
            fi
        fi
        if [ "$harness_backed_up" -eq 1 ] && [ -d "$transaction_dir/backup/harness" ]; then
            if [ -e "$install_dir/harness" ] || [ -L "$install_dir/harness" ] ||
                ! mv "$transaction_dir/backup/harness" "$install_dir/harness"; then
                harness_not_restored=1
            else
                harness_backup_restored=1
            fi
        fi
        if [ "$harness_not_restored" -eq 1 ]; then
            rollback_failed=1
        fi
    fi
    # A link removed for a program this install took out is put back once the
    # rollback above restored that program, unless the name is taken again.
    if [ "$status" -ne 0 ] && [ -n "$removed_own_links" ]; then
        restore_old_ifs=$IFS
        IFS='
'
        set -f
        for restore_link in $removed_own_links; do
            restore_target="$install_dir_absolute/${restore_link##*/}"
            if [ -e "$restore_target" ] && [ ! -e "$restore_link" ] && [ ! -L "$restore_link" ]; then
                if ! ln -s "$restore_target" "$restore_link"; then
                    rollback_failed=1
                    not_restored="$not_restored $restore_link"
                fi
            fi
        done
        set +f
        IFS=$restore_old_ifs
    fi
    # A signal between the marker's temporary file and its move leaves that
    # file beside the binaries; it belongs to this transaction.
    if [ "$status" -ne 0 ] && [ -n "$marker_tmp" ] && [ -f "$marker_tmp" ] && [ ! -L "$marker_tmp" ]; then
        rm -f "$marker_tmp" || :
    fi
    if [ "$status" -ne 0 ] && [ "$marker_replaced" -eq 1 ]; then
        if [ -f "$transaction_dir/backup/.cerulion-provenance.json" ]; then
            # A directory (or a link) in the marker's place would take the
            # backup inside it; keep the backup in the transaction instead.
            if [ -d "$install_dir/.cerulion-provenance.json" ] ||
                [ -L "$install_dir/.cerulion-provenance.json" ] ||
                ! mv -f "$transaction_dir/backup/.cerulion-provenance.json" \
                    "$install_dir/.cerulion-provenance.json"; then
                rollback_failed=1
                not_restored="$not_restored .cerulion-provenance.json"
            fi
        elif [ -d "$install_dir/.cerulion-provenance.json" ] ||
            ! rm -f "$install_dir/.cerulion-provenance.json"; then
            rollback_failed=1
            not_restored="$not_restored .cerulion-provenance.json"
        fi
    fi
    # A harness tree that could not be put back leaves its name to whatever
    # holds it now, so the marker stops recording a tree there and the next
    # install refuses that folder rather than replace it. A directory that
    # took the marker's place before the move received the file inside it;
    # it is taken back out and the warning says the record stands.
    if [ "$status" -ne 0 ] && [ "$harness_not_restored" -eq 1 ] &&
        [ "$harness_backup_restored" -eq 0 ] &&
        [ -f "$install_dir/.cerulion-provenance.json" ] &&
        [ ! -L "$install_dir/.cerulion-provenance.json" ] &&
        grep -Fq '"harness":true' "$install_dir/.cerulion-provenance.json" 2>/dev/null; then
        unrecord_tmp=$(mktemp "$install_dir/.cerulion-provenance.json.XXXXXX" 2>/dev/null || :)
        if [ -z "$unrecord_tmp" ] ||
            ! sed 's/,"harness":true//' "$install_dir/.cerulion-provenance.json" > "$unrecord_tmp" ||
            ! chmod 0644 "$unrecord_tmp" ||
            ! mv -f "$unrecord_tmp" "$install_dir/.cerulion-provenance.json" ||
            [ -L "$install_dir/.cerulion-provenance.json" ] ||
            [ ! -f "$install_dir/.cerulion-provenance.json" ]; then
            if [ -n "$unrecord_tmp" ] && [ -d "$install_dir/.cerulion-provenance.json" ] &&
                [ ! -L "$install_dir/.cerulion-provenance.json" ]; then
                rm -f "$install_dir/.cerulion-provenance.json/${unrecord_tmp##*/}" || :
            fi
            [ -z "$unrecord_tmp" ] || rm -f "$unrecord_tmp" || :
            printf 'warning: the install marker still records a harness tree at %s; move that folder away before the next install\n' \
                "$install_dir/harness" >&2
        fi
    fi
    if [ "$rollback_failed" -ne 0 ]; then
        printf 'error: installation rollback did not complete; retained transaction directory: %s\n' \
            "$transaction_dir" >&2
        for binary in $not_restored; do
            printf 'error: binary was not restored: %s\n' "$binary" >&2
        done
        if [ "$harness_not_restored" -eq 1 ]; then
            printf 'error: the harness tree was not restored: %s\n' "$install_dir/harness" >&2
        fi
        rm -rf "$workdir" || :
        release_lock
        exit 1
    fi
    if ! cleanup_staging "$transaction_dir" "$workdir"; then
        status=1
    fi
    exit "$status"
}
transaction_dir=$(mktemp -d "$install_dir/.cerulion-install.XXXXXX") ||
    die "could not create an installation staging directory"
cleanup_status=0
marker_replaced=0
marker_tmp=""
harness_backed_up=0
harness_activated=0
harness_staged_id=
trap 'cleanup_status=$?; cleanup_install' EXIT
trap 'interrupt_install 129' HUP
trap 'interrupt_install 130' INT
trap 'interrupt_install 143' TERM
mkdir "$transaction_dir/staged" "$transaction_dir/backup"
for binary in $archive_files; do
    run_foreground cp "$archive_dir/$binary" "$transaction_dir/staged/$binary" ||
        die "could not stage $binary"
    chmod +x "$transaction_dir/staged/$binary"
    if [ ! -f "$transaction_dir/staged/$binary" ] ||
        [ ! -x "$transaction_dir/staged/$binary" ]; then
        die "staged binary is not executable: $binary"
    fi
    if [ -L "$install_dir/$binary" ]; then
        run_foreground cp -pP "$install_dir/$binary" "$transaction_dir/backup/$binary" ||
            die "could not back up installation destination: $install_dir/$binary"
    elif [ -d "$install_dir/$binary" ]; then
        die "installation destination is a directory: $install_dir/$binary"
    elif [ -f "$install_dir/$binary" ]; then
        run_foreground cp -pP "$install_dir/$binary" "$transaction_dir/backup/$binary" ||
            die "could not back up installation destination: $install_dir/$binary"
    elif [ -e "$install_dir/$binary" ]; then
        die "installation destination is a non-regular, non-symlink file ($(destination_type "$install_dir/$binary")): $install_dir/$binary"
    fi
done
# The harness tree is staged beside the binaries.
if [ "$archive_harness" -eq 1 ]; then
    run_foreground cp -R "$archive_dir/harness" "$transaction_dir/staged/harness" ||
        die "could not stage harness"
    # No group or other write, whatever the umask and the archive's modes.
    chmod -R go-w "$transaction_dir/staged/harness" ||
        die "could not set the modes of the staged harness"
fi
# An archive without cerulion-remoted or cerulion-rcpd removes the one a later
# release left in the install directory, so the directory holds the programs of
# one release. The removal is backed up and recorded like an activation, so a
# failed install puts the file back.
for optional_binary in cerulion-remoted cerulion-rcpd; do
    case " $archive_files " in
        *" $optional_binary "*) ;;
        *)
            if [ -L "$install_dir/$optional_binary" ] || [ -f "$install_dir/$optional_binary" ]; then
                run_foreground cp -pP "$install_dir/$optional_binary" \
                    "$transaction_dir/backup/$optional_binary" ||
                    die "could not back up installation destination: $install_dir/$optional_binary"
                replaced_binaries="$replaced_binaries $optional_binary"
                lock_claim_is_current ||
                    die "could not remove $optional_binary: installer lock changed"
                rm -f "$install_dir/$optional_binary" ||
                    die "could not remove $install_dir/$optional_binary, which this release does not carry"
            fi
            ;;
    esac
done
# Recorded BEFORE the move: a signal caught in the gap after a completed move
# would otherwise leave that binary new and its siblings behind. Rolling back a
# move that never happened is a no-op.
for binary in $archive_files; do
    replaced_binaries="$replaced_binaries $binary"
    if [ -L "$install_dir/$binary" ]; then
        rm -f "$install_dir/$binary"
    # Keep regular files for mv -f: it atomically replaces the upgrade
    # destination. Check symlinks first because -f follows them.
    elif [ -f "$install_dir/$binary" ]; then
        :
    elif [ -d "$install_dir/$binary" ]; then
        die "installation destination is a directory: $install_dir/$binary"
    elif [ -e "$install_dir/$binary" ]; then
        die "installation destination is a non-regular, non-symlink file ($(destination_type "$install_dir/$binary")): $install_dir/$binary"
    fi
    lock_claim_is_current ||
        die "could not activate $binary: installer lock changed"
    activation_validated_binaries="$activation_validated_binaries $binary"
    staged_digest=$(sha256_digest "$transaction_dir/staged/$binary") ||
        die "could not checksum staged $binary"
    if mv --version 2>/dev/null | grep -qF 'GNU coreutils'; then
        run_foreground mv -T -f "$transaction_dir/staged/$binary" "$install_dir/$binary" || :
    else
        run_foreground mv -f "$transaction_dir/staged/$binary" "$install_dir/$binary" || :
    fi
    if [ "$foreground_status" -ne 0 ]; then
        die "could not activate $binary"
    fi
    if [ ! -f "$install_dir/$binary" ] ||
        [ -d "$install_dir/$binary" ] ||
        [ "$(sha256_digest "$install_dir/$binary" 2>/dev/null || :)" != "$staged_digest" ]; then
        die "could not verify activated $binary"
    fi
done
# The harness tree moves in after every binary: the tree an earlier install
# left goes into the transaction's backup, then the staged tree takes its
# name. Both are renames inside the install directory, each recorded before
# it happens, so the rollback above can undo either.
if [ "$harness_replace" -eq 1 ]; then
    lock_claim_is_current ||
        die "could not replace harness: installer lock changed"
    if [ ! -e "$install_dir/harness" ] && [ ! -L "$install_dir/harness" ]; then
        # Gone since the check: nothing is left to back up or remove.
        harness_replace=0
    elif [ "$(file_identity "$install_dir/harness" 2>/dev/null || :)" != "$harness_replace_id" ]; then
        die "installation destination $install_dir/harness changed during the install; move it away and run the install again"
    else
        harness_backed_up=1
        run_foreground mv "$install_dir/harness" "$transaction_dir/backup/harness" || :
        if [ "$foreground_status" -ne 0 ] || [ -e "$install_dir/harness" ]; then
            die "could not back up installation destination: $install_dir/harness"
        fi
    fi
fi
if [ "$archive_harness" -eq 1 ]; then
    lock_claim_is_current ||
        die "could not activate harness: installer lock changed"
    if [ -e "$install_dir/harness" ] || [ -L "$install_dir/harness" ]; then
        die "could not activate harness: $install_dir/harness appeared during the install"
    fi
    harness_staged_id=$(file_identity "$transaction_dir/staged/harness") ||
        die "could not read the staged harness"
    harness_activated=1
    if mv --version 2>/dev/null | grep -qF 'GNU coreutils'; then
        run_foreground mv -T "$transaction_dir/staged/harness" "$install_dir/harness" || :
    else
        run_foreground mv "$transaction_dir/staged/harness" "$install_dir/harness" || :
    fi
    if [ "$foreground_status" -ne 0 ]; then
        die "could not activate harness"
    fi
    harness_moved_in=$(harness_moved_tree) ||
        die "could not verify activated harness"
    [ "$harness_moved_in" = "$install_dir/harness" ] ||
        die "could not activate harness: $install_dir/harness appeared during the install"
    if [ -e "$transaction_dir/staged/harness" ] ||
        [ -L "$install_dir/harness" ] || [ ! -d "$install_dir/harness" ]; then
        die "could not verify activated harness"
    fi
fi

write_install_marker
printf 'Installed Cerulion %s for %s into %s\n' "$version" "$target" "$install_dir"
if [ "$archive_harness" -eq 1 ]; then
    printf 'The agent harness (harness/) is installed beside the CLI\n'
elif [ "$harness_replace" -eq 1 ]; then
    printf 'Removed the agent harness (harness/), which this release does not carry\n'
fi
for library in $installed_libraries; do
    case "$library" in
        librmw_cerulion.so)
            printf 'The ROS 2 Jazzy rmw (%s) is installed beside the CLI for cerulion ros2 run and launch\n' \
                "$library"
            ;;
        libcerulion_heaphook.so)
            printf 'The Cerulion heap hook (%s) is installed beside the CLI; cerulion ros2 run and launch preload it into ROS 2 nodes\n' \
                "$library"
            ;;
    esac
done
cargo_bin_dir=""
if [ "$rust_setup" -eq 1 ]; then
    cargo_bin_dir="${CARGO_HOME:-$HOME/.cargo}/bin"
fi
# The profile files are touched only here, after every binary is activated and
# verified, so a run that fails earlier never leaves a line pointing at nothing.
# A failed edit is reported and the PATH is printed instead; it never fails the
# install, which has already succeeded by this point.
path_setup_env=
install_dir_absolute=$(CDPATH='' cd -- "$install_dir" && pwd) ||
    install_dir_absolute=$install_dir
if [ "$modify_path" -eq 1 ]; then
    if [ -n "${HOME:-}" ]; then
        link_into_path_dirs "$install_dir_absolute"
        if setup_path_for_shells "$install_dir" "$cargo_bin_dir"; then
            path_setup_env="${CERULION_HOME:-$HOME/.cerulion}/env"
        fi
    else
        printf '%s\n' \
            'NOTE: HOME is unset, so no shell profile was changed.' >&2
    fi
fi
# Both arms reach here: an archive that provisioned Rust, and an older
# binaries-only archive that did not. Either way a missing linker is only
# discovered at the first node build unless it is named now. Advice is never
# the reason an install reports failure, so its status is discarded. It comes
# before the next step so that the step is the last line printed.
report_c_toolchain || :
if ! print_next_step "$install_dir_absolute" "$cargo_bin_dir" "$path_setup_env"; then
    path_prefix=$install_dir
    if [ -n "$cargo_bin_dir" ]; then
        path_prefix="$path_prefix:$cargo_bin_dir"
    fi
    quoted_path_prefix=$(printf '%s' "$path_prefix" | sed "s/'/'\\\\''/g")
    # Expand PATH in the user's shell, not while printing these instructions.
    # shellcheck disable=SC2016
    printf 'Add tools to PATH: export PATH=%s:"$PATH"\n' "'$quoted_path_prefix'"
    printf '%s\n' 'Then sign in once with cerulion login'
fi
