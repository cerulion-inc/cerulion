#!/bin/sh
# Makes Rust 1.95 or newer available for building nodes. Bundled inside the
# checksummed release archive and invoked before binary activation; the Debian
# package and the Homebrew formula run it behind `cerulion-install-rust`.
# An existing rustup default is never changed.
set -eu

# The workspace MSRV: `rust-version` in the root Cargo.toml.
# tools/scripts/test_install_rust.sh fails when the two differ.
rust_floor=1.95
floor_major=${rust_floor%%.*}
floor_minor=${rust_floor#*.}

die() {
    printf 'error: %s\n' "$*" >&2
    exit 1
}

[ "$#" -eq 0 ] || die "usage: install_rust.sh"

cargo_home=${CARGO_HOME:-${HOME:?set HOME or CARGO_HOME to install Rust}/.cargo}
rustup_home=${RUSTUP_HOME:-${HOME:?set HOME or RUSTUP_HOME to install Rust}/.rustup}
# Absolute, so the probes below can run from / and still find them.
case $cargo_home in /*) ;; *) cargo_home=$(pwd)/$cargo_home ;; esac
case $rustup_home in /*) ;; *) rustup_home=$(pwd)/$rustup_home ;; esac
export CARGO_HOME="$cargo_home" RUSTUP_HOME="$rustup_home"

# Succeeds when release $1 is Rust $rust_floor or newer. The release must be
# MAJOR.MINOR.PATCH; a pre-release or build suffix (1.96.0-nightly,
# 1.95.0-beta.2) is ignored, as Cargo ignores it when it checks `rust-version`.
meets_floor() {
    floor_core=${1%%[-+]*}
    case "$floor_core" in
        '' | *[!0-9.]* | .* | *. | *..*) return 1 ;;
    esac
    floor_got_major=${floor_core%%.*}
    floor_rest=${floor_core#*.}
    floor_got_minor=${floor_rest%%.*}
    floor_got_patch=${floor_rest#*.}
    [ "$floor_rest" != "$floor_core" ] && [ "$floor_got_patch" != "$floor_rest" ] || return 1
    case "$floor_got_patch" in *.*) return 1 ;; esac
    [ "$floor_got_major" -gt "$floor_major" ] ||
        { [ "$floor_got_major" -eq "$floor_major" ] && [ "$floor_got_minor" -ge "$floor_minor" ]; }
}

# Runs a Rust command as a probe: from /, so no toolchain file in the current
# directory applies, and with rustup's automatic install of a missing
# toolchain turned off (RUSTUP_AUTO_INSTALL=0).
probe() {
    (cd / && RUSTUP_AUTO_INSTALL=0 "$@")
}

# Prints the one `release:` line of the `rustc -vV` the arguments run; fails
# when the command fails or reports no single release.
rustc_release() {
    rustc_release_output=$(probe "$@" -vV 2>/dev/null) || return 1
    rustc_release_value=$(printf '%s\n' "$rustc_release_output" | sed -n 's/^release: //p')
    [ -n "$rustc_release_value" ] || return 1
    case "$rustc_release_value" in *'
'*) return 1 ;; esac
    printf '%s\n' "$rustc_release_value"
}

# Prints $1 as an absolute path.
absolute() {
    case $1 in
        /*) printf '%s\n' "$1" ;;
        *) printf '%s/%s\n' "$(pwd)" "$1" ;;
    esac
}

# Prints the release when the Rust that will build nodes reports Rust
# $rust_floor or newer and has a cargo that runs. While Cargo's home is not on
# PATH and holds both programs, that is its Rust, since the installer puts the
# directory first on PATH; otherwise it is the one PATH finds.
ready_release() {
    case ":$PATH:" in
        *":$cargo_home/bin:"*) ready_home_first=0 ;;
        *) ready_home_first=1 ;;
    esac
    if [ "$ready_home_first" -eq 1 ] && [ -x "$cargo_home/bin/rustc" ] && [ -x "$cargo_home/bin/cargo" ]; then
        set -- "$cargo_home/bin/rustc" "$cargo_home/bin/cargo"
    elif ready_rustc=$(command -v rustc 2>/dev/null) && ready_cargo=$(command -v cargo 2>/dev/null); then
        set -- "$(absolute "$ready_rustc")" "$(absolute "$ready_cargo")"
    else
        return 1
    fi
    ready_value=$(rustc_release "$1") && meets_floor "$ready_value" &&
        probe "$2" --version >/dev/null 2>&1 || return 1
    printf '%s\n' "$ready_value"
}

# A usable Rust is left exactly as it is: no lock, no install, no file.
if release=$(ready_release); then
    printf 'Rust/Cargo %s is ready.\n' "$release"
    exit 0
fi

# Different Cerulion destinations can share either Rust home. Always lock the
# Rustup home first, then the Cargo home, before inspecting any shared state.
# Separate lock names avoid self-deadlock when both homes name one directory.
setup_file_identity() {
    for setup_stat in "$(command -v stat 2>/dev/null || :)" /usr/bin/stat /bin/stat; do
        [ -x "$setup_stat" ] || continue
        "$setup_stat" -c '%d:%i' "$1" 2>/dev/null && return 0
        "$setup_stat" -f '%d:%i' "$1" 2>/dev/null && return 0
    done
    return 1
}
setup_claim_matches() {
    [ -f "$2" ] && [ ! -L "$2" ] || return 1
    setup_claim_id=$(setup_file_identity "$1") || return 1
    setup_lock_id=$(setup_file_identity "$2") || return 1
    [ "$setup_claim_id" = "$setup_lock_id" ]
}
# Releases the Cargo lock, removing this run's owner file first, so that a
# failure there leaves the lock held. Nothing follows the release that could
# undo what a waiting installer then does with the proxies.
release_cargo_setup_lock() {
    [ -n "$cargo_claim" ] || return 0
    cargo_claim_id=$(setup_file_identity "$cargo_claim") || cargo_claim_id=''
    rm -f "$cargo_claim" || return 1
    cargo_lock_id=$(setup_file_identity "$cargo_lock") || cargo_lock_id=''
    if [ -f "$cargo_lock" ] && [ ! -L "$cargo_lock" ] && [ -n "$cargo_claim_id" ] &&
        [ "$cargo_lock_id" = "$cargo_claim_id" ]; then
        rm -f "$cargo_lock" || return 1
    elif [ "$cargo_lock_held" -eq 1 ] && { [ -e "$cargo_lock" ] || [ -L "$cargo_lock" ]; }; then
        printf 'error: Rust setup lock changed before release: %s\n' "$cargo_lock" >&2
        return 1
    fi
}
release_setup_lock() {
    [ -n "$1" ] || return 0
    if setup_claim_matches "$1" "$2"; then
        rm -f "$2" || return 1
    elif [ "$3" -eq 1 ]; then
        printf 'error: Rust setup lock changed before release: %s\n' "$2" >&2
        return 1
    fi
    rm -f "$1"
}
acquire_setup_lock() {
    setup_attempt=0
    setup_absent_failures=0
    while [ "$setup_attempt" -lt 60 ]; do
        if [ -L "$2" ] || { [ -e "$2" ] && [ ! -f "$2" ]; }; then
            die "Rust setup lock is not a regular file: $2"
        fi
        if setup_ln_error=$(ln "$1" "$2" 2>&1); then
            setup_claim_matches "$1" "$2" && return 0
            # ln can place a link inside a directory raced into the destination.
            if [ -d "$2" ] && setup_claim_matches "$1" "$2/${1##*/}"; then
                rm -f "$2/${1##*/}" || die "could not remove raced Rust setup lock link"
            fi
            die "Rust setup lock changed during acquisition: $2"
        fi
        if [ -e "$2" ]; then
            setup_absent_failures=0
        else
            setup_absent_failures=$((setup_absent_failures + 1))
            [ "$setup_absent_failures" -lt 3 ] ||
                die "could not acquire Rust setup lock $2: $setup_ln_error"
        fi
        setup_attempt=$((setup_attempt + 1))
        sleep 1
    done
    die "timed out waiting for Rust setup lock $2; check its owner PID before removing a stale lock"
}
rustup_claim=''
cargo_claim=''
temp=''
rustup_lock=$rustup_home/.cerulion-rustup-setup.lock
cargo_lock=$cargo_home/.cerulion-cargo-setup.lock
rustup_lock_held=0 cargo_lock_held=0
fresh_rustup=0
# The identity of each proxy link this run created, empty when it created none.
created_rustup_proxy='' created_cargo_proxy='' created_rustc_proxy=''
# Prints what tells the symlink $1 from any other: its own device and inode,
# then its target, left empty where there is no readlink. Fails when $1 is not
# a symlink.
proxy_link_identity() {
    [ -L "$1" ] || return 1
    proxy_link_id=$(setup_file_identity "$1") || return 1
    proxy_link_target=$(readlink "$1" 2>/dev/null) || proxy_link_target=''
    printf '%s %s\n' "$proxy_link_id" "$proxy_link_target"
}
# Hard links the staged symlink $1 to the absent path $2 without following
# it, so both names are the same link. macOS ln needs -P for that; GNU ln
# does it by default and takes -P as well.
link_staged_proxy() {
    ln -P "$1" "$2" 2>/dev/null && return 0
    # Only a ln without -P gets a second try, and only while $2 is free.
    [ ! -e "$2" ] && [ ! -L "$2" ] || return 1
    ln "$1" "$2" 2>/dev/null || return 1
    # macOS ln follows a symlink source, which hard links the program instead.
    if [ ! -L "$2" ]; then
        rm -f "$2"
        return 1
    fi
}
# Moves the entry at $2 back to $1 without replacing anything at $1. mv -n
# does not replace an existing $1, but its exit status on a skip differs
# between mv versions, and it moves $2 into $1 when $1 is a directory. So the
# result is read from the file system: the move succeeded only when $2 is
# gone and $1 is the entry that was at $2. Otherwise $2 still holds the
# entry, or gets it back out of a directory at $1, and the failure is named.
restore_proxy_aside() {
    restore_id=$(setup_file_identity "$2") || restore_id=''
    mv -n "$2" "$1" 2>/dev/null || :
    if [ ! -e "$2" ] && [ ! -L "$2" ] && [ -n "$restore_id" ] &&
        [ "$(setup_file_identity "$1" 2>/dev/null || :)" = "$restore_id" ]; then
        return 0
    fi
    # A directory, or a symlink to one, raced into $1 received the entry.
    if { [ -e "$2" ] || [ -L "$2" ]; } || [ ! -d "$1" ]; then
        :
    else
        restore_inside=$1/${2##*/}
        if [ -n "$restore_id" ] && { [ -e "$restore_inside" ] || [ -L "$restore_inside" ]; } &&
            [ "$(setup_file_identity "$restore_inside" 2>/dev/null || :)" = "$restore_id" ]; then
            mv "$restore_inside" "$2" 2>/dev/null || :
        fi
    fi
    if [ -e "$2" ] || [ -L "$2" ]; then
        printf 'error: could not put %s back at %s; it is kept at %s\n' "$2" "$1" "$2" >&2
    else
        printf 'error: could not put %s back at %s\n' "$2" "$1" >&2
    fi
    return 1
}
# Removes $1 only while it is still the link with identity $2. Anything
# another program put there since stays. The check and the removal are one step:
# whatever is at $1 moves to a private name beside it first, and only that
# name is inspected and removed, so a replacement at $1 is never removed. A
# moved entry that is not this run's link goes back while $1 is still free.
# When it cannot go back, it stays at the private name and removal fails.
remove_created_proxy() {
    [ -n "$2" ] || return 0
    remove_aside=$1.cerulion-removing
    # An entry an earlier attempt could not put back is still waiting there.
    if [ -e "$remove_aside" ] || [ -L "$remove_aside" ]; then
        if [ "$(proxy_link_identity "$remove_aside")" = "$2" ]; then
            rm -f "$remove_aside" || return 1
            { [ -e "$1" ] || [ -L "$1" ]; } || return 0
        fi
        restore_proxy_aside "$1" "$remove_aside" || return 1
    fi
    { [ -e "$1" ] || [ -L "$1" ]; } || return 0
    # mv replaces an entry another program put at the aside path after the
    # check above. A hard link fails when that path is taken, so a file or
    # symlink at $1 gets the aside name only while it is free. Its own name at
    # $1 then moves into a fresh private directory, which catches a
    # replacement put at $1 meanwhile, and that replacement goes back to $1.
    # Directories cannot be hard linked; mv -n moves one, and moves it into a
    # directory at the aside path, which is undone below.
    remove_id=$(setup_file_identity "$1") || remove_id=''
    [ -n "$remove_id" ] || return 1
    remove_hold=''
    if [ -d "$1" ] && [ ! -L "$1" ]; then
        mv -n "$1" "$remove_aside" 2>/dev/null || :
        if { [ ! -e "$1" ] && [ ! -L "$1" ]; } && [ -d "$remove_aside" ] &&
            [ "$(setup_file_identity "$remove_aside" 2>/dev/null || :)" != "$remove_id" ] &&
            [ "$(setup_file_identity "$remove_aside/${1##*/}" 2>/dev/null || :)" = "$remove_id" ]; then
            mv "$remove_aside/${1##*/}" "$1" 2>/dev/null || :
        fi
    elif ln -P "$1" "$remove_aside" 2>/dev/null; then
        if [ "$(setup_file_identity "$remove_aside" 2>/dev/null || :)" = "$remove_id" ]; then
            remove_hold=$(mktemp -d "$remove_aside.XXXXXX") || remove_hold=''
        fi
        if [ -n "$remove_hold" ]; then
            remove_held=$remove_hold/${1##*/}
            mv "$1" "$remove_hold/" 2>/dev/null || :
            if [ "$(setup_file_identity "$remove_held" 2>/dev/null || :)" = "$remove_id" ]; then
                rm -f "$remove_held"
            elif [ -e "$remove_held" ] || [ -L "$remove_held" ]; then
                # $1 was replaced before its name moved; the replacement goes back.
                restore_proxy_aside "$1" "$remove_held" || :
            fi
            if { [ -e "$remove_held" ] || [ -L "$remove_held" ]; } &&
                [ "$(setup_file_identity "$remove_aside" 2>/dev/null || :)" = "$remove_id" ] &&
                [ "$(setup_file_identity "$remove_held" 2>/dev/null || :)" != "$remove_id" ]; then
                printf 'error: could not put %s back at %s; it is kept at %s\n' \
                    "$remove_held" "$1" "$remove_held" >&2
                return 1
            fi
            # rm -d removes the directory only while it is empty, and unlike
            # rmdir it is there on a restricted PATH.
            rm -d "$remove_hold" 2>/dev/null || :
        else
            # No aside name was taken for this entry, or no private directory.
            if [ "$(setup_file_identity "$remove_aside" 2>/dev/null || :)" = "$remove_id" ]; then
                rm -f "$remove_aside" || :
            fi
        fi
    fi
    if [ "$(setup_file_identity "$remove_aside" 2>/dev/null || :)" != "$remove_id" ] ||
        [ "$(setup_file_identity "$1" 2>/dev/null || :)" = "$remove_id" ]; then
        # Not moved aside. A link of this run still at $1 stays recorded, so
        # that cleanup can retry it; anything else at $1 is not this run's.
        if [ "$(proxy_link_identity "$1" 2>/dev/null || :)" = "$2" ]; then
            return 1
        fi
        return 0
    fi
    if [ "$(proxy_link_identity "$remove_aside")" = "$2" ]; then
        # A removal that fails puts the link back, still recorded, so that
        # cleanup can retry it.
        rm -f "$remove_aside" && return 0
        restore_proxy_aside "$1" "$remove_aside" || :
        return 1
    fi
    restore_proxy_aside "$1" "$remove_aside"
}
roll_back_proxies() {
    remove_created_proxy "$cargo_home/bin/rustup" "$created_rustup_proxy" || setup_status=1
    remove_created_proxy "$cargo_home/bin/cargo" "$created_cargo_proxy" || setup_status=1
    remove_created_proxy "$cargo_home/bin/rustc" "$created_rustc_proxy" || setup_status=1
}
cleanup_setup() {
    setup_status=$?
    trap '' HUP INT TERM
    [ -z "$temp" ] || rm -rf "$temp" || setup_status=1
    # Under the locks, so that a waiting run never sees links about to go.
    [ "$setup_status" -eq 0 ] || roll_back_proxies
    release_setup_lock "$rustup_claim" "$rustup_lock" "$rustup_lock_held" || setup_status=1
    # Again, for a Rustup lock release that failed after a setup that
    # succeeded. The Cargo lock, which guards the proxies, is still held.
    [ "$setup_status" -eq 0 ] || roll_back_proxies
    if ! release_cargo_setup_lock; then
        setup_status=1
        # Its owner file goes first, so a failure here leaves the lock in
        # place and the rollback is still protected.
        if [ -e "$cargo_lock" ] || [ -L "$cargo_lock" ]; then
            roll_back_proxies
        fi
    fi
    exit "$setup_status"
}
exit_on_signals() {
    trap 'exit 129' HUP
    trap 'exit 130' INT
    trap 'exit 143' TERM
}
trap cleanup_setup EXIT
exit_on_signals
mkdir -p "$rustup_home" "$cargo_home"
rustup_claim=$(mktemp "$rustup_home/.cerulion-setup-owner.XXXXXX") ||
    die "could not prepare Rustup setup lock"
printf '%s\n' "$$" > "$rustup_claim"
acquire_setup_lock "$rustup_claim" "$rustup_lock"
rustup_lock_held=1
cargo_claim=$(mktemp "$cargo_home/.cerulion-setup-owner.XXXXXX") ||
    die "could not prepare Cargo setup lock"
printf '%s\n' "$$" > "$cargo_claim"
acquire_setup_lock "$cargo_claim" "$cargo_lock"
cargo_lock_held=1

if [ -x "$cargo_home/bin/rustup" ]; then
    rustup=$cargo_home/bin/rustup
elif command -v rustup >/dev/null 2>&1; then
    rustup=$(command -v rustup)
else
    if [ -e "$rustup_home/settings.toml" ] || [ -L "$rustup_home/settings.toml" ]; then
        die "Rustup settings exist in $rustup_home but its executable is unavailable; restore rustup on PATH before retrying so your default compiler and profile remain unchanged"
    fi
    if command -v cargo >/dev/null 2>&1 || command -v rustc >/dev/null 2>&1 ||
        [ -e "$cargo_home/bin/cargo" ] || [ -L "$cargo_home/bin/cargo" ] ||
        [ -e "$cargo_home/bin/rustc" ] || [ -L "$cargo_home/bin/rustc" ] ||
        [ -e "$cargo_home/bin/rustup" ] || [ -L "$cargo_home/bin/rustup" ]; then
        die "Rust/Cargo is installed without rustup but is not a working Rust $rust_floor or newer with Cargo; upgrade or repair it with the tool that installed it, or install rustup explicitly to add current stable Rust without replacing your existing installation"
    fi
    temp=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-rust.XXXXXX") ||
        die "could not create Rust bootstrap directory"
    printf '%s\n' 'Installing current stable Rust/Cargo with rustup'
    # Plain --retry, which every curl accepts (--retry-all-errors needs 7.71).
    # --connect-timeout and --max-time bound one attempt, so a stalled
    # connection times out and is retried.
    curl --proto '=https' --tlsv1.2 -fsSL --retry 5 --retry-delay 5 \
        --connect-timeout 30 --max-time 120 https://sh.rustup.rs -o "$temp/rustup-init.sh" ||
        die "could not download the official rustup installer"
    # The bootstrap installs rustup alone; stable comes from the
    # `rustup toolchain install` below, which draws its download progress on
    # the terminal. The bootstrap's stdout carries its post-install note and,
    # in rustup 1.29, the cc crate's build-script lines from its linker
    # check: it goes to a file that is printed in full only when the
    # bootstrap fails. Its stderr, with its info, warnings and errors, stays
    # on the terminal.
    if ! sh "$temp/rustup-init.sh" -y --profile minimal --default-toolchain none --no-modify-path \
        > "$temp/rustup-init.out"; then
        cat "$temp/rustup-init.out" >&2 || :
        die "Rust/Cargo installation failed; Cerulion binaries have not been replaced"
    fi
    fresh_rustup=1
    rustup=$cargo_home/bin/rustup
    [ -x "$rustup" ] || die "rustup did not install into $cargo_home/bin"
fi
rustup_dir=$(CDPATH='' cd -- "$(dirname -- "$rustup")" && pwd) ||
    die "could not locate the selected rustup executable"
rustup="$rustup_dir/${rustup##*/}"

# An installed stable at or above the floor is reused; `rustup run` never
# installs a missing toolchain.
if stable=$(rustc_release "$rustup" run stable rustc) && meets_floor "$stable"; then
    :
else
    # A rustup installed just above has no toolchain to add stable beside.
    [ "$fresh_rustup" -eq 1 ] ||
        printf '%s\n' 'Adding current stable Rust/Cargo alongside existing toolchains'
    "$rustup" toolchain install stable --profile minimal --no-self-update ||
        die "could not install stable Rust/Cargo; Cerulion binaries have not been replaced"
    stable=$(rustc_release "$rustup" run stable rustc) ||
        die "rustup installed stable Rust, but its rustc reports no release; Cerulion binaries have not been replaced"
    meets_floor "$stable" ||
        die "stable Rust from rustup is $stable, older than Rust $rust_floor; Cerulion binaries have not been replaced"
fi
stable_cargo=$("$rustup" run stable cargo --version 2>/dev/null) ||
    die "stable Rust has no usable Cargo; Cerulion binaries have not been replaced"

# Resolves symlinks on $1 (an absolute path) to its canonical path, bounded to
# 40 hops so a symlink loop cannot hang.
resolve_symlink() {
    resolve_path=$1
    resolve_hops=0
    while [ -L "$resolve_path" ]; do
        [ "$resolve_hops" -lt 40 ] || return 1
        resolve_target=$(readlink "$resolve_path" 2>/dev/null) || return 1
        case "$resolve_target" in
            /*) resolve_path=$resolve_target ;;
            *)
                resolve_parent=$(CDPATH='' cd -P -- "$(dirname -- "$resolve_path")" 2>/dev/null && pwd -P) || return 1
                resolve_path="$resolve_parent/$resolve_target"
                ;;
        esac
        resolve_dir=$(CDPATH='' cd -P -- "$(dirname -- "$resolve_path")" 2>/dev/null && pwd -P) || return 1
        resolve_path="$resolve_dir/${resolve_path##*/}"
        resolve_hops=$((resolve_hops + 1))
    done
    printf '%s\n' "$resolve_path"
}

# When a resolved binary lives under a Homebrew Cellar directory
# (<prefix>/Cellar/<formula>/<version>/bin), return <prefix>/opt/<formula>/bin
# if it exists so proxy symlinks survive brew upgrade.
homebrew_opt_bin() {
    case "$1" in
        */Cellar/*/*/bin)
            hb_prefix=${1%/Cellar/*/*/bin}
            hb_after_cellar=${1#"$hb_prefix/Cellar/"}
            hb_formula=${hb_after_cellar%%/*}
            hb_opt_bin="$hb_prefix/opt/$hb_formula/bin"
            if [ -d "$hb_opt_bin" ]; then
                printf '%s\n' "$hb_opt_bin"
                return 0
            fi
            ;;
    esac
    return 1
}

proxy_rustc_ok() {
    proxy_compiler=$(RUSTUP_TOOLCHAIN=stable "$1" -vV 2>/dev/null) || return 1
    proxy_release=$(printf '%s\n' "$proxy_compiler" | sed -n 's/^release: //p')
    [ "$proxy_release" = "$stable" ]
}

proxy_cargo_ok() {
    proxy_cargo=$(RUSTUP_TOOLCHAIN=stable "$1" --version 2>/dev/null) || return 1
    [ "$proxy_cargo" = "$stable_cargo" ]
}

# Records $2 as the identity of the $1 proxy link this run created.
record_created_proxy() {
    case $1 in
        rustup) created_rustup_proxy=$2 ;;
        rustc) created_rustc_proxy=$2 ;;
        cargo) created_cargo_proxy=$2 ;;
    esac
}

# Links the absent path $2 to the program $1 and prints the new link's
# identity. Fails, leaving $2 as it is, when something else has filled it.
# The link is made and recorded under a private name first, then hard linked
# to $2, which fails when $2 is taken. Its identity is therefore known before
# any other program can reach it, and a replacement at $2 never matches it.
place_proxy_link() {
    # A fresh private name, so an entry another program keeps under a staging
    # name is never removed.
    place_stage=$(mktemp "$cargo_home/bin/.cerulion-proxy-link.XXXXXX") || return 1
    rm -f "$place_stage" || return 1
    ln -s "$1" "$place_stage" || return 1
    place_identity=$(proxy_link_identity "$place_stage") || place_identity=''
    place_status=0
    link_staged_proxy "$place_stage" "$2" || place_status=1
    # A directory at $2 is not the new link: it was raced into the path, and
    # ln placed the link inside it.
    if [ -d "$2" ]; then
        remove_created_proxy "$2/${place_stage##*/}" "$place_identity"
        place_status=1
    fi
    # Only the staged link itself goes, not an entry put at its name since.
    if [ -n "$place_identity" ] &&
        [ "$(proxy_link_identity "$place_stage" 2>/dev/null || :)" = "$place_identity" ]; then
        rm -f "$place_stage"
    fi
    [ "$place_status" -eq 0 ] && [ -n "$place_identity" ] || return 1
    printf '%s\n' "$place_identity"
}

# Links the absent $cargo_home/bin/$1 to $2 and records the link as this
# run's. A signal waits until the link is recorded, so cleanup can remove it.
create_proxy_link() {
    link_path=$cargo_home/bin/$1
    link_signal=0
    trap 'link_signal=129' HUP
    trap 'link_signal=130' INT
    trap 'link_signal=143' TERM
    link_identity=$(trap '' HUP INT TERM; place_proxy_link "$2" "$link_path") || link_identity=''
    record_created_proxy "$1" "$link_identity"
    exit_on_signals
    [ "$link_signal" -eq 0 ] || exit "$link_signal"
    [ -n "$link_identity" ] || die "could not create Rust proxy: $link_path"
}

# Links an absent $cargo_home/bin/$1 proxy to the first candidate that selects
# the installed stable toolchain: $rustup itself (multicall binary), then a
# sibling in Homebrew's version-stable opt/<formula>/bin, then a sibling beside
# the resolved rustup target, then a sibling beside $rustup as invoked.
create_tool_proxy() {
    proxy_name=$1
    proxy_path=$cargo_home/bin/$proxy_name
    proxy_check=$2
    for proxy_target in "$rustup" \
        ${rustup_opt_bin:+"$rustup_opt_bin/$proxy_name"} \
        ${resolved_rustup_dir:+"$resolved_rustup_dir/$proxy_name"} \
        "$rustup_dir/$proxy_name"; do
        [ -n "$proxy_target" ] || continue
        if [ ! -x "$proxy_target" ] || [ -d "$proxy_target" ]; then continue; fi
        create_proxy_link "$proxy_name" "$proxy_target"
        if "$proxy_check" "$proxy_path"; then
            return 0
        fi
        # A link that cannot be removed stays recorded, for cleanup to retry.
        # Trying another candidate would fail on the occupied path and forget it.
        remove_created_proxy "$proxy_path" "$link_identity" || return 1
        record_created_proxy "$proxy_name" ''
    done
    return 1
}

# A PATH-installed rustup need not have proxies in a custom Cargo home. Add
# only absent paths; never replace an existing executable or dangling symlink.
# Wrapper scripts (such as Homebrew's /opt/homebrew/bin/rustup) ignore $0, so
# rustc and cargo fall back to sibling wrappers when $rustup is not multicall.
resolved_rustup_dir=''
rustup_opt_bin=''
if resolved_rustup=$(resolve_symlink "$rustup"); then
    resolved_rustup_dir=$(dirname -- "$resolved_rustup")
    rustup_opt_bin=$(homebrew_opt_bin "$resolved_rustup_dir") || rustup_opt_bin=''
fi
mkdir -p "$cargo_home/bin"
if [ ! -e "$cargo_home/bin/rustup" ] && [ ! -L "$cargo_home/bin/rustup" ]; then
    create_proxy_link rustup "$rustup"
fi
if [ ! -e "$cargo_home/bin/rustc" ] && [ ! -L "$cargo_home/bin/rustc" ]; then
    create_tool_proxy rustc proxy_rustc_ok ||
        die "Cargo home's rustc proxy does not select stable Rust; existing files were preserved"
else
    proxy_compiler=$(RUSTUP_TOOLCHAIN=stable "$cargo_home/bin/rustc" -vV) ||
        die "Cargo home's rustc proxy is unusable; existing files were preserved"
    proxy_release=$(printf '%s\n' "$proxy_compiler" | sed -n 's/^release: //p')
    [ "$proxy_release" = "$stable" ] ||
        die "Cargo home's rustc proxy does not select stable Rust; existing files were preserved"
fi
if [ ! -e "$cargo_home/bin/cargo" ] && [ ! -L "$cargo_home/bin/cargo" ]; then
    create_tool_proxy cargo proxy_cargo_ok ||
        die "Cargo home's cargo proxy does not match stable Rust's Cargo; existing files were preserved"
else
    proxy_cargo=$(RUSTUP_TOOLCHAIN=stable "$cargo_home/bin/cargo" --version) ||
        die "Cargo home's cargo proxy is unusable; existing files were preserved"
    [ "$proxy_cargo" = "$stable_cargo" ] ||
        die "Cargo home's cargo proxy does not match stable Rust's Cargo; existing files were preserved"
fi

# Only a missing default becomes stable; an existing one stays as it is. This
# comes after every refusal above, so a refused run leaves the default alone.
default_toolchain=
if default_output=$("$rustup" default 2>/dev/null); then
    default_toolchain=$(printf '%s\n' "$default_output" | awk 'NR == 1 { print $1 }')
fi
if [ -z "$default_toolchain" ]; then
    "$rustup" default stable >/dev/null ||
        die "could not make stable Rust the default toolchain"
    default_toolchain=stable
fi

if default_release=$(rustc_release "$rustup" run "$default_toolchain" rustc) &&
    meets_floor "$default_release"; then
    printf 'Rust/Cargo %s is ready.\n' "$default_release"
else
    # shellcheck disable=SC2016  # the backticks are literal text for the reader
    printf 'Rust %s or newer is now installed as `stable`, and your default toolchain was kept. Select stable with `rustup default stable`, or for one build with `RUSTUP_TOOLCHAIN=stable cerulion node build <node>`.\n' \
        "$rust_floor"
fi
printf 'Cargo executables: %s/bin\n' "$cargo_home"
