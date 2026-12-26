#!/bin/sh
set -eu
original_path=$PATH
script_dir=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-rust-test.XXXXXX")
trap 'rm -rf "$work"' EXIT
# The installs below that succeed write the PATH setup under HOME and link
# into ~/.local/bin; give them a scratch home so a run on a workstation leaves
# the real one alone, and a system link directory that does not exist.
HOME=$work/home
CERULION_SYSTEM_BIN_DIR=$work/no-system-bin
export HOME CERULION_SYSTEM_BIN_DIR
mkdir -p "$HOME"

# The helper's floor is the workspace MSRV, `rust-version` in the root
# Cargo.toml. Each side must name it exactly once.
script_floor=$(sed -n 's/^rust_floor=\([0-9][0-9.]*\)$/\1/p' "$script_dir/install_rust.sh")
workspace_floor=$(sed -n 's/^rust-version = "\([0-9][0-9.]*\)"$/\1/p' "$script_dir/../../Cargo.toml")
if [ -z "$script_floor" ] || [ "$script_floor" != "$workspace_floor" ]; then
    printf 'error: install_rust.sh floor (%s) differs from the workspace rust-version (%s)\n' \
        "$script_floor" "$workspace_floor" >&2
    exit 1
fi

tools=$work/tools
mkdir -p "$tools"
for utility in awk grep sed mktemp rm chmod cp cat cmp dirname mkdir mv ln readlink sleep; do
    ln -s "$(command -v "$utility")" "$tools/$utility"
done
# A hand-written rustup. Toolchains are files under RUSTUP_HOME holding the
# release they report; the default lives in settings.toml, as rustup keeps it.
# Invoked as rustc or cargo it is a proxy: RUSTUP_TOOLCHAIN, else the default.
cat > "$work/rustup-fixture" <<'EOF'
#!/bin/sh
set -eu
settings=$RUSTUP_HOME/settings.toml
toolchains=$RUSTUP_HOME/fixture-toolchains
unexpected() {
    printf 'unexpected rustup command: %s\n' "$*" >&2
    exit 1
}
default_toolchain() {
    [ -f "$settings" ] || return 1
    fixture_default=$(sed -n 's/^default_toolchain = "\(.*\)"$/\1/p' "$settings")
    [ -n "$fixture_default" ] || return 1
    printf '%s\n' "$fixture_default"
}
case "${0##*/}" in
    rustc | cargo)
        proxy=${0##*/}
        if [ "$proxy" = rustc ]; then
            [ "$*" = -vV ] || unexpected "$@"
        else
            [ "$*" = --version ] || unexpected "$@"
        fi
        toolchain=${RUSTUP_TOOLCHAIN:-}
        if [ -z "$toolchain" ]; then
            toolchain=$(default_toolchain) || {
                printf '%s\n' 'error: rustup could not choose a version to run, and no default is configured' >&2
                exit 1
            }
        fi
        if [ "$proxy" = rustc ] && [ -n "${FIXTURE_PROXY_RELEASE:-}" ]; then
            printf 'release: %s\n' "$FIXTURE_PROXY_RELEASE"
            exit 0
        fi
        set -- run "$toolchain" "$proxy" "$@"
        ;;
esac
# A probe runs with automatic toolchain installs off, from /; it says so.
printf '%s%s\n' "$*" "${RUSTUP_AUTO_INSTALL:+ [auto-install=$RUSTUP_AUTO_INSTALL cwd=$(pwd)]}" >> "$CARGO_HOME/calls"
case "$1" in
    run)
        [ "$#" -eq 4 ] || unexpected "$@"
        [ -f "$toolchains/$2" ] || exit 1
        release=$(cat "$toolchains/$2")
        case "$3 $4" in
            'rustc -vV') printf 'rustc %s (fixture)\nbinary: rustc\nrelease: %s\n' "$release" "$release" ;;
            'cargo --version') printf 'cargo %s (fixture)\n' "$release" ;;
            *) unexpected "$@" ;;
        esac
        ;;
    toolchain)
        # rustup 1.29 makes the first toolchain it installs the default; this
        # one never sets a default, so a fresh install here runs the helper's
        # own `default stable` step, which covers a rustup that does not.
        [ "$*" = 'toolchain install stable --profile minimal --no-self-update' ] || unexpected "$@"
        [ "${FIXTURE_FAIL_INSTALL:-0}" = 0 ] || exit 1
        # A fresh install has paused in the bootstrap already.
        [ -z "${FIXTURE_BARRIER:-}" ] || [ -e "$FIXTURE_CASE/entered.$FIXTURE_ROLE" ] ||
            sh "$FIXTURE_BARRIER"
        mkdir -p "$toolchains"
        printf '%s\n' "${FIXTURE_STABLE_RELEASE:-1.98.0}" > "$toolchains/stable"
        printf '  stable-fixture installed - rustc %s (fixture)\n' "${FIXTURE_STABLE_RELEASE:-1.98.0}"
        ;;
    default)
        if [ "$#" -eq 1 ]; then
            fixture_default=$(default_toolchain) || {
                printf '%s\n' 'error: no default toolchain is configured' >&2
                exit 1
            }
            printf '%s (default)\n' "$fixture_default"
        else
            [ "$*" = 'default stable' ] || unexpected "$@"
            [ -f "$toolchains/stable" ] || exit 1
            # Runs the hook, then fails as a rustup that cannot save does.
            if [ -n "${FIXTURE_DEFAULT_HOOK:-}" ]; then sh "$FIXTURE_DEFAULT_HOOK"; exit 1; fi
            fixture_settings=$( { grep -v '^default_toolchain = ' "$settings" 2>/dev/null || :; } )
            {
                [ -z "$fixture_settings" ] || printf '%s\n' "$fixture_settings"
                printf '%s\n' 'default_toolchain = "stable"'
            } > "$settings"
        fi
        ;;
    *) unexpected "$@" ;;
esac
EOF
# The fixture checks the exact HTTPS source and bootstrap arguments, then
# installs the hand-written rustup alone into the requested Cargo home, as the
# official installer does with `--default-toolchain none`. Like rustup 1.29 it
# prints its info lines on stderr, and its post-install note and the cc
# crate's build-script lines from its linker check on stdout. A failing one
# prints the same, then its error, and exits 7, a status of its own, so the
# helper's exit 1 is the helper's choice.
cat > "$tools/curl" <<'EOF'
#!/bin/sh
set -eu
if [ "$#" != 15 ] || [ "$1" != --proto ] || [ "$2" != '=https' ] ||
    [ "$3" != --tlsv1.2 ] || [ "$4" != -fsSL ] ||
    [ "$5" != --retry ] || [ "$6" != 5 ] || [ "$7" != --retry-delay ] || [ "$8" != 5 ] ||
    [ "$9" != --connect-timeout ] || [ "${10}" != 30 ] ||
    [ "${11}" != --max-time ] || [ "${12}" != 120 ] ||
    [ "${13}" != https://sh.rustup.rs ] || [ "${14}" != -o ]; then
    printf '%s\n' 'unexpected curl arguments' >&2
    exit 1
fi
[ "${FIXTURE_FAIL_DOWNLOAD:-0}" = 0 ] || exit 1
cat > "${15}" <<'INIT'
#!/bin/sh
set -eu
[ "$*" = '-y --profile minimal --default-toolchain none --no-modify-path' ]
cat "$FIXTURE_BOOTSTRAP_STDERR" >&2
if [ "${FIXTURE_FAIL_BOOTSTRAP:-0}" != 0 ]; then
    cat "$FIXTURE_BOOTSTRAP_STDOUT"
    printf '%s\n' 'error: fixture bootstrap failed' >&2
    exit 7
fi
[ -z "${FIXTURE_BARRIER:-}" ] || sh "$FIXTURE_BARRIER"
mkdir -p "$CARGO_HOME/bin"
cp "$FIXTURE_RUSTUP" "$CARGO_HOME/bin/rustup"
chmod +x "$CARGO_HOME/bin/rustup"
printf '%s\n' 'profile = "minimal"' > "$RUSTUP_HOME/settings.toml"
cat "$FIXTURE_BOOTSTRAP_STDOUT"
INIT
EOF
# What rustup-init 1.29.3 printed on Ubuntu 24.04 with a C compiler installed.
cat > "$work/bootstrap-stderr" <<'EOF'
info: profile set to minimal
info: default host tuple is aarch64-unknown-linux-gnu
info: skipping toolchain installation
EOF
cat > "$work/bootstrap-stdout" <<'EOF'

Rust is installed now. Great!

To get started you need Cargo's bin directory ($HOME/.cargo/bin) in your PATH
environment variable. This has not been done automatically.

To configure your current shell, you need to source
the corresponding env file under $HOME/.cargo.

Consider running the right command for your shell (note the leading DOT):
. "$HOME/.cargo/env" # For sh/ash/dash/pdksh/bash
cargo:rerun-if-env-changed=CC_aarch64-unknown-linux-gnu
CC_aarch64-unknown-linux-gnu = None
cargo:rerun-if-env-changed=CC_aarch64_unknown_linux_gnu
CC_aarch64_unknown_linux_gnu = None
cargo:rerun-if-env-changed=HOST_CC
HOST_CC = None
cargo:rerun-if-env-changed=CC
CC = None
cargo:rerun-if-env-changed=CC_ENABLE_DEBUG_OUTPUT
cargo:rerun-if-env-changed=CPATH
cargo:rerun-if-env-changed=C_INCLUDE_PATH
cargo:rerun-if-env-changed=CPLUS_INCLUDE_PATH
cargo:rerun-if-env-changed=OBJC_INCLUDE_PATH
cargo:rerun-if-env-changed=OBJCPLUS_INCLUDE_PATH
cargo:rerun-if-env-changed=COMPILER_PATH
cargo:rerun-if-env-changed=SOURCE_DATE_EPOCH
cargo:rerun-if-env-changed=GCC_EXEC_PREFIX
cargo:rerun-if-env-changed=CRATE_CC_NO_DEFAULTS
CRATE_CC_NO_DEFAULTS = None
cargo:rerun-if-env-changed=CFLAGS
CFLAGS = None
cargo:rerun-if-env-changed=HOST_CFLAGS
HOST_CFLAGS = None
cargo:rerun-if-env-changed=CFLAGS_aarch64_unknown_linux_gnu
CFLAGS_aarch64_unknown_linux_gnu = None
cargo:rerun-if-env-changed=CFLAGS_aarch64-unknown-linux-gnu
CFLAGS_aarch64-unknown-linux-gnu = None
EOF
# The lines of the bootstrap's stdout that must never reach a stream of a
# successful install: every line but the blank ones.
grep -v '^$' "$work/bootstrap-stdout" > "$work/bootstrap-lines"
chmod +x "$tools/curl" "$work/rustup-fixture"
# Bootstrap invokes sh explicitly; other tools cannot leak Rust from host PATH.
ln -s /bin/sh "$tools/sh"
export PATH="$tools" FIXTURE_RUSTUP="$work/rustup-fixture"
export FIXTURE_BOOTSTRAP_STDOUT="$work/bootstrap-stdout" FIXTURE_BOOTSTRAP_STDERR="$work/bootstrap-stderr"
export CARGO_HOME="$work/cargo 'home" RUSTUP_HOME="$work/rustup home"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME"

# Every individual argument is part of the oracle, including clauses that a
# short-circuit list under set -e would otherwise silently ignore.
for wrong_argument in 1 2 3 4 5 6 7 8 9 10 11 12 13 14; do
    set -- --proto '=https' --tlsv1.2 -fsSL --retry 5 --retry-delay 5 \
        --connect-timeout 30 --max-time 120 https://sh.rustup.rs -o "$work/bad-init"
    # Rebuild the list with argument number $wrong_argument replaced: each pass
    # appends one argument and shifts the original off the front.
    position=0
    for argument do
        position=$((position + 1))
        if [ "$position" = "$wrong_argument" ]; then
            set -- "$@" wrong
        else
            set -- "$@" "$argument"
        fi
        shift
    done
    if "$tools/curl" "$@" > "$work/wrong-curl.log" 2>&1; then
        printf 'error: curl oracle accepted incorrect argument %s\n' "$wrong_argument" >&2
        exit 1
    fi
    grep -Fq 'unexpected curl arguments' "$work/wrong-curl.log"
    [ ! -e "$work/bad-init" ]
done

# The helper takes no argument; the compiler metadata a 1.x helper read is
# refused rather than silently ignored.
printf '%s\n' 'release: 1.93.0' > "$work/old-metadata"
if sh "$script_dir/install_rust.sh" "$work/old-metadata" > "$work/usage.log" 2>&1; then
    printf '%s\n' 'error: an argument was accepted' >&2; exit 1
fi
grep -Fxq 'error: usage: install_rust.sh' "$work/usage.log"

# A Rust on PATH at or above the floor is ready as it is: the helper prints
# its release and creates nothing, not even the Rust homes or a lock. The
# releases are the floor itself, later ones (numerically, not as text), and
# pre-release or build suffixes, which Cargo also ignores.
ready_bin=$work/ready-bin
mkdir -p "$ready_bin"
printf '%s\n' '#!/bin/sh' 'printf "%s\n" "cargo (unmanaged)"' > "$ready_bin/cargo"
chmod +x "$ready_bin/cargo"
for release in 1.95.0 1.98.1 1.100.0 2.0.0 1.96.0-nightly 1.95.0-beta.2 1.95.0+distro; do
    printf '#!/bin/sh\nprintf "rustc %s\\nbinary: rustc\\nrelease: %s\\n" "%s" "%s"\n' \
        '%s' '%s' "$release" "$release" > "$ready_bin/rustc"
    chmod +x "$ready_bin/rustc"
    absent=$work/absent-homes
    PATH="$ready_bin:$tools" CARGO_HOME="$absent/cargo" RUSTUP_HOME="$absent/rustup" \
        sh "$script_dir/install_rust.sh" > "$work/ready.log" 2>&1 ||
        { cat "$work/ready.log" >&2; printf 'error: ready Rust %s was refused\n' "$release" >&2; exit 1; }
    grep -Fxq "Rust/Cargo $release is ready." "$work/ready.log"
    [ ! -e "$absent" ] || { printf 'error: ready Rust %s touched the Rust homes\n' "$release" >&2; exit 1; }
done
# Below the floor, or a release that cannot be read, is not ready. With no
# rustup to add stable beside it, the helper refuses and leaves it alone.
for release in 1.94.0 1.9.0 0.99.0 1.94.9-nightly 1.95 1.95.0.1 x.y.z none; do
    if [ "$release" = none ]; then
        printf '%s\n' '#!/bin/sh' 'printf "%s\n" "rustc 1.98.0" "binary: rustc"' > "$ready_bin/rustc"
    else
        printf '#!/bin/sh\nprintf "release: %s\\n" "%s"\n' '%s' "$release" > "$ready_bin/rustc"
    fi
    chmod +x "$ready_bin/rustc"
    old_homes=$work/old-homes
    if PATH="$ready_bin:$tools" CARGO_HOME="$old_homes/cargo" RUSTUP_HOME="$old_homes/rustup" \
        sh "$script_dir/install_rust.sh" > "$work/old.log" 2>&1; then
        printf 'error: Rust release %s was accepted\n' "$release" >&2; exit 1
    fi
    grep -Fq 'installed without rustup but is not a working Rust 1.95 or newer with Cargo' "$work/old.log"
    if grep -Fq 'is ready' "$work/old.log"; then
        printf 'error: Rust release %s was reported ready\n' "$release" >&2; exit 1
    fi
    [ ! -e "$old_homes/cargo/bin/rustup" ]
    rm -rf "$old_homes"
done
# A rustc with no cargo beside it is not ready either.
printf '#!/bin/sh\nprintf "release: 1.98.0\\n"\n' > "$ready_bin/rustc"
chmod +x "$ready_bin/rustc"
rm "$ready_bin/cargo"
if PATH="$ready_bin:$tools" CARGO_HOME="$work/no-cargo/cargo" RUSTUP_HOME="$work/no-cargo/rustup" \
    sh "$script_dir/install_rust.sh" > "$work/no-cargo.log" 2>&1; then
    printf '%s\n' 'error: rustc without cargo was accepted' >&2; exit 1
fi
grep -Fq 'installed without rustup' "$work/no-cargo.log"

# Orphaned Rustup state is not a fresh installation. Refuse before the official
# bootstrap can change a saved default or profile in an existing custom home.
printf '%s\n' 'default_toolchain = "stable"' 'profile = "complete"' > "$RUSTUP_HOME/settings.toml"
cp "$RUSTUP_HOME/settings.toml" "$work/settings-before"
if sh "$script_dir/install_rust.sh" > "$work/orphaned.log" 2>&1; then
    printf '%s\n' 'error: orphaned Rustup configuration was overwritten' >&2; exit 1
fi
grep -Fq 'default compiler and profile remain unchanged' "$work/orphaned.log"
[ "$(cat "$RUSTUP_HOME/settings.toml")" = "$(cat "$work/settings-before")" ]
[ ! -e "$CARGO_HOME/bin/rustup" ]
rm "$RUSTUP_HOME/settings.toml"

# No Rust and no rustup: the official installer installs rustup alone, then
# rustup adds stable once and makes it the default. The bootstrap's stdout
# reaches neither stream; its stderr and the toolchain step's stdout do.
(
    unset HOME
    sh "$script_dir/install_rust.sh"
) > "$work/fresh.log" 2> "$work/fresh.err" ||
    { cat "$work/fresh.log" "$work/fresh.err" >&2; printf '%s\n' 'error: a fresh install failed' >&2; exit 1; }
[ -x "$CARGO_HOME/bin/rustup" ]
printf '%s\n' 'Installing current stable Rust/Cargo with rustup' \
    '  stable-fixture installed - rustc 1.98.0 (fixture)' 'Rust/Cargo 1.98.0 is ready.' \
    "Cargo executables: $CARGO_HOME/bin" > "$work/fresh.expected"
cmp "$work/fresh.expected" "$work/fresh.log" ||
    { printf '%s\n' 'error: fresh install stdout differs from the oracle' >&2; cat "$work/fresh.log" >&2; exit 1; }
printf '%s\n' 'info: profile set to minimal' 'info: default host tuple is aarch64-unknown-linux-gnu' \
    'info: skipping toolchain installation' > "$work/fresh-err.expected"
cmp "$work/fresh-err.expected" "$work/fresh.err" ||
    { printf '%s\n' 'error: fresh install stderr differs from the oracle' >&2; cat "$work/fresh.err" >&2; exit 1; }
for proxy in rustup cargo rustc; do
    [ -L "$CARGO_HOME/bin/$proxy" ] || [ "$proxy" = rustup ]
done
[ "$(grep -c '^toolchain install' "$CARGO_HOME/calls")" -eq 1 ] ||
    { printf '%s\n' 'error: a fresh install did not add stable exactly once' >&2; exit 1; }
grep -Fxq 'toolchain install stable --profile minimal --no-self-update' "$CARGO_HOME/calls"
grep -Fxq 'default stable' "$CARGO_HOME/calls"
[ "$(cat "$RUSTUP_HOME/settings.toml")" = "$(printf '%s\n' 'profile = "minimal"' 'default_toolchain = "stable"')" ]

# Ready in Cargo's home: a rerun prints the release and changes nothing.
cp "$RUSTUP_HOME/settings.toml" "$work/settings-before"
: > "$CARGO_HOME/calls"
sh "$script_dir/install_rust.sh" > "$work/repeat.log"
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/repeat.log"
[ "$(cat "$CARGO_HOME/calls")" = "$(printf '%s\n' \
    'run stable rustc -vV [auto-install=0 cwd=/]' 'run stable cargo --version [auto-install=0 cwd=/]')" ]
# A relative Cargo home reads the same from /.
: > "$CARGO_HOME/calls"
(cd "$work" && CARGO_HOME="cargo 'home" sh "$script_dir/install_rust.sh") > "$work/relative.log"
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/relative.log"
if grep -Fq 'toolchain install' "$CARGO_HOME/calls"; then
    printf '%s\n' 'error: a relative Cargo home was not read' >&2; exit 1
fi
cmp "$work/settings-before" "$RUSTUP_HOME/settings.toml"
for leftover in "$CARGO_HOME"/.cerulion-* "$RUSTUP_HOME"/.cerulion-*; do
    [ ! -e "$leftover" ] || { printf 'error: a ready rerun left %s\n' "$leftover" >&2; exit 1; }
done

# Cargo's home decides when it holds both programs, since the installer puts
# it first on PATH: a ready Rust on PATH does not hide an older default there.
printf '#!/bin/sh\nprintf "release: 1.98.1\\n"\n' > "$ready_bin/rustc"
printf '#!/bin/sh\nprintf "cargo 1.98.1\\n"\n' > "$ready_bin/cargo"
chmod +x "$ready_bin/rustc" "$ready_bin/cargo"
mkdir -p "$RUSTUP_HOME/fixture-toolchains"
printf '%s\n' 1.80.0 > "$RUSTUP_HOME/fixture-toolchains/1.80.0"
printf '%s\n' 'default_toolchain = "1.80.0"' > "$RUSTUP_HOME/settings.toml"
PATH="$ready_bin:$tools" sh "$script_dir/install_rust.sh" > "$work/shadowed.log"
if grep -Fq 'Rust/Cargo 1.98.1 is ready.' "$work/shadowed.log"; then
    printf '%s\n' 'error: the Rust on PATH hid the older default in Cargo home' >&2; exit 1
fi
grep -Fq 'your default toolchain was kept' "$work/shadowed.log"
# Once Cargo's home is on PATH, PATH order decides.
PATH="$ready_bin:$CARGO_HOME/bin:$tools" sh "$script_dir/install_rust.sh" > "$work/path-order.log"
grep -Fxq 'Rust/Cargo 1.98.1 is ready.' "$work/path-order.log"
# A cargo that does not run is not a ready Rust.
printf '%s\n' '#!/bin/sh' 'exit 1' > "$ready_bin/cargo"
if PATH="$ready_bin:$tools" CARGO_HOME="$work/broken-cargo/cargo" RUSTUP_HOME="$work/broken-cargo/rustup" \
    sh "$script_dir/install_rust.sh" > "$work/broken-cargo.log" 2>&1; then
    printf '%s\n' 'error: a cargo that does not run was accepted' >&2; exit 1
fi
grep -Fq 'installed without rustup' "$work/broken-cargo.log"
# A rustc in Cargo's home without a cargo beside it does not count: a
# complete Rust on PATH answers instead, and without one the helper goes on to
# add the missing proxy.
printf '%s\n' 'default_toolchain = "stable"' > "$RUSTUP_HOME/settings.toml"
rm "$CARGO_HOME/bin/cargo"
printf '#!/bin/sh\nprintf "cargo 1.98.1\\n"\n' > "$ready_bin/cargo"
PATH="$ready_bin:$tools" sh "$script_dir/install_rust.sh" > "$work/rustc-only-path.log"
grep -Fxq 'Rust/Cargo 1.98.1 is ready.' "$work/rustc-only-path.log"
: > "$CARGO_HOME/calls"
sh "$script_dir/install_rust.sh" > "$work/rustc-only.log"
grep -Fxq 'default' "$CARGO_HOME/calls"
[ -L "$CARGO_HOME/bin/cargo" ]
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/rustc-only.log"

# An existing default older than the floor is kept. Stable is added beside it
# and the helper says how to select it, in one line.
mkdir -p "$RUSTUP_HOME/fixture-toolchains"
printf '%s\n' 1.80.0 > "$RUSTUP_HOME/fixture-toolchains/1.80.0"
rm "$RUSTUP_HOME/fixture-toolchains/stable"
printf '%s\n' 'default_toolchain = "1.80.0"' 'profile = "minimal"' > "$RUSTUP_HOME/settings.toml"
cp "$RUSTUP_HOME/settings.toml" "$work/settings-before"
: > "$CARGO_HOME/calls"
sh "$script_dir/install_rust.sh" > "$work/old-default.log"
grep -Fxq 'toolchain install stable --profile minimal --no-self-update' "$CARGO_HOME/calls"
grep -Fxq 'Adding current stable Rust/Cargo alongside existing toolchains' "$work/old-default.log"
grep -Fxq '  stable-fixture installed - rustc 1.98.0 (fixture)' "$work/old-default.log"
if grep -Fq 'default stable' "$CARGO_HOME/calls"; then
    printf '%s\n' 'error: an existing default was replaced' >&2; exit 1
fi
cmp "$work/settings-before" "$RUSTUP_HOME/settings.toml"
# shellcheck disable=SC2016  # the assertion is the literal text of the helper
grep -Fxq 'Rust 1.95 or newer is now installed as `stable`, and your default toolchain was kept. Select stable with `rustup default stable`, or for one build with `RUSTUP_TOOLCHAIN=stable cerulion node build <node>`.' \
    "$work/old-default.log"
if grep -Fq 'is ready' "$work/old-default.log"; then
    printf '%s\n' 'error: an older default was reported ready' >&2; exit 1
fi
RUSTUP_TOOLCHAIN=stable "$CARGO_HOME/bin/rustc" -vV | grep -Fxq 'release: 1.98.0'

# No default at all: the stable already installed is reused, and becomes the
# default. The rest of the settings stay.
printf '%s\n' 'profile = "minimal"' > "$RUSTUP_HOME/settings.toml"
: > "$CARGO_HOME/calls"
sh "$script_dir/install_rust.sh" > "$work/no-default.log"
grep -Fxq 'default stable' "$CARGO_HOME/calls"
if grep -Fq 'toolchain install' "$CARGO_HOME/calls"; then
    printf '%s\n' 'error: an installed stable at the floor was installed again' >&2; exit 1
fi
[ "$(cat "$RUSTUP_HOME/settings.toml")" = "$(printf '%s\n' 'profile = "minimal"' 'default_toolchain = "stable"')" ]
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/no-default.log"

# An installed stable older than the floor is updated to current stable.
printf '%s\n' 1.80.0 > "$RUSTUP_HOME/fixture-toolchains/stable"
: > "$CARGO_HOME/calls"
sh "$script_dir/install_rust.sh" > "$work/stale-stable.log"
grep -Fxq 'toolchain install stable --profile minimal --no-self-update' "$CARGO_HOME/calls"
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/stale-stable.log"

rm "$RUSTUP_HOME/fixture-toolchains/stable"
if FIXTURE_FAIL_INSTALL=1 sh "$script_dir/install_rust.sh" > "$work/fail.log" 2>&1; then
    printf '%s\n' 'error: failed toolchain install was accepted' >&2; exit 1
fi
grep -Fq 'could not install stable Rust/Cargo' "$work/fail.log"
if FIXTURE_STABLE_RELEASE=1.94.0 sh "$script_dir/install_rust.sh" > "$work/old-stable.log" 2>&1; then
    printf '%s\n' 'error: a stable older than the floor was accepted' >&2; exit 1
fi
grep -Fq 'stable Rust from rustup is 1.94.0, older than Rust 1.95' "$work/old-stable.log"
rm -rf "$CARGO_HOME" "$RUSTUP_HOME"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME"
# No Rust and no rustup, and the bootstrap succeeds but the stable install
# fails: the helper stops with its own error and exits 1, no default is set,
# and none of the bootstrap's stdout reaches either stream.
if FIXTURE_FAIL_INSTALL=1 sh "$script_dir/install_rust.sh" > "$work/fresh-fail.log" 2> "$work/fresh-fail.err"; then
    printf '%s\n' 'error: a fresh install whose stable install failed was accepted' >&2; exit 1
else
    fresh_fail_status=$?
fi
[ "$fresh_fail_status" -eq 1 ] ||
    { printf 'error: a fresh install whose stable install failed exited %s, not 1\n' "$fresh_fail_status" >&2; exit 1; }
printf '%s\n' 'Installing current stable Rust/Cargo with rustup' > "$work/fresh-fail.expected"
cmp "$work/fresh-fail.expected" "$work/fresh-fail.log" ||
    { printf '%s\n' 'error: a failed fresh stable install wrote other stdout' >&2; cat "$work/fresh-fail.log" >&2; exit 1; }
printf '%s\n' 'info: profile set to minimal' 'info: default host tuple is aarch64-unknown-linux-gnu' \
    'info: skipping toolchain installation' \
    'error: could not install stable Rust/Cargo; Cerulion binaries have not been replaced' \
    > "$work/fresh-fail-err.expected"
cmp "$work/fresh-fail-err.expected" "$work/fresh-fail.err" ||
    { printf '%s\n' 'error: a failed fresh stable install hid or added output' >&2; cat "$work/fresh-fail.err" >&2; exit 1; }
for fresh_fail_log in log err; do
    if grep -Fx -f "$work/bootstrap-lines" "$work/fresh-fail.$fresh_fail_log" >&2; then
        printf 'error: the bootstrap stdout reached the helper %s\n' "$fresh_fail_log" >&2; exit 1
    fi
done
printf '%s\n' 'run stable rustc -vV [auto-install=0 cwd=/]' \
    'toolchain install stable --profile minimal --no-self-update' > "$work/fresh-fail-calls.expected"
cmp "$work/fresh-fail-calls.expected" "$CARGO_HOME/calls" ||
    { printf '%s\n' 'error: a failed fresh stable install made other rustup calls' >&2; cat "$CARGO_HOME/calls" >&2; exit 1; }
# The bootstrap left a rustup and its settings; the cases below need neither.
rm -rf "$CARGO_HOME" "$RUSTUP_HOME"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME"
if FIXTURE_FAIL_DOWNLOAD=1 sh "$script_dir/install_rust.sh" > "$work/download.log" 2>&1; then
    printf '%s\n' 'error: failed rustup download was accepted' >&2; exit 1
fi
grep -Fq 'could not download the official rustup installer' "$work/download.log"
# A failed bootstrap shows its whole stdout after its stderr, then the
# helper's own error, and the helper exits 1.
if FIXTURE_FAIL_BOOTSTRAP=1 sh "$script_dir/install_rust.sh" > "$work/init-fail.log" 2> "$work/init-fail.err"; then
    printf '%s\n' 'error: failed rustup bootstrap was accepted' >&2; exit 1
else
    init_fail_status=$?
fi
[ "$init_fail_status" -eq 1 ] ||
    { printf 'error: a failed bootstrap exited %s, not 1\n' "$init_fail_status" >&2; exit 1; }
printf '%s\n' 'Installing current stable Rust/Cargo with rustup' > "$work/init-fail.expected"
cmp "$work/init-fail.expected" "$work/init-fail.log" ||
    { printf '%s\n' 'error: a failed bootstrap wrote to stdout' >&2; cat "$work/init-fail.log" >&2; exit 1; }
{
    printf '%s\n' 'info: profile set to minimal' 'info: default host tuple is aarch64-unknown-linux-gnu' \
        'info: skipping toolchain installation' 'error: fixture bootstrap failed'
    cat "$work/bootstrap-stdout"
    printf '%s\n' 'error: Rust/Cargo installation failed; Cerulion binaries have not been replaced'
} > "$work/init-fail-err.expected"
cmp "$work/init-fail-err.expected" "$work/init-fail.err" ||
    { printf '%s\n' 'error: a failed bootstrap hid its output' >&2; cat "$work/init-fail.err" >&2; exit 1; }
[ ! -e "$CARGO_HOME/bin/rustup" ]
printf '%s\n' '#!/bin/sh' > "$tools/cargo"
chmod +x "$tools/cargo"
if sh "$script_dir/install_rust.sh" > "$work/unmanaged.log" 2>&1; then
    printf '%s\n' 'error: unmanaged Cargo installation was replaced' >&2; exit 1
fi
grep -Fq 'installed without rustup' "$work/unmanaged.log"
rm "$tools/cargo"
mkdir -p "$CARGO_HOME/bin"
ln -s "$work/missing-unmanaged-cargo" "$CARGO_HOME/bin/cargo"
if sh "$script_dir/install_rust.sh" > "$work/unmanaged-link.log" 2>&1; then
    printf '%s\n' 'error: unmanaged dangling Cargo symlink was replaced' >&2; exit 1
fi
grep -Fq 'installed without rustup' "$work/unmanaged-link.log"
[ -L "$CARGO_HOME/bin/cargo" ]
[ ! -e "$CARGO_HOME/bin/cargo" ]
rm "$CARGO_HOME/bin/cargo"

# PATH-only rustup with an empty custom Cargo home must expose working proxies
# there, while retaining existing Rustup settings and the external executable.
cp "$work/rustup-fixture" "$tools/rustup"
printf '%s\n' 'default_toolchain = "stable"' > "$RUSTUP_HOME/settings.toml"
(
    unset HOME
    sh "$script_dir/install_rust.sh"
) > "$work/path-rustup.log"
for proxy in rustup cargo rustc; do
    [ -L "$CARGO_HOME/bin/$proxy" ]
done
RUSTUP_TOOLCHAIN=stable "$CARGO_HOME/bin/cargo" --version | grep -Fxq 'cargo 1.98.0 (fixture)'
RUSTUP_TOOLCHAIN=stable "$CARGO_HOME/bin/rustc" -vV | grep -Fxq 'release: 1.98.0'
[ "$(cat "$RUSTUP_HOME/settings.toml")" = 'default_toolchain = "stable"' ]
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/path-rustup.log"
# Existing paths are preserved even when they prevent usable proxies, and a
# refused run sets no default. Without a default the rustc proxy cannot run,
# so the existing Rust is not ready and the proxies are checked.
printf '%s\n' 'profile = "minimal"' > "$RUSTUP_HOME/settings.toml"
rustup_proxy_target=$(readlink "$CARGO_HOME/bin/cargo")
rm "$CARGO_HOME/bin/cargo"
for existing_cargo in 'cargo 1.97.0 (unmanaged)' 'cargo 1.98.0 (different build)'; do
    printf '#!/bin/sh\nprintf "%%s\\n" "%s"\n' "$existing_cargo" > "$CARGO_HOME/bin/cargo"
    chmod +x "$CARGO_HOME/bin/cargo"
    cp "$CARGO_HOME/bin/cargo" "$work/unmanaged-cargo-before"
    if sh "$script_dir/install_rust.sh" > "$work/wrong-proxy.log" 2>&1; then
        printf '%s\n' 'error: wrong Cargo build in existing proxy was accepted' >&2; exit 1
    fi
    grep -Fq "cargo proxy does not match stable Rust's Cargo; existing files were preserved" "$work/wrong-proxy.log"
    [ "$(cat "$CARGO_HOME/bin/cargo")" = "$(cat "$work/unmanaged-cargo-before")" ]
    [ "$(cat "$RUSTUP_HOME/settings.toml")" = 'profile = "minimal"' ]
done
rm "$CARGO_HOME/bin/cargo"
ln -s "$rustup_proxy_target" "$CARGO_HOME/bin/cargo"
if FIXTURE_PROXY_RELEASE=1.97.0 sh "$script_dir/install_rust.sh" > "$work/wrong-rustc.log" 2>&1; then
    printf '%s\n' 'error: a rustc proxy that selects another release was accepted' >&2; exit 1
fi
grep -Fq "rustc proxy does not select stable Rust; existing files were preserved" "$work/wrong-rustc.log"
[ "$(cat "$RUSTUP_HOME/settings.toml")" = 'profile = "minimal"' ]
rm "$CARGO_HOME/bin/cargo"
ln -s "$work/nonexistent-cargo" "$CARGO_HOME/bin/cargo"
if sh "$script_dir/install_rust.sh" > "$work/broken-proxy.log" 2>&1; then
    printf '%s\n' 'error: dangling Cargo proxy was replaced or accepted' >&2; exit 1
fi
[ -L "$CARGO_HOME/bin/cargo" ]
[ ! -e "$CARGO_HOME/bin/cargo" ]
grep -Fq 'cargo proxy is unusable; existing files were preserved' "$work/broken-proxy.log"
[ "$(cat "$RUSTUP_HOME/settings.toml")" = 'profile = "minimal"' ]
rm -rf "$CARGO_HOME" "$RUSTUP_HOME"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME"
rm "$tools/rustup"

# Homebrew-style wrapper rustup: /opt/homebrew/bin/rustup symlinks to a wrapper
# script in Cellar/rustup/<ver>/bin/rustup that ignores $0 and execs
# libexec/bin/rustup, while sibling rustc and cargo wrappers live beside it
# (and under the version-stable opt/rustup/bin symlink).
mkdir -p "$work/homebrew"
hb_root=$(CDPATH='' cd -P -- "$work/homebrew" && pwd -P)
mkdir -p "$hb_root/bin" "$hb_root/opt" "$hb_root/Cellar/rustup/1.29.3/bin"     "$hb_root/Cellar/rustup/1.29.3/libexec/bin"
cp "$work/rustup-fixture" "$hb_root/Cellar/rustup/1.29.3/libexec/bin/rustup"
chmod +x "$hb_root/Cellar/rustup/1.29.3/libexec/bin/rustup"
ln -s rustup "$hb_root/Cellar/rustup/1.29.3/libexec/bin/rustc"
ln -s rustup "$hb_root/Cellar/rustup/1.29.3/libexec/bin/cargo"
for hb_tool in rustup rustc cargo; do
    cat > "$hb_root/Cellar/rustup/1.29.3/bin/$hb_tool" <<EOF
#!/bin/sh
exec "$hb_root/Cellar/rustup/1.29.3/libexec/bin/$hb_tool" "\$@"
EOF
    chmod +x "$hb_root/Cellar/rustup/1.29.3/bin/$hb_tool"
done
ln -s ../Cellar/rustup/1.29.3 "$hb_root/opt/rustup"
ln -s "$hb_root/Cellar/rustup/1.29.3/bin/rustup" "$hb_root/bin/rustup"
PATH="$hb_root/bin:$tools" sh "$script_dir/install_rust.sh" > "$work/homebrew-rustup.log"
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/homebrew-rustup.log"
for proxy in rustup cargo rustc; do
    [ -L "$CARGO_HOME/bin/$proxy" ]
done
[ "$(readlink "$CARGO_HOME/bin/rustc")" = "$hb_root/opt/rustup/bin/rustc" ] ||
    { printf 'error: rustc proxy did not use version-stable opt path: %s\n' "$(readlink "$CARGO_HOME/bin/rustc")" >&2; exit 1; }
[ "$(readlink "$CARGO_HOME/bin/cargo")" = "$hb_root/opt/rustup/bin/cargo" ] ||
    { printf 'error: cargo proxy did not use version-stable opt path: %s\n' "$(readlink "$CARGO_HOME/bin/cargo")" >&2; exit 1; }
"$CARGO_HOME/bin/rustc" -vV | grep -Fxq 'release: 1.98.0'
"$CARGO_HOME/bin/cargo" --version | grep -Fxq 'cargo 1.98.0 (fixture)'
# Idempotent rerun leaves Homebrew-backed proxies and settings untouched.
: > "$CARGO_HOME/calls"
PATH="$hb_root/bin:$tools" sh "$script_dir/install_rust.sh" > "$work/homebrew-repeat.log"
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/homebrew-repeat.log"
if grep -Fq 'toolchain install' "$CARGO_HOME/calls"; then
    printf '%s\n' 'error: Homebrew rustup rerun reinstalled stable' >&2; exit 1
fi
# Existing default is preserved when creating proxies for Homebrew wrapper.
rm -rf "$CARGO_HOME" "$RUSTUP_HOME"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME/fixture-toolchains"
printf '%s\n' '1.80.0' > "$RUSTUP_HOME/fixture-toolchains/1.80.0"
printf '%s\n' 'default_toolchain = "1.80.0"' 'profile = "minimal"' > "$RUSTUP_HOME/settings.toml"
PATH="$hb_root/bin:$tools" sh "$script_dir/install_rust.sh" > "$work/homebrew-keep-default.log"
grep -Fq 'your default toolchain was kept' "$work/homebrew-keep-default.log"
[ "$(cat "$RUSTUP_HOME/settings.toml")" = "$(printf '%s\n' 'default_toolchain = "1.80.0"' 'profile = "minimal"')" ]
RUSTUP_TOOLCHAIN=stable "$CARGO_HOME/bin/rustc" -vV | grep -Fxq 'release: 1.98.0'
RUSTUP_TOOLCHAIN=stable "$CARGO_HOME/bin/cargo" --version | grep -Fxq 'cargo 1.98.0 (fixture)'
rm -rf "$CARGO_HOME" "$RUSTUP_HOME"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME"

# Symlinked PATH directory with a relative rustup symlink containing '..':
# kernel resolves '..' from the physical directory, not the logical symlinked
# PATH directory. Proxy links must still resolve to the version-stable opt/ path.
hb_sym_root=$work/homebrew-sym
mkdir -p "$hb_sym_root/brew/bin" "$hb_sym_root/brew/opt" \
    "$hb_sym_root/brew/Cellar/rustup/1.29.3/bin" \
    "$hb_sym_root/brew/Cellar/rustup/1.29.3/libexec/bin"
hb_sym_root=$(CDPATH='' cd -P -- "$hb_sym_root" && pwd -P)
cp "$work/rustup-fixture" "$hb_sym_root/brew/Cellar/rustup/1.29.3/libexec/bin/rustup"
chmod +x "$hb_sym_root/brew/Cellar/rustup/1.29.3/libexec/bin/rustup"
ln -s rustup "$hb_sym_root/brew/Cellar/rustup/1.29.3/libexec/bin/rustc"
ln -s rustup "$hb_sym_root/brew/Cellar/rustup/1.29.3/libexec/bin/cargo"
for hb_tool in rustup rustc cargo; do
    cat > "$hb_sym_root/brew/Cellar/rustup/1.29.3/bin/$hb_tool" <<EOF
#!/bin/sh
exec "$hb_sym_root/brew/Cellar/rustup/1.29.3/libexec/bin/$hb_tool" "\$@"
EOF
    chmod +x "$hb_sym_root/brew/Cellar/rustup/1.29.3/bin/$hb_tool"
done
ln -s ../Cellar/rustup/1.29.3 "$hb_sym_root/brew/opt/rustup"
ln -s ../Cellar/rustup/1.29.3/bin/rustup "$hb_sym_root/brew/bin/rustup"
ln -s "$hb_sym_root/brew/bin" "$hb_sym_root/bin"
PATH="$hb_sym_root/bin:$tools" sh "$script_dir/install_rust.sh" > "$work/homebrew-sym-rustup.log"
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$work/homebrew-sym-rustup.log"
[ "$(readlink "$CARGO_HOME/bin/rustc")" = "$hb_sym_root/brew/opt/rustup/bin/rustc" ] ||
    { printf 'error: symlinked PATH rustc proxy did not use opt path: %s\n' "$(readlink "$CARGO_HOME/bin/rustc")" >&2; exit 1; }
[ "$(readlink "$CARGO_HOME/bin/cargo")" = "$hb_sym_root/brew/opt/rustup/bin/cargo" ] ||
    { printf 'error: symlinked PATH cargo proxy did not use opt path: %s\n' "$(readlink "$CARGO_HOME/bin/cargo")" >&2; exit 1; }
"$CARGO_HOME/bin/rustc" -vV | grep -Fxq 'release: 1.98.0'
"$CARGO_HOME/bin/cargo" --version | grep -Fxq 'cargo 1.98.0 (fixture)'
rm -rf "$CARGO_HOME" "$RUSTUP_HOME"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME"

# Failed setup with a wrapper that ignores $0 and has no sibling rustc/cargo:
# must exit non-zero, leave no broken links in CARGO_HOME/bin, set no default,
# and preserve any pre-existing files or links the user already had.
broken_wrap=$work/broken-wrapper
mkdir -p "$broken_wrap/bin" "$broken_wrap/libexec"
cp "$work/rustup-fixture" "$broken_wrap/libexec/rustup"
chmod +x "$broken_wrap/libexec/rustup"
cat > "$broken_wrap/bin/rustup" <<EOF
#!/bin/sh
exec "$broken_wrap/libexec/rustup" "\$@"
EOF
chmod +x "$broken_wrap/bin/rustup"
if PATH="$broken_wrap/bin:$tools" sh "$script_dir/install_rust.sh" > "$work/wrapper-fail.log" 2>&1; then
    printf '%s\n' 'error: wrapper without sibling proxies was accepted' >&2; exit 1
fi
for proxy in rustup cargo rustc; do
    if [ -e "$CARGO_HOME/bin/$proxy" ] || [ -L "$CARGO_HOME/bin/$proxy" ]; then
        printf 'error: failed setup left behind %s/bin/%s\n' "$CARGO_HOME" "$proxy" >&2; exit 1
    fi
done
[ ! -e "$RUSTUP_HOME/settings.toml" ] || ! grep -Fq 'default_toolchain' "$RUSTUP_HOME/settings.toml"
# Pre-existing file in CARGO_HOME/bin must survive a failed setup while newly
# created links are still rolled back.
mkdir -p "$CARGO_HOME/bin"
printf '%s\n' '#!/bin/sh' 'echo user-cargo' > "$CARGO_HOME/bin/cargo"
chmod +x "$CARGO_HOME/bin/cargo"
cp "$CARGO_HOME/bin/cargo" "$work/user-cargo-before"
if PATH="$broken_wrap/bin:$tools" sh "$script_dir/install_rust.sh" > "$work/wrapper-fail-preserve.log" 2>&1; then
    printf '%s\n' 'error: wrapper without sibling proxies was accepted with pre-existing cargo' >&2; exit 1
fi
cmp "$work/user-cargo-before" "$CARGO_HOME/bin/cargo" ||
    { printf '%s\n' 'error: failed setup modified or removed pre-existing cargo' >&2; exit 1; }
for proxy in rustup rustc; do
    if [ -e "$CARGO_HOME/bin/$proxy" ] || [ -L "$CARGO_HOME/bin/$proxy" ]; then
        printf 'error: failed setup left behind newly created %s/bin/%s\n' "$CARGO_HOME" "$proxy" >&2; exit 1
    fi
done
rm -rf "$CARGO_HOME" "$RUSTUP_HOME"
mkdir -p "$CARGO_HOME" "$RUSTUP_HOME"

# Another program can create a proxy path after the helper saw it absent, or
# replace a link the helper made. The helper removes only its own links, so
# whatever that program put there stays. The cases below count their failures,
# so that one run reports all of them.
race_failures=0
race_fail() {
    printf 'error: %s: %s\n' "$race_label" "$1" >&2
    race_failures=$((race_failures + 1))
}
race_tools=$work/race-tools
race_rustup_bin=$work/race-rustup-bin
mkdir -p "$race_tools" "$race_rustup_bin"
cp "$work/rustup-fixture" "$race_rustup_bin/rustup"
# Puts a foreign file, link or directory at RACE_PATH, once, in place of
# whatever is there. A twin is a link with the same target as the one it
# replaces; both exist until the rename, so their inodes differ.
cat > "$work/race-foreign" <<'EOF'
#!/bin/sh
set -eu
PATH=$RACE_REAL_BIN
[ ! -e "$RACE_CASE/fired" ] || exit 0
: > "$RACE_CASE/fired"
case "$RACE_KIND" in
    file) printf '%s\n' 'foreign file' > "$RACE_CASE/foreign" ;;
    link) ln -s "$RACE_CASE/foreign-target" "$RACE_CASE/foreign" ;;
    twin)
        readlink "$RACE_PATH" > "$RACE_CASE/twin-target"
        ln -s "$(cat "$RACE_CASE/twin-target")" "$RACE_CASE/foreign"
        ;;
    directory) mkdir "$RACE_PATH"; exit 0 ;;
    directory-link)
        mkdir "$RACE_CASE/foreign-target"
        ln -s "$RACE_CASE/foreign-target" "$RACE_CASE/foreign"
        ;;
esac
mv -f "$RACE_CASE/foreign" "$RACE_PATH"
EOF
# Stands in for both ln and rm, and acts only on a command whose last argument
# is RACE_PATH: `before` runs race-foreign ahead of the real tool, `signal`
# sends TERM to the helper, whose PID its lock holds, after a real ln. The
# real tool runs without the stand-ins on its PATH, since an rm that is itself
# a wrapper would find them there and loop.
cat > "$race_tools/ln" <<'EOF'
#!/bin/sh
set -eu
tool=${0##*/}
PATH=$RACE_REAL_BIN
for last do :; done
if [ "$last" != "$RACE_PATH" ]; then exec "$tool" "$@"; fi
case "$RACE_MODE:$tool" in
    before:*) sh "$RACE_FOREIGN" ;;
    signal:ln)
        ln "$@"
        : > "$RACE_CASE/fired"
        kill -TERM "$(cat "$CARGO_HOME/.cerulion-cargo-setup.lock")"
        exit 0
        ;;
esac
exec "$tool" "$@"
EOF
chmod +x "$race_tools/ln"
cp "$race_tools/ln" "$race_tools/rm"
RACE_REAL_BIN=$tools RACE_FOREIGN=$work/race-foreign
RACE_CASE='' RACE_PATH='' RACE_KIND='' RACE_MODE=''
export RACE_REAL_BIN RACE_FOREIGN RACE_CASE RACE_PATH RACE_KIND RACE_MODE
# Starts case $1, which acts on proxy $2, with empty Rust homes.
race_case() {
    race_label=$1
    RACE_CASE="$work/race/$1"
    race_cargo=$RACE_CASE/cargo race_rustup=$RACE_CASE/rustup
    mkdir -p "$race_cargo" "$race_rustup"
    RACE_PATH=$race_cargo/bin/$2 RACE_KIND='' RACE_MODE=''
}
# Runs the helper with the directories $1 ahead of the plain utilities.
race_run() {
    if PATH="$1:$tools" CARGO_HOME="$race_cargo" RUSTUP_HOME="$race_rustup" \
        sh "$script_dir/install_rust.sh" > "$RACE_CASE/log" 2>&1; then
        race_status=0
    else
        race_status=$?
    fi
}
race_expect_status() {
    [ "$race_status" -eq "$1" ] || race_fail "the helper exited $race_status, not $1"
}
race_expect_fired() {
    [ -e "$RACE_CASE/fired" ] || race_fail 'the case never reached its race'
}
race_expect_foreign() {
    case "$RACE_KIND" in
        file)
            [ ! -L "$RACE_PATH" ] && [ -f "$RACE_PATH" ] && [ "$(cat "$RACE_PATH")" = 'foreign file' ] ||
                race_fail "the foreign file at bin/${RACE_PATH##*/} was removed or changed"
            ;;
        link | directory-link)
            [ -L "$RACE_PATH" ] && [ "$(readlink "$RACE_PATH")" = "$RACE_CASE/foreign-target" ] ||
                race_fail "the foreign link at bin/${RACE_PATH##*/} was removed or changed"
            ;;
        twin)
            [ -L "$RACE_PATH" ] && [ "$(readlink "$RACE_PATH")" = "$(cat "$RACE_CASE/twin-target")" ] ||
                race_fail "the foreign link at bin/${RACE_PATH##*/} was removed or changed"
            ;;
        directory)
            [ ! -L "$RACE_PATH" ] && [ -d "$RACE_PATH" ] ||
                race_fail "the foreign directory at bin/${RACE_PATH##*/} was removed"
            ;;
    esac
    case "$RACE_KIND" in
        directory*)
            for race_entry in "$RACE_PATH"/* "$RACE_PATH"/.[!.]* "$RACE_PATH"/..?*; do
                [ ! -e "$race_entry" ] && [ ! -L "$race_entry" ] ||
                    race_fail "the helper left ${race_entry##*/} in the foreign directory"
            done
            ;;
    esac
}
# No proxy but the named ones, which are not the helper's, and no lock is left.
race_expect_rolled_back() {
    for race_proxy in rustup rustc cargo; do
        case " $* " in *" $race_proxy "*) continue ;; esac
        [ ! -e "$race_cargo/bin/$race_proxy" ] && [ ! -L "$race_cargo/bin/$race_proxy" ] ||
            race_fail "the failed run left its bin/$race_proxy"
    done
}
race_expect_unlocked() {
    for race_leftover in "$race_cargo"/.cerulion-* "$race_rustup"/.cerulion-*; do
        [ ! -e "$race_leftover" ] && [ ! -L "$race_leftover" ] ||
            race_fail "the run left ${race_leftover##*/}"
    done
}

# The path fills between the absence check and the helper's own link.
for race_name in rustup rustc cargo; do
    for race_kind in file link directory directory-link; do
        race_case "appears-$race_name-$race_kind" "$race_name"
        RACE_KIND=$race_kind RACE_MODE=before
        race_run "$race_tools:$race_rustup_bin"
        race_expect_fired
        race_expect_foreign
        race_expect_status 1
        grep -Fxq "error: could not create Rust proxy: $RACE_PATH" "$RACE_CASE/log" ||
            race_fail 'the helper did not name the proxy it could not create'
        race_expect_rolled_back "$race_name"
        race_expect_unlocked
    done
done
# The helper's own link is replaced, and then setup fails at its last step.
for race_name in rustup rustc cargo; do
    for race_kind in file link twin; do
        race_case "rollback-$race_name-$race_kind" "$race_name"
        RACE_KIND=$race_kind
        FIXTURE_DEFAULT_HOOK=$RACE_FOREIGN
        export FIXTURE_DEFAULT_HOOK
        race_run "$race_rustup_bin"
        unset FIXTURE_DEFAULT_HOOK
        race_expect_fired
        race_expect_foreign
        race_expect_status 1
        grep -Fxq 'error: could not make stable Rust the default toolchain' "$RACE_CASE/log" ||
            race_fail 'setup did not fail at the default toolchain'
        race_expect_rolled_back "$race_name"
        race_expect_unlocked
    done
done
# The helper's link to the first candidate is replaced while the helper checks
# it. This rustup is a wrapper that ignores its name, so that check fails and
# the helper goes on to the wrapper's siblings.
race_wrapper=$work/race-wrapper
mkdir -p "$race_wrapper/bin" "$race_wrapper/libexec"
cp "$work/rustup-fixture" "$race_wrapper/libexec/rustup"
for race_name in rustc cargo; do
    ln -s rustup "$race_wrapper/libexec/$race_name"
    printf '#!/bin/sh\nexec "%s" "$@"\n' "$race_wrapper/libexec/$race_name" > "$race_wrapper/bin/$race_name"
done
cat > "$race_wrapper/bin/rustup" <<EOF
#!/bin/sh
[ "\$0" != "\$RACE_PATH" ] || sh "\$RACE_FOREIGN"
exec "$race_wrapper/libexec/rustup" "\$@"
EOF
chmod +x "$race_wrapper/bin/rustup" "$race_wrapper/bin/rustc" "$race_wrapper/bin/cargo"
for race_name in rustc cargo; do
    for race_kind in file link twin; do
        race_case "candidate-$race_name-$race_kind" "$race_name"
        RACE_KIND=$race_kind
        race_run "$race_wrapper/bin"
        race_expect_fired
        race_expect_foreign
        race_expect_status 1
        race_expect_rolled_back "$race_name"
        race_expect_unlocked
    done
done
# A signal that arrives as a link is made still removes that link.
for race_name in rustup rustc cargo; do
    race_case "signal-$race_name" "$race_name"
    RACE_MODE=signal
    race_run "$race_tools:$race_rustup_bin"
    race_expect_fired
    race_expect_status 143
    race_expect_rolled_back
    race_expect_unlocked
done
# Setup succeeds, but the helper cannot remove its lock or its download
# directory. It exits nonzero, so it also takes back the links it made. The rm
# stand-in refuses only that path.
race_stuck_tools=$work/race-stuck-tools
mkdir -p "$race_stuck_tools"
cat > "$race_stuck_tools/rm" <<'EOF'
#!/bin/sh
set -eu
for last do :; done
case "$last" in
    "$RACE_PATH"*)
        : > "$RACE_CASE/fired"
        printf 'rm: %s: Operation not permitted\n' "$last" >&2
        exit 1
        ;;
esac
PATH=$RACE_REAL_BIN
exec rm "$@"
EOF
chmod +x "$race_stuck_tools/rm"
for race_stuck in cargo-lock rustup-lock download; do
    for race_existing in none cargo; do
        # With a cargo in place the helper refuses to download rustup.
        [ "$race_stuck:$race_existing" != download:cargo ] || continue
        race_case "stuck-$race_stuck-existing-$race_existing" cargo
        race_path=$race_stuck_tools:$race_rustup_bin
        race_kept=''
        case "$race_stuck" in
            cargo-lock) RACE_PATH=$race_cargo/.cerulion-cargo-setup.lock ;;
            rustup-lock) RACE_PATH=$race_rustup/.cerulion-rustup-setup.lock ;;
            download)
                # The bootstrap installs a rustup of its own, which stays.
                RACE_PATH=$RACE_CASE/cerulion-rust.
                race_path=$race_stuck_tools
                race_kept=rustup
                ;;
        esac
        if [ "$race_existing" = cargo ]; then
            mkdir -p "$race_cargo/bin"
            ln -s "$race_rustup_bin/rustup" "$race_cargo/bin/cargo"
            race_kept=cargo
        fi
        TMPDIR=$RACE_CASE race_run "$race_path"
        race_expect_fired
        race_expect_status 1
        grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$RACE_CASE/log" ||
            race_fail 'setup did not succeed before its cleanup failed'
        race_expect_rolled_back "$race_kept"
        if [ "$race_existing" = cargo ]; then
            [ "$(readlink "$race_cargo/bin/cargo")" = "$race_rustup_bin/rustup" ] ||
                race_fail 'the cargo link that was there before was removed'
        fi
    done
done
# Removing a rejected candidate link can fail. The helper must then stop
# trying further candidates and keep the link recorded, so that cleanup still
# removes it. The rm stand-in refuses only the first removal of the proxy path,
# so cleanup's own attempt can succeed.
race_stuck_once=$work/race-stuck-once
mkdir -p "$race_stuck_once"
cat > "$race_stuck_once/rm" <<'EOF'
#!/bin/sh
set -eu
for last do :; done
# Removal moves the link to a private name beside it before removing it.
if { [ "$last" = "$RACE_PATH" ] || [ "$last" = "$RACE_PATH.cerulion-removing" ]; } &&
    [ ! -e "$RACE_CASE/rm-refused" ]; then
    : > "$RACE_CASE/rm-refused"
    : > "$RACE_CASE/fired"
    printf 'rm: %s: Operation not permitted\n' "$last" >&2
    exit 1
fi
PATH=$RACE_REAL_BIN
exec rm "$@"
EOF
chmod +x "$race_stuck_once/rm"
for race_name in rustc cargo; do
    race_case "stuck-removal-$race_name" "$race_name"
    race_run "$race_stuck_once:$race_wrapper/bin"
    race_expect_fired
    race_expect_status 1
    for race_proxy in rustup rustc cargo; do
        [ ! -e "$race_cargo/bin/$race_proxy" ] && [ ! -L "$race_cargo/bin/$race_proxy" ] ||
            race_fail "cleanup left the helper's bin/$race_proxy"
    done
    race_expect_unlocked
done
# Another program can replace a link between the helper's identity check and
# its removal. The rm stand-in puts a foreign file or a same-target twin link
# at the proxy path just before the removal that names it, and the mv
# stand-in does the same just before the proxy path is moved aside. Whatever
# replaced the link must survive cleanup.
race_swap_tools=$work/race-swap-tools
mkdir -p "$race_swap_tools"
cat > "$race_swap_tools/rm" <<'EOF'
#!/bin/sh
set -eu
tool=${0##*/}
for last do :; done
for swap_arg do
    if [ "$swap_arg" = "$RACE_PATH" ]; then
        PATH=$RACE_REAL_BIN
        sh "$RACE_FOREIGN"
    fi
done
PATH=$RACE_REAL_BIN
exec "$tool" "$@"
EOF
chmod +x "$race_swap_tools/rm"
cp "$race_swap_tools/rm" "$race_swap_tools/mv"
printf '#!/bin/sh\nexit 1\n' > "$work/race-fail-default"
for race_name in rustc cargo; do
    for race_kind in file twin; do
        race_case "swap-before-removal-$race_name-$race_kind" "$race_name"
        RACE_KIND=$race_kind
        FIXTURE_DEFAULT_HOOK=$work/race-fail-default
        export FIXTURE_DEFAULT_HOOK
        race_run "$race_swap_tools:$race_rustup_bin"
        unset FIXTURE_DEFAULT_HOOK
        race_expect_fired
        race_expect_foreign
        race_expect_status 1
        race_expect_rolled_back "$race_name"
        race_expect_unlocked
    done
done
# Another program can replace a new link with a same-target twin right after
# it is published and before the helper records it. The ln stand-in swaps in
# the twin just after the ln that publishes the proxy path. Cleanup must not
# take the twin for the helper's link.
race_publish_tools=$work/race-publish-tools
mkdir -p "$race_publish_tools"
cat > "$race_publish_tools/ln" <<'EOF'
#!/bin/sh
set -eu
PATH=$RACE_REAL_BIN
for last do :; done
ln "$@" || exit $?
if [ "$last" = "$RACE_PATH" ]; then
    RACE_KIND=twin sh "$RACE_FOREIGN"
fi
EOF
chmod +x "$race_publish_tools/ln"
for race_name in rustup rustc cargo; do
    race_case "swap-before-record-$race_name" "$race_name"
    RACE_KIND=twin
    FIXTURE_DEFAULT_HOOK=$work/race-fail-default
    export FIXTURE_DEFAULT_HOOK
    race_run "$race_publish_tools:$race_rustup_bin"
    unset FIXTURE_DEFAULT_HOOK
    race_expect_fired
    race_expect_foreign
    race_expect_status 1
    race_expect_rolled_back "$race_name"
    race_expect_unlocked
done
# Setup succeeds, but the helper cannot release its Rustup lock. A waiting
# installer that shares only the Cargo home must not get the Cargo lock until
# the helper has taken back its links, and the links it makes afterwards must
# stay. The rm stand-in refuses to remove the Rustup lock. When the Cargo lock
# goes, it starts the waiting installer and, once that installer holds the
# Cargo lock or finishes, lets a refused Rustup lock removal go ahead, so the
# helper finishes either way.
race_late_tools=$work/race-late-tools
mkdir -p "$race_late_tools"
cat > "$race_late_tools/rm" <<'EOF'
#!/bin/sh
set -eu
PATH=$RACE_REAL_BIN
for last do :; done
if [ "$last" = "$LATE_RUSTUP_LOCK" ]; then
    : > "$RACE_CASE/fired"
    printf 'rm: %s: Operation not permitted\n' "$last" >&2
    exit 1
fi
if [ "$last" = "$LATE_CARGO_LOCK" ]; then
    rm "$@" || exit $?
    : > "$RACE_CASE/cargo-released"
    (
        PATH="$race_rustup_bin:$RACE_REAL_BIN" CARGO_HOME="$race_cargo" RUSTUP_HOME="$LATE_RUSTUP_B"
        if sh "$LATE_HELPER" > "$RACE_CASE/waiter.log" 2>&1; then late_status=0; else late_status=$?; fi
        echo $late_status > "$RACE_CASE/waiter.status"
    ) &
    late_attempt=0
    while [ ! -e "$RACE_CASE/waiter.status" ] && [ "$late_attempt" -lt 100 ]; do
        # The helper removed the Cargo lock just above, so a lock here is the waiter's.
        [ ! -f "$race_cargo/.cerulion-cargo-setup.lock" ] || break
        late_attempt=$((late_attempt + 1))
        sleep 0.05
    done
    exit 0
fi
exec rm "$@"
EOF
chmod +x "$race_late_tools/rm"
race_case late-rustup-release-waiter cargo
LATE_RUSTUP_LOCK=$race_rustup/.cerulion-rustup-setup.lock
LATE_CARGO_LOCK=$race_cargo/.cerulion-cargo-setup.lock
LATE_RUSTUP_B=$RACE_CASE/rustup-b
LATE_HELPER=$script_dir/install_rust.sh
mkdir -p "$LATE_RUSTUP_B"
export LATE_RUSTUP_LOCK LATE_CARGO_LOCK LATE_RUSTUP_B LATE_HELPER race_late_tools race_rustup_bin race_cargo
race_run "$race_late_tools:$race_rustup_bin"
late_attempt=0
while [ ! -e "$RACE_CASE/waiter.status" ] && [ "$late_attempt" -lt 600 ]; do
    late_attempt=$((late_attempt + 1))
    sleep 0.05
done
race_expect_fired
race_expect_status 1
grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$RACE_CASE/log" ||
    race_fail 'setup did not succeed before its Rustup lock release failed'
[ -e "$RACE_CASE/waiter.status" ] || race_fail 'the waiting installer did not finish'
[ "$(cat "$RACE_CASE/waiter.status" 2>/dev/null)" = 0 ] ||
    race_fail "the waiting installer exited $(cat "$RACE_CASE/waiter.status" 2>/dev/null)"
for race_proxy in rustup rustc cargo; do
    [ -e "$race_cargo/bin/$race_proxy" ] ||
        race_fail "the waiting installer lost bin/$race_proxy"
done
for late_left in "$race_cargo"/.cerulion-*; do
    [ ! -e "$late_left" ] || race_fail "the runs left ${late_left##*/} in the Cargo home"
done
unset LATE_RUSTUP_LOCK LATE_CARGO_LOCK LATE_RUSTUP_B LATE_HELPER
# Another program can put a file at the proxy path after cleanup moved a
# foreign entry aside and found the path free, but before it moves that entry
# back. The file put there meanwhile must stay. The mv stand-in writes that
# file just before the move back, which names the proxy path last.
race_back_tools=$work/race-back-tools
mkdir -p "$race_back_tools"
cat > "$race_back_tools/mv" <<'EOF'
#!/bin/sh
set -eu
PATH=$RACE_REAL_BIN
for last do :; done
for back_arg do
    if [ "$back_arg" = "$RACE_PATH" ]; then sh "$RACE_FOREIGN"; fi
    case $back_arg in
        "$RACE_PATH".cerulion-removing)
            if [ "$last" = "$RACE_PATH" ] && [ ! -e "$RACE_CASE/back-raced" ]; then
                : > "$RACE_CASE/back-raced"
                printf '%s\n' 'later file' > "$RACE_PATH"
            fi
            ;;
    esac
done
exec mv "$@"
EOF
chmod +x "$race_back_tools/mv"
for race_name in rustc cargo; do
    race_case "swap-before-restore-$race_name" "$race_name"
    RACE_KIND='file'
    FIXTURE_DEFAULT_HOOK=$work/race-fail-default
    export FIXTURE_DEFAULT_HOOK
    race_run "$race_back_tools:$race_swap_tools:$race_rustup_bin"
    unset FIXTURE_DEFAULT_HOOK
    race_expect_fired
    [ -e "$RACE_CASE/back-raced" ] || race_fail 'the move back was never reached'
    [ ! -L "$RACE_PATH" ] && [ -f "$RACE_PATH" ] && [ "$(cat "$RACE_PATH")" = 'later file' ] ||
        race_fail "the file put at bin/$race_name before the move back was overwritten"
    race_expect_status 1
    race_expect_rolled_back "$race_name"
    rm -f "$RACE_PATH.cerulion-removing"
    race_expect_unlocked
done
# Another program can put a file or a directory at the proxy path after cleanup
# moved a foreign entry aside, but before it moves that entry back. The entry
# cannot go back then. Cleanup must fail and name the path, the entry put
# there must stay as it is, and the displaced entry must stay at the private
# name beside it, not inside a directory put at the path. The mv stand-in
# puts the file or directory there just before the move back, which names
# the proxy path last, and only once, so that later attempts see it too.
race_occupied_tools=$work/race-occupied-tools
mkdir -p "$race_occupied_tools"
cat > "$race_occupied_tools/mv" <<'EOF'
#!/bin/sh
set -eu
PATH=$RACE_REAL_BIN
for last do :; done
for back_arg do
    if [ "$back_arg" = "$RACE_PATH" ]; then sh "$RACE_FOREIGN"; fi
    case $back_arg in
        "$RACE_PATH".cerulion-removing)
            if [ "$last" = "$RACE_PATH" ] && [ ! -e "$RACE_CASE/back-raced" ]; then
                : > "$RACE_CASE/back-raced"
                case $BACK_PUTS in
                    directory) mkdir "$RACE_PATH" ;;
                    *) printf '%s\n' 'later file' > "$RACE_PATH" ;;
                esac
            fi
            ;;
    esac
done
exec mv "$@"
EOF
chmod +x "$race_occupied_tools/mv"
for race_name in rustc cargo; do
    for back_puts in file directory; do
        race_case "restore-occupied-$back_puts-$race_name" "$race_name"
        RACE_KIND='file' BACK_PUTS=$back_puts
        FIXTURE_DEFAULT_HOOK=$work/race-fail-default
        export FIXTURE_DEFAULT_HOOK BACK_PUTS
        race_run "$race_occupied_tools:$race_swap_tools:$race_rustup_bin"
        unset FIXTURE_DEFAULT_HOOK BACK_PUTS
        race_expect_fired
        [ -e "$RACE_CASE/back-raced" ] || race_fail 'the move back was never reached'
        if [ "$back_puts" = directory ]; then
            [ ! -L "$RACE_PATH" ] && [ -d "$RACE_PATH" ] ||
                race_fail "the directory put at bin/$race_name before the move back was removed"
            for race_entry in "$RACE_PATH"/* "$RACE_PATH"/.[!.]*; do
                [ ! -e "$race_entry" ] && [ ! -L "$race_entry" ] ||
                    race_fail "the move back left ${race_entry##*/} in the directory put at bin/$race_name"
            done
        else
            [ ! -L "$RACE_PATH" ] && [ -f "$RACE_PATH" ] &&
                [ "$(cat "$RACE_PATH")" = 'later file' ] ||
                race_fail "the file put at bin/$race_name before the move back was overwritten"
        fi
        [ ! -L "$RACE_PATH.cerulion-removing" ] && [ -f "$RACE_PATH.cerulion-removing" ] &&
            [ "$(cat "$RACE_PATH.cerulion-removing")" = 'foreign file' ] ||
            race_fail "the displaced foreign file is not kept at bin/$race_name.cerulion-removing"
        race_expect_status 1
        grep -Fq "could not put $RACE_PATH.cerulion-removing back at $RACE_PATH" "$RACE_CASE/log" ||
            race_fail "the helper did not name bin/$race_name as the path it could not put back"
        race_expect_rolled_back "$race_name"
        rm -f "$RACE_PATH.cerulion-removing"
        race_expect_unlocked
    done
done
# Another program can keep a file of its own at the old fixed staging name
# bin/.cerulion-proxy-link. Creating the proxies must leave it as it is.
race_case staging-name-taken rustc
mkdir -p "$race_cargo/bin"
printf '%s\n' 'foreign staging file' > "$race_cargo/bin/.cerulion-proxy-link"
race_run "$race_rustup_bin"
race_expect_status 0
[ ! -L "$race_cargo/bin/.cerulion-proxy-link" ] && [ -f "$race_cargo/bin/.cerulion-proxy-link" ] &&
    [ "$(cat "$race_cargo/bin/.cerulion-proxy-link")" = 'foreign staging file' ] ||
    race_fail 'the file at bin/.cerulion-proxy-link was removed or changed'
for race_proxy in rustup rustc cargo; do
    [ -L "$race_cargo/bin/$race_proxy" ] || race_fail "setup left no bin/$race_proxy link"
done
race_expect_unlocked
# Another program can put a file at a proxy's aside name after cleanup finds
# that name free, but before cleanup moves its link aside. The ln stand-in
# puts the file there just before the hard link that takes the aside name.
# The file must stay, and the helper's links must stay too, still recorded,
# rather than being counted as removed.
race_aside_tools=$work/race-aside-tools
mkdir -p "$race_aside_tools"
cat > "$race_aside_tools/ln" <<'EOF'
#!/bin/sh
set -eu
PATH=$RACE_REAL_BIN
for last do :; done
case "$last" in
    "$RACE_PATH".cerulion-removing)
        if [ ! -e "$RACE_CASE/fired" ]; then
            : > "$RACE_CASE/fired"
            printf '%s\n' 'foreign aside file' > "$last"
        fi
        ;;
esac
exec ln "$@"
EOF
chmod +x "$race_aside_tools/ln"
for race_name in rustc cargo; do
    race_case "aside-taken-$race_name" "$race_name"
    FIXTURE_DEFAULT_HOOK=$work/race-fail-default
    export FIXTURE_DEFAULT_HOOK
    race_run "$race_aside_tools:$race_rustup_bin"
    unset FIXTURE_DEFAULT_HOOK
    race_expect_fired
    race_expect_status 1
    [ ! -L "$RACE_PATH.cerulion-removing" ] && [ -f "$RACE_PATH.cerulion-removing" ] &&
        [ "$(cat "$RACE_PATH.cerulion-removing")" = 'foreign aside file' ] ||
        race_fail "the file put at bin/$race_name.cerulion-removing was removed or changed"
    [ -L "$RACE_PATH" ] ||
        race_fail "the helper's bin/$race_name link went missing"
    rm -f "$RACE_PATH.cerulion-removing"
    race_expect_unlocked
done
[ "$race_failures" -eq 0 ] ||
    { printf 'error: %s proxy ownership checks failed\n' "$race_failures" >&2; exit 1; }

# Exercise the real installer transaction: a failed toolchain install cannot
# replace any of the existing sibling binaries, and success activates all three.
# The installers below run on a PATH of plain utilities, so a Rust the host has
# installed cannot answer for the fixture.
PATH=$original_path
export PATH
con_bin=$work/concurrent-tools
mkdir -p "$con_bin"
# GNU tar invokes gzip for -z; libarchive can decompress internally.
for utility in awk grep sed mktemp rm chmod cp cat dirname mkdir sleep sh uname tar gzip basename stat ps date wc tr ls mv cmp shasum sha256sum; do
    utility_path=$(command -v "$utility" 2>/dev/null || :)
    [ -z "$utility_path" ] || ln -s "$utility_path" "$con_bin/$utility"
done
FIXTURE_REAL_LN=$(command -v ln)
FIXTURE_REAL_CURL=$(command -v curl)
export FIXTURE_REAL_LN FIXTURE_REAL_CURL
export FIXTURE_BOOTSTRAP_CURL="$tools/curl"
cat > "$con_bin/ln" <<'EOF'
#!/bin/sh
if "$FIXTURE_REAL_LN" "$@"; then exit 0; else status=$?; fi
: > "$FIXTURE_CASE/wait.$FIXTURE_ROLE"
exit "$status"
EOF
cat > "$con_bin/curl" <<'EOF'
#!/bin/sh
case "$*" in
    *https://sh.rustup.rs*) exec "$FIXTURE_BOOTSTRAP_CURL" "$@" ;;
    *) exec "$FIXTURE_REAL_CURL" "$@" ;;
esac
EOF
chmod +x "$con_bin/ln" "$con_bin/curl"
# The ln stand-in records lock contention under the case directory.
FIXTURE_CASE=$work/transaction-case FIXTURE_ROLE=transaction
export FIXTURE_CASE FIXTURE_ROLE
mkdir -p "$FIXTURE_CASE"
case "$(uname -s):$(uname -m)" in
    Darwin:arm64) target=aarch64-apple-darwin ;;
    Darwin:x86_64) target=x86_64-apple-darwin ;;
    Linux:x86_64) target=x86_64-unknown-linux-gnu ;;
    Linux:aarch64) target=aarch64-unknown-linux-gnu ;;
    *) printf '%s\n' 'error: unsupported test host' >&2; exit 1 ;;
esac
stem=cerulion-0.2.0-$target
stage=$work/$stem
mkdir -p "$stage" "$work/dist/v0.2.0" "$work/installed" "$CARGO_HOME/bin"
cp "$work/rustup-fixture" "$CARGO_HOME/bin/rustup"
cp "$script_dir/install_rust.sh" "$stage/install_rust.sh"
for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
    printf '#!/bin/sh\nprintf "new %s\\n"\n' "$binary" > "$stage/$binary"
    chmod +x "$stage/$binary"
    printf 'old %s\n' "$binary" > "$work/installed/$binary"
done
pack_archive() {
    rm -f "$work/dist/v0.2.0/$stem.tar.gz"
    tar -czf "$work/dist/v0.2.0/$stem.tar.gz" -C "$work" "$stem"
    if command -v sha256sum >/dev/null 2>&1; then
        (cd "$work/dist/v0.2.0" && sha256sum "$stem.tar.gz" > "$stem.tar.gz.sha256")
    else
        (cd "$work/dist/v0.2.0" && shasum -a 256 "$stem.tar.gz" > "$stem.tar.gz.sha256")
    fi
}
pack_archive
if FIXTURE_FAIL_INSTALL=1 PATH="$con_bin" sh "$script_dir/install.sh" --version v0.2.0 \
    --base-url "file://$work/dist" --dir "$work/installed" > "$work/transaction-fail.log" 2>&1; then
    printf '%s\n' 'error: failed Rust setup activated the installer' >&2; exit 1
fi
grep -Fq 'Rust/Cargo setup failed' "$work/transaction-fail.log"
for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
    [ "$(cat "$work/installed/$binary")" = "old $binary" ]
done
(
    unset HOME
    CERULION_INSTALL_DIR="$work/installed" PATH="$con_bin" sh "$script_dir/install.sh" \
        --version v0.2.0 --base-url "file://$work/dist"
) > "$work/transaction-pass.log" 2>&1 ||
    { cat "$work/transaction-pass.log" >&2; exit 1; }
for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
    cmp "$stage/$binary" "$work/installed/$binary"
done
grep -Fq 'Rust/Cargo 1.98.0 is ready.' "$work/transaction-pass.log"
activation=$(sed -n 's/^Add tools to PATH: //p' "$work/transaction-pass.log")
[ -n "$activation" ]
# The size the user is told about before rustup starts fetching. Provisioning
# multiplies what a first install downloads, and the archive alone gives no
# hint of it. The whole sentence is pinned, not the number: the step runs on
# every install that carries the bootstrap, including one where a usable Rust
# is already there and nothing is fetched, so the claim is a conditional one.
grep -Fq 'where the Rust it needs is not already installed this downloads about 140 MB' \
    "$work/transaction-pass.log"
(
    PATH=$con_bin
    eval "$activation"
    [ "$(command -v cerulion)" = "$work/installed/cerulion" ]
    [ "$(command -v rustup)" = "$CARGO_HOME/bin/rustup" ]
    [ "$(command -v cargo)" = "$CARGO_HOME/bin/cargo" ]
    cargo --version | grep -Fxq 'cargo 1.98.0 (fixture)'
)

# A 1.x archive pairs its own helper with rustc-version.txt, which that helper
# takes as its one argument; the installer still passes it. This stand-in for
# the old helper records what it was given.
cp "$stage/install_rust.sh" "$work/install_rust.sh.current"
printf '%s\n' 'release: 1.93.0' > "$stage/rustc-version.txt"
cat > "$stage/install_rust.sh" <<'EOF'
#!/bin/sh
set -eu
[ "$#" -eq 1 ] || { printf '%s\n' 'usage: install_rust.sh RUSTC_VERSION_FILE' >&2; exit 1; }
[ "$(cat "$1")" = 'release: 1.93.0' ] || exit 1
printf '%s\n' 'legacy helper ran with its metadata'
EOF
pack_archive
PATH="$con_bin" sh "$script_dir/install.sh" --version v0.2.0 --base-url "file://$work/dist" \
    --dir "$work/installed" > "$work/legacy.log" 2>&1 ||
    { cat "$work/legacy.log" >&2; printf '%s\n' 'error: a 1.x archive no longer installs' >&2; exit 1; }
grep -Fxq 'legacy helper ran with its metadata' "$work/legacy.log"
# The metadata without a helper is an incomplete archive, never the path for
# archives that carry no Rust setup at all.
rm "$stage/install_rust.sh"
pack_archive
if PATH="$con_bin" sh "$script_dir/install.sh" --version v0.2.0 --base-url "file://$work/dist" \
    --dir "$work/installed" > "$work/partial.log" 2>&1; then
    printf '%s\n' 'error: compiler metadata without its helper was accepted' >&2; exit 1
fi
grep -Fq 'archive is missing part of its Rust/Cargo setup' "$work/partial.log"
rm "$stage/rustc-version.txt"
cp "$work/install_rust.sh.current" "$stage/install_rust.sh"
pack_archive

# The installer on a machine with no Rust and no rustup, as the README runs
# it: none of the bootstrap's stdout reaches either stream and the toolchain
# step's stdout does. When the bootstrap fails, its whole stdout is shown
# between its error and the helper's, and the installer exits 1.
for fresh_case in pass fail; do
    fresh_root=$work/fresh-installer-$fresh_case
    mkdir -p "$fresh_root/cargo" "$fresh_root/rustup" "$fresh_root/installed"
    if [ "$fresh_case" = pass ]; then fresh_fail=0; else fresh_fail=1; fi
    if FIXTURE_FAIL_BOOTSTRAP=$fresh_fail PATH="$con_bin" CARGO_HOME="$fresh_root/cargo" \
        RUSTUP_HOME="$fresh_root/rustup" sh "$script_dir/install.sh" --version v0.2.0 \
        --base-url "file://$work/dist" --dir "$fresh_root/installed" \
        > "$fresh_root/out.log" 2> "$fresh_root/err.log"; then
        fresh_status=0
    else
        fresh_status=$?
    fi
    if [ "$fresh_case" = pass ]; then
        [ "$fresh_status" -eq 0 ] || { cat "$fresh_root"/*.log >&2; exit 1; }
        for fresh_log in out err; do
            if grep -Fx -f "$work/bootstrap-lines" "$fresh_root/$fresh_log.log" >&2; then
                printf 'error: the bootstrap stdout reached the installer %s\n' "$fresh_log" >&2; exit 1
            fi
        done
        grep -Fxq '  stable-fixture installed - rustc 1.98.0 (fixture)' "$fresh_root/out.log"
        grep -Fxq 'Rust/Cargo 1.98.0 is ready.' "$fresh_root/out.log"
        cmp "$stage/cerulion" "$fresh_root/installed/cerulion"
    else
        [ "$fresh_status" -eq 1 ] ||
            { printf 'error: a failed bootstrap made the installer exit %s, not 1\n' "$fresh_status" >&2; exit 1; }
        {
            printf '%s\n' 'error: fixture bootstrap failed'
            cat "$work/bootstrap-stdout"
            printf '%s\n' 'error: Rust/Cargo installation failed; Cerulion binaries have not been replaced' \
                'error: Rust/Cargo setup failed; Cerulion binaries have not been replaced'
        } > "$fresh_root/err.expected"
        sed -n '/^error: fixture bootstrap failed$/,$p' "$fresh_root/err.log" > "$fresh_root/err.tail"
        cmp "$fresh_root/err.expected" "$fresh_root/err.tail" ||
            { printf '%s\n' 'error: the installer hid a failed bootstrap' >&2; cat "$fresh_root/err.log" >&2; exit 1; }
        if grep -Fx -f "$work/bootstrap-lines" "$fresh_root/out.log" >&2; then
            printf '%s\n' 'error: a failed bootstrap wrote to the installer stdout' >&2; exit 1
        fi
        [ ! -e "$fresh_root/installed/cerulion" ]
    fi
done

# Real competing installers pause immediately before the fixture mutates Rust.
# A failed real hardlink reports contention, so assertions need no guessed delay.
con_pids=
con_cleanup() {
    for con_pid in $con_pids; do kill -TERM "$con_pid" 2>/dev/null || :; done
    if [ -n "${con_case:-}" ]; then
        for con_pid_file in "$con_case"/child.*; do
            [ -f "$con_pid_file" ] || continue
            kill -TERM "$(cat "$con_pid_file")" 2>/dev/null || :
        done
    fi
    sleep 0.2
    for con_pid in $con_pids; do
        kill -KILL "$con_pid" 2>/dev/null || :
        wait "$con_pid" 2>/dev/null || :
    done
    rm -rf "$work"
}
trap con_cleanup EXIT
cat > "$work/concurrent-barrier" <<'EOF'
#!/bin/sh
set -eu
printf '%s\n' "$$" > "$FIXTURE_CASE/child.$FIXTURE_ROLE"
trap 'rm -f "$FIXTURE_CASE/child.$FIXTURE_ROLE"' EXIT
trap ': > "$FIXTURE_CASE/termed.$FIXTURE_ROLE"; exit 143' TERM
printf '%s\n' "$FIXTURE_ROLE" >> "$FIXTURE_CASE/mutations"
: > "$FIXTURE_CASE/entered.$FIXTURE_ROLE"
attempt=0
while [ ! -f "$FIXTURE_CASE/release.$FIXTURE_ROLE" ]; do
    attempt=$((attempt + 1))
    [ "$attempt" -lt 400 ] || exit 81
    sleep 0.05 || :
done
EOF
con_wait_file() {
    con_attempt=0
    while [ ! -f "$1" ]; do
        if [ "$1" = "$con_case/wait.b" ] && [ -f "$con_case/entered.b" ]; then
            printf "error: competing installer mutated Rust before the holder was released\n" >&2
            exit 1
        fi
        con_attempt=$((con_attempt + 1))
        if [ "$con_attempt" -ge 300 ]; then
            printf 'error: concurrent installer did not reach %s\n' "$1" >&2
            cat "$con_case"/*.log >&2
            exit 1
        fi
        sleep 0.05
    done
}
con_spawn() {
    mkdir -p "$2" "$3"
    con_spawn_path="$con_bin"
    if [ "${6:-}" = count-ps ]; then
        con_ps_bin="$con_case/ps-bin.$1"
        con_real_ps=$(PATH="$con_bin" command -v ps)
        mkdir -p "$con_ps_bin"
        cat > "$con_ps_bin/ps" <<EOF
#!/bin/sh
printf '1\n' >> "$con_case/ps-calls.$1"
exec "$con_real_ps" "\$@"
EOF
        chmod +x "$con_ps_bin/ps"
        con_spawn_path="$con_ps_bin:$con_bin"
    fi
    PATH="$con_spawn_path" CARGO_HOME="$2" RUSTUP_HOME="$3" \
        FIXTURE_CASE="$con_case" FIXTURE_ROLE="$1" FIXTURE_BARRIER="$work/concurrent-barrier" \
        CERULION_SELF_TEST_SKIP_CHILD_PID="${5:-0}" \
        sh "$script_dir/install.sh" --version v0.2.0 --base-url "file://$work/dist" \
        --dir "$4" > "$con_case/$1.log" 2>&1 &
    con_last=$!
    con_pids="$con_pids $con_last"
}
con_join() {
    con_attempt=0
    while kill -0 "$1" 2>/dev/null; do
        con_attempt=$((con_attempt + 1))
        [ "$con_attempt" -lt 400 ] || { printf 'error: concurrent child hung\n' >&2; exit 1; }
        sleep 0.05
    done
    if wait "$1"; then con_status=0; else con_status=$?; fi
    if [ "$2" = success ]; then
        [ "$con_status" -eq 0 ] || { cat "$con_case"/*.log >&2; exit 1; }
    else
        [ "$con_status" -ne 0 ]
    fi
}
# The installer sends the processes below its child TERM and does not wait for
# them. The barrier acts on it after the sleep it is in, so it can outlive the
# installer briefly. Require the TERM marker as well as exit: the barrier
# also removes its pid file when it times out on its own.
con_wait_barrier_gone() {
    con_attempt=0
    while [ -e "$con_case/child.$1" ]; do
        con_attempt=$((con_attempt + 1))
        [ "$con_attempt" -lt 100 ] || { printf 'error: barrier %s still running\n' "$1" >&2; exit 1; }
        sleep 0.05
    done
    [ -e "$con_case/termed.$1" ] ||
        { printf 'error: barrier %s ended without receiving TERM\n' "$1" >&2; exit 1; }
}
for con_mode in same-destination fresh-shared split-cargo identical-homes cancel cancel-cargo cancel-unrecorded; do
    con_case=$work/concurrent-$con_mode
    mkdir -p "$con_case/a" "$con_case/b" "$con_case/cargo" "$con_case/rustup"
    con_rustup_a=$con_case/rustup
    con_cargo_b=$con_case/cargo con_rustup_b=$con_case/rustup con_dest_b=$con_case/b
    con_skip_pid=0
    con_count_ps=
    if [ "$con_mode" = same-destination ]; then
        con_cargo_b=$con_case/cargo-b con_rustup_b=$con_case/rustup-b con_dest_b=$con_case/a
    elif [ "$con_mode" = identical-homes ]; then
        con_rustup_a=$con_case/cargo con_rustup_b=$con_case/cargo
    elif [ "$con_mode" = cancel-cargo ]; then
        con_rustup_b=$con_case/rustup-b
    elif [ "$con_mode" = cancel-unrecorded ]; then
        # Cancel installer A before it has recorded the Rust setup child's pid.
        con_skip_pid=1
        con_count_ps=count-ps
    elif [ "$con_mode" = split-cargo ]; then
        con_cargo_b=$con_case/cargo-b
        cp "$work/rustup-fixture" "$con_bin/rustup"
        printf 'default_toolchain = "stable"\nprofile = "complete"\n' > "$con_case/rustup/settings.toml"
        cp "$con_case/rustup/settings.toml" "$con_case/settings-before"
    fi
    for con_dest in "$con_case/a" "$con_case/b"; do
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            printf 'old %s\n' "$binary" > "$con_dest/$binary"
        done
    done
    con_spawn a "$con_case/cargo" "$con_rustup_a" "$con_case/a" "$con_skip_pid" "$con_count_ps"; con_a=$con_last
    con_wait_file "$con_case/entered.a"
    con_spawn b "$con_cargo_b" "$con_rustup_b" "$con_dest_b"; con_b=$con_last
    con_wait_file "$con_case/wait.b"
    [ ! -e "$con_case/entered.b" ]
    [ "$(cat "$con_case/mutations")" = a ]
    for con_dest in "$con_case/a" "$con_case/b"; do
        for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
            [ "$(cat "$con_dest/$binary")" = "old $binary" ]
        done
    done
    if [ "$con_mode" = cancel ] || [ "$con_mode" = cancel-cargo ] || [ "$con_mode" = cancel-unrecorded ]; then
        kill -TERM "$con_b"; con_join "$con_b" failure
        [ ! -e "$con_case/entered.b" ]
        [ -f "$con_case/rustup/.cerulion-rustup-setup.lock" ]
        [ -f "$con_case/cargo/.cerulion-cargo-setup.lock" ]
        if [ "$con_mode" = cancel-cargo ]; then
            [ ! -e "$con_rustup_b/.cerulion-rustup-setup.lock" ]
        fi
        kill -0 "$con_a"
        kill -TERM "$con_a"; con_join "$con_a" failure
        if [ "$con_mode" = cancel-unrecorded ]; then
            # Recorded-pid cancellation scans ps once; launch-window discovery
            # scans ps to find direct children and again for each child tree.
            con_ps_calls=$(wc -l < "$con_case/ps-calls.a" 2>/dev/null | tr -d ' ' || printf 0)
            [ "$con_ps_calls" -ge 2 ] || {
                printf 'error: cancel-unrecorded scanned ps %s time(s); expected launch-window discovery (>= 2)\n' "$con_ps_calls" >&2
                exit 1
            }
        fi
        for con_dest in "$con_case/a" "$con_case/b"; do
            for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
                [ "$(cat "$con_dest/$binary")" = "old $binary" ]
            done
        done
    else
        : > "$con_case/release.a"; : > "$con_case/release.b"
        con_join "$con_a" success; con_join "$con_b" success
        for con_dest in "$con_case/a" "$con_dest_b"; do
            for binary in cerulion cerulion-netd cerulion-connectd cerulion-remoted cerulion-rcpd; do
                cmp "$stage/$binary" "$con_dest/$binary"
            done
            [ "$(cat "$con_dest/.cerulion-provenance.json")" = \
                '{"method":"install.sh","version":"0.2.0"}' ]
        done
        if [ "$con_mode" = same-destination ]; then
            [ "$(cat "$con_case/mutations")" = "$(printf 'a\nb')" ]
        else
            [ "$(cat "$con_case/mutations")" = a ]
        fi
    fi
    for con_leftover in "$con_case"/*/.cerulion-*; do
        case "$con_leftover" in
            */.cerulion-provenance.json)
                # A finished install leaves its marker; a cancelled one must not.
                case "$con_mode" in cancel | cancel-cargo | cancel-unrecorded) ;; *) continue ;; esac
                ;;
        esac
        [ ! -e "$con_leftover" ] || { printf 'error: leaked setup state %s\n' "$con_leftover" >&2; exit 1; }
    done
    case "$con_mode" in
        cancel | cancel-cargo | cancel-unrecorded) con_wait_barrier_gone a ;;
    esac
    for con_leftover in "$con_case"/child.*; do
        [ ! -e "$con_leftover" ] || { printf 'error: leaked setup state %s\n' "$con_leftover" >&2; exit 1; }
    done
    [ "$con_mode" != split-cargo ] || cmp "$con_case/settings-before" "$con_case/rustup/settings.toml"
    rm -f "$con_bin/rustup"
    con_pids=
done

# Refuse foreign locks without stealing or damaging them. Accelerate only the
# one-second lock retry, preserving a bounded real-process timeout check.
FIXTURE_REAL_SLEEP=$(command -v sleep)
export FIXTURE_REAL_SLEEP
rm "$con_bin/sleep"
cat > "$con_bin/sleep" <<'EOF'
#!/bin/sh
if [ "$*" = 1 ]; then exec "$FIXTURE_REAL_SLEEP" 0.01; fi
exec "$FIXTURE_REAL_SLEEP" "$@"
EOF
chmod +x "$con_bin/sleep"
for lock_home in rustup cargo; do
    for lock_kind in directory symlink stale; do
        con_case=$work/refuse-$lock_home-$lock_kind
        mkdir -p "$con_case/cargo" "$con_case/rustup"
        foreign_lock=$con_case/$lock_home/.cerulion-$lock_home-setup.lock
        case "$lock_kind" in
            directory) mkdir "$foreign_lock"; printf 'preserve\n' > "$foreign_lock/owner" ;;
            symlink) ln -s "$con_case/missing-owner" "$foreign_lock" ;;
            stale) printf '999999999\n' > "$foreign_lock" ;;
        esac
        if PATH="$con_bin" CARGO_HOME="$con_case/cargo" RUSTUP_HOME="$con_case/rustup" \
            FIXTURE_CASE="$con_case" FIXTURE_ROLE=refusal \
            sh "$script_dir/install_rust.sh" > "$con_case/refusal.log" 2>&1; then
            printf 'error: accepted foreign %s lock\n' "$lock_kind" >&2; exit 1
        fi
        case "$lock_kind" in
            directory) [ "$(cat "$foreign_lock/owner")" = preserve ] ;;
            symlink) [ "$(readlink "$foreign_lock")" = "$con_case/missing-owner" ] ;;
            stale) [ "$(cat "$foreign_lock")" = 999999999 ] ;;
        esac
        if [ "$lock_kind" = stale ]; then
            grep -Fq 'timed out waiting for Rust setup lock' "$con_case/refusal.log"
        else
            grep -Fq 'Rust setup lock is not a regular file' "$con_case/refusal.log"
        fi
        for con_leftover in "$con_case"/*/.cerulion-setup-owner.*; do
            [ ! -e "$con_leftover" ]
        done
        for con_leftover in "$con_case"/*/.cerulion-*-setup.lock; do
            [ "$con_leftover" = "$foreign_lock" ] || [ ! -e "$con_leftover" ]
        done
        [ ! -e "$con_case/cargo/bin/rustup" ]
    done
done
printf '%s\n' 'Rust/Cargo bootstrap tests passed'
