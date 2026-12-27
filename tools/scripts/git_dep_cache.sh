#!/usr/bin/env bash
# git_dep_cache.sh: the actions/cache archive of cargo's git dependencies.
#
#   tools/scripts/git_dep_cache.sh key
#   tools/scripts/git_dep_cache.sh fill
#   tools/scripts/git_dep_cache.sh place
#
# The archive is `~/.cargo/git/db`, the bare clones cargo keeps of the
# dependencies it takes from a git repository. Cargo asks the remote only for a
# revision its clone lacks, so a job that restores the archive reaches the
# build with no request to github.com. Without it every job with no cargo cache
# of its own clones them, and fails when its runner cannot reach github.com.
#
# `key` prints `key=cargo-git-db-<digest>`, the line form `$GITHUB_OUTPUT`
# reads. The digest is the SHA-256, cut to 16 hex digits, of the git sources
# (repository and revision) of LOCKS, so a moved revision is a new key and a
# lockfile change that moves none keeps it.
#
# `fill` lets cargo clone them: `cargo update --locked --workspace` loads every
# git dependency's manifest, which clones its repository. It compiles nothing,
# downloads no crate and changes no lockfile. It runs in an empty cargo home, so
# the clones are this run's own. `fill` then looks up every pinned revision in
# them and fails when one is absent, so an archive that would send a job back to
# github.com is never saved, and copies them to the caller's cargo home.
#
# `place` runs after a restore. actions/cache stores a path relative to the
# workspace, and the hosted runner that saves the archive has `~` three levels
# above it. In a container job the workspace is elsewhere, so the clones land
# three levels above that one and not in cargo's home. `place` copies them there;
# the copy belongs to the job's user, which git requires. Where both are one
# directory, or no clone landed, it does nothing.
#
# LOCKS are the lockfiles that between them name every git source of the
# repository's lockfiles; test_git_dep_cache.sh holds that.
set -euo pipefail

LOCKS=(Cargo.lock examples/go2/Cargo.lock)

root=$(CDPATH='' cd -- "$(dirname -- "$0")/../.." && pwd)

die() {
    printf 'git_dep_cache: %s\n' "$1" >&2
    exit 1
}

sha256_text() {
    if command -v sha256sum >/dev/null 2>&1; then
        sha256sum | cut -d' ' -f1
    else
        shasum -a 256 | cut -d' ' -f1
    fi
}

# The repository URL of the source `$1`.
url_of() {
    local url=${1#git+}
    printf '%s\n' "${url%%[?#]*}"
}

# The name cargo starts a clone of the source `$1` with: the repository's own,
# in lower case.
name_of() {
    basename "$(url_of "$1")" .git | tr '[:upper:]' '[:lower:]'
}

# The git sources of LOCKS, one `git+<url>?rev=<rev>#<commit>` a line.
git_sources() {
    local lock sources
    for lock in "${LOCKS[@]}"; do
        [ -r "$root/$lock" ] || die "cannot read $lock"
    done
    sources=$(cd "$root" && sed -n 's/^source = "\(git+[^"]*\)"$/\1/p' "${LOCKS[@]}" | LC_ALL=C sort -u)
    [ -n "$sources" ] || die "no git source in ${LOCKS[*]}"
    printf '%s\n' "$sources"
}

cmd_key() {
    local sources digest
    sources=$(git_sources) || exit 1
    digest=$(printf '%s\n' "$sources" | sha256_text)
    printf 'key=cargo-git-db-%s\n' "${digest:0:16}"
}

# Whether the clone of the source `$2` in the cargo home `$1` holds the commit
# it pins. Cargo names a clone `<name_of>-<hash of the URL>`. `cmd_fill` has
# refused two URLs of one name and starts from an empty home, so every clone of
# that name is of this source.
cloned() {
    local db name
    name=$(name_of "$2")
    for db in "$1/git/db/$name"-*/; do
        if git --git-dir="$db" cat-file -e "${2##*#}^{commit}" 2>/dev/null; then
            return 0
        fi
    done
    return 1
}

cmd_fill() {
    local lock sources source shared db home=${CARGO_HOME:-$HOME/.cargo}
    sources=$(git_sources) || exit 1
    shared=$(while IFS= read -r source; do
        printf '%s %s\n' "$(name_of "$source")" "$(url_of "$source")"
    done <<<"$sources" | LC_ALL=C sort -u | cut -d' ' -f1 | uniq -d)
    [ -z "$shared" ] || die "two repositories are named $shared, and their clones cannot be told apart"
    fresh=$(mktemp -d "${TMPDIR:-/tmp}/git-dep-cache.XXXXXX")
    trap 'rm -rf "$fresh"' EXIT
    for lock in "${LOCKS[@]}"; do
        (cd "$root/$(dirname "$lock")" && CARGO_HOME="$fresh" cargo update --locked --workspace)
    done
    while IFS= read -r source; do
        cloned "$fresh" "$source" || die "cargo's clones do not hold $source"
        printf 'git_dep_cache: cloned %s\n' "$source"
    done <<<"$sources"
    # Over an older clone of the same URL, the objects of both stay.
    for db in "$fresh"/git/db/*/; do
        db=${db%/}
        mkdir -p "$home/git/db/${db##*/}"
        cp -Rf "$db/." "$home/git/db/${db##*/}/"
    done
}

cmd_place() {
    local landed home=${CARGO_HOME:-$HOME/.cargo}/git/db
    [ -n "${GITHUB_WORKSPACE:-}" ] || die "place reads GITHUB_WORKSPACE, which is not set"
    landed=$GITHUB_WORKSPACE/../../../.cargo/git/db
    if [ ! -d "$landed" ] || [ "$landed" -ef "$home" ]; then
        return 0
    fi
    mkdir -p "$home"
    cp -Rf "$landed/." "$home/"
    printf 'git_dep_cache: placed the clones in %s\n' "$home"
}

case "${1-}:$#" in
    key:1)  cmd_key ;;
    fill:1) cmd_fill ;;
    place:1) cmd_place ;;
    *)      die "usage: git_dep_cache.sh key|fill|place" ;;
esac
