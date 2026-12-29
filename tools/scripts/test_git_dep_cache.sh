#!/usr/bin/env bash
# test_git_dep_cache.sh: offline self-test for git_dep_cache.sh.
#
#   tools/scripts/test_git_dep_cache.sh
#
# `key` runs over a copy of the script and of its two lockfiles, so a lockfile
# can be changed in the copy and the key compared. `fill` runs over a stub
# `cargo` that logs its directory and arguments.
#
# Exit 0 = every case held. Nonzero = the first failed case, named on stderr.
set -euo pipefail

root=$(CDPATH='' cd -- "$(dirname -- "$0")/../.." && pwd)
work=$(mktemp -d "${TMPDIR:-/tmp}/cerulion-git-dep-cache-test.XXXXXX")
work=$(CDPATH='' cd -- "$work" && pwd -P)
trap 'rm -rf "$work"' EXIT

fail() {
    printf 'test_git_dep_cache: FAIL: %s\n' "$1" >&2
    exit 1
}

# copy NAME: a fresh tree holding the script and the two lockfiles it reads.
copy() {
    local dir=$work/$1
    mkdir -p "$dir/tools/scripts" "$dir/examples/go2"
    cp "$root/tools/scripts/git_dep_cache.sh" "$dir/tools/scripts/"
    cp "$root/Cargo.lock" "$dir/Cargo.lock"
    cp "$root/examples/go2/Cargo.lock" "$dir/examples/go2/Cargo.lock"
    printf '%s' "$dir"
}

key_of() { "$1/tools/scripts/git_dep_cache.sh" key; }

base=$(copy base)
base_key=$(key_of "$base")
grep -qE '^key=cargo-git-db-[0-9a-f]{16}$' <<<"$base_key" || fail "the key line is '$base_key'"
[ "$(key_of "$base")" = "$base_key" ] || fail "two runs over the same lockfiles gave different keys"
[ "$(key_of "$root")" = "$base_key" ] || fail "the copy and the tree give different keys"
printf 'the key is one digest and is stable: passed\n'

# edit NAME FILE SED-EXPRESSION: a copy with one lockfile changed.
edit() {
    local dir
    dir=$(copy "$1")
    sed -e "$3" "$dir/$2" > "$dir/x"
    cmp -s "$dir/x" "$dir/$2" && fail "$1: the edit changed nothing in $2"
    mv "$dir/x" "$dir/$2"
    printf '%s' "$dir"
}
moved='s/^\(source = "git+.*#\)[0-9a-f]\{40\}"$/\1ffffffffffffffffffffffffffffffffffffffff"/'
[ "$(key_of "$(edit root-rev Cargo.lock "$moved")")" != "$base_key" ] || fail "a moved revision in Cargo.lock kept the key"
[ "$(key_of "$(edit go2-rev examples/go2/Cargo.lock "$moved")")" != "$base_key" ] || fail "a moved revision in examples/go2/Cargo.lock kept the key"
[ "$(key_of "$(edit version Cargo.lock 's/^version = "1\..*/version = "1.999.0"/')")" = "$base_key" ] || fail "a change to a crates.io version moved the key"
printf 'a moved revision moves the key and a moved version does not: passed\n'

# A lockfile set with no git source is refused, and so is a missing lockfile.
expect_refused() {
    local name=$1 dir=$2 want=$3 status=0
    key_of "$dir" > "$work/$name.out" 2>&1 || status=$?
    [ "$status" -ne 0 ] || fail "$name: a key was printed"
    grep -qF "$want" "$work/$name.out" || fail "$name: the refusal does not say '$want'"
}
dir=$(copy none)
for lock in Cargo.lock examples/go2/Cargo.lock; do
    grep -v '^source = "git+' "$dir/$lock" > "$dir/x" && mv "$dir/x" "$dir/$lock"
done
expect_refused none "$dir" 'no git source in'
dir=$(copy missing)
rm "$dir/examples/go2/Cargo.lock"
expect_refused missing "$dir" 'cannot read examples/go2/Cargo.lock'
printf 'no git source and a missing lockfile are refused: passed\n'

# Every git source of every tracked lockfile is in the archive.
sources() { sed -n 's/^source = "\(git+[^"]*\)"$/\1/p' "$@" | LC_ALL=C sort -u; }
tracked=()
while IFS= read -r lock; do tracked+=("$root/$lock"); done < <(git -C "$root" ls-files -- 'Cargo.lock' '**/Cargo.lock')
[ "${#tracked[@]}" -ge 2 ] || fail "git lists ${#tracked[@]} lockfile(s)"
missing=$(comm -13 <(sources "$root/Cargo.lock" "$root/examples/go2/Cargo.lock") <(sources "${tracked[@]}"))
[ -z "$missing" ] || fail "a lockfile outside LOCKS names a git source the archive lacks: $missing"
printf 'the archive covers every git source of every lockfile: passed\n'

# fill: one locked, build-free cargo call per lockfile, in its directory, and
# then every pinned revision looked up in the clone of its own repository. The
# copy's lockfiles pin each source to the commit of a local repository of its
# own, and the stub `cargo` clones the ones of its directory under the names
# cargo gives them. STUB_FAILS makes a call clone and then fail, so only its status can
# fail `fill`; STUB_CLONES_NO makes a call succeed and clone nothing; and
# STUB_SWAPS makes a call give each clone the name of another source.
export GIT_CONFIG_GLOBAL=/dev/null GIT_CONFIG_NOSYSTEM=1
commit_of() {
    git init -q "$work/repo-$1"
    git -C "$work/repo-$1" -c user.name=t -c user.email=t@example.invalid commit -q --allow-empty -m "$1"
    git -C "$work/repo-$1" rev-parse HEAD
}
iceoryx2_commit=$(commit_of iceoryx2)
re_grpc_server_commit=$(commit_of re_grpc_server)
zenoh_commit=$(commit_of zenoh)
rustdds_commit=$(commit_of rustdds)
dir=$(copy fill)
# pin LOCKFILE REPOSITORY COMMIT: every source of that repository, repinned.
pin() {
    sed -e "s/^\(source = \"git+[^\"]*\/$2?[^\"]*#\)[0-9a-f]\{40\}\"\$/\1$3\"/" "$1" > "$dir/x"
    cmp -s "$dir/x" "$1" && fail "pin: $1 names no $2"
    mv "$dir/x" "$1"
}
pin "$dir/Cargo.lock" iceoryx2 "$iceoryx2_commit"
pin "$dir/Cargo.lock" re_grpc_server "$re_grpc_server_commit"
pin "$dir/Cargo.lock" zenoh "$zenoh_commit"
pin "$dir/examples/go2/Cargo.lock" RustDDS "$rustdds_commit"
mkdir "$dir/bin"
cat > "$dir/bin/cargo" <<STUB
#!/bin/sh
printf '%s %s\n' "\$(pwd -P)" "\$*" >> "$work/fill.log"
case \$(pwd -P) in
    */examples/go2) name=go2 ;;
    *) name=root ;;
esac
case \$name in
    go2) clones=rustdds ;;
    *) clones="iceoryx2 re_grpc_server zenoh" ;;
esac
if [ "\${STUB_CLONES_NO:-}" != "\$name" ]; then
    for clone in \$clones; do
        as=\$clone
        if [ "\${STUB_SWAPS:-}" = "\$name" ]; then
            case \$clone in
                iceoryx2) as=re_grpc_server ;;
                re_grpc_server) as=zenoh ;;
                zenoh) as=iceoryx2 ;;
                *) as=other ;;
            esac
        fi
        git clone -q --bare "$work/repo-\$clone" "\$CARGO_HOME/git/db/\$as-0" || exit 9
    done
fi
[ "\${STUB_FAILS:-}" != "\$name" ] || exit 7
STUB
chmod +x "$dir/bin/cargo"
# run_fill NAME: `fill` for the cargo home `home-NAME`.
run_fill() {
    : > "$work/fill.log"
    CARGO_HOME="$work/home-$1" PATH="$dir/bin:$PATH" "$dir/tools/scripts/git_dep_cache.sh" fill > "$work/$1.out" 2>&1
}
run_fill good || fail "fill failed: $(cat "$work/good.out")"
[ "$(cat "$work/fill.log")" = "$dir update --locked --workspace
$dir/examples/go2 update --locked --workspace" ] || fail "fill ran: $(cat "$work/fill.log")"
for name in root go2; do
    status=0
    STUB_FAILS=$name run_fill "fails-$name" || status=$?
    [ "$status" -eq 7 ] || fail "a cargo call for $name that exits 7 made fill exit $status"
    STUB_CLONES_NO=$name run_fill "absent-$name" && fail "a revision of $name that cargo did not clone passed fill"
    STUB_SWAPS=$name run_fill "swapped-$name" && fail "a revision of $name in another repository's clone passed fill"
    for case in absent swapped; do
        grep -q "cargo's clones do not hold git+" "$work/$case-$name.out" || fail "$case-$name: the revision is not named"
    done
done
# The clones land in the caller's cargo home. A clone already there is not read
# as this run's own, and an older clone of the same name gains the new commits.
[ "$(cd "$work/home-good/git/db" && printf '%s ' *)" = "iceoryx2-0 re_grpc_server-0 rustdds-0 zenoh-0 " ] || fail "fill left: $(ls "$work/home-good/git/db")"
mkdir -p "$work/home-stale/git/db"
git clone -q --bare "$work/repo-rustdds" "$work/home-stale/git/db/rustdds-stale"
STUB_CLONES_NO=go2 run_fill stale && fail "a clone already in the cargo home passed for this run's own"
git init -q --bare "$work/home-stale/git/db/iceoryx2-0"
run_fill stale || fail "fill beside an older clone failed: $(cat "$work/stale.out")"
git --git-dir="$work/home-stale/git/db/iceoryx2-0" cat-file -e "$iceoryx2_commit^{commit}" || fail "an older clone did not gain the pinned commit"
run_fill stale || fail "a second fill over the same cargo home failed: $(cat "$work/stale.out")"
[ "$(cd "$work/home-stale/git/db" && printf '%s ' *)" = "iceoryx2-0 re_grpc_server-0 rustdds-0 rustdds-stale zenoh-0 " ] || fail "fill beside an older clone left: $(ls "$work/home-stale/git/db")"
printf 'an older clone is not taken for this run'"'"'s own: passed\n'

# Two repositories of one name: refused before cargo runs.
cp "$dir/Cargo.lock" "$work/Cargo.lock.pinned"
sed -e 's|^\(source = "git+https://github.com/\)[^/]*/re_grpc_server|\1another-owner/ICEORYX2|' "$work/Cargo.lock.pinned" > "$dir/Cargo.lock"
cmp -s "$dir/Cargo.lock" "$work/Cargo.lock.pinned" && fail "same-name: the edit changed nothing"
run_fill same-name && fail "two repositories of one name passed fill"
grep -q 'two repositories are named iceoryx2' "$work/same-name.out" || fail "same-name: $(cat "$work/same-name.out")"
[ ! -s "$work/fill.log" ] || fail "same-name: cargo ran"
cp "$work/Cargo.lock.pinned" "$dir/Cargo.lock"
printf 'two repositories of one name are refused: passed\n'
printf 'fill clones over both lockfiles and fails with either call or an absent revision: passed\n'

# place: over the folders of a container job, where the clones landed three
# levels above the workspace, and over those of a hosted runner, where that is
# cargo's home itself.
# place NAME WORKSPACE HOME
place() {
    env -u CARGO_HOME GITHUB_WORKSPACE="$work/$1/$2" HOME="$work/$1/$3" "$root/tools/scripts/git_dep_cache.sh" place > "$work/$1.out"
}
mkdir -p "$work/container/__w/repo/repo" "$work/container/github/home" "$work/container/.cargo/git/db"
git clone -q --bare "$work/repo-iceoryx2" "$work/container/.cargo/git/db/iceoryx2-0"
place container __w/repo/repo github/home
git --git-dir="$work/container/github/home/.cargo/git/db/iceoryx2-0" cat-file -e "$iceoryx2_commit^{commit}" || fail "place did not bring the clone to cargo's home"
grep -q 'placed the clones in' "$work/container.out" || fail "place said: $(cat "$work/container.out")"
place container __w/repo/repo github/home || fail "a second place over the same home failed"
mkdir -p "$work/hosted/runner/work/repo/repo" "$work/hosted/runner/.cargo/git/db"
git clone -q --bare "$work/repo-iceoryx2" "$work/hosted/runner/.cargo/git/db/iceoryx2-0"
place hosted runner/work/repo/repo runner
[ ! -s "$work/hosted.out" ] || fail "place copied a directory onto itself: $(cat "$work/hosted.out")"
mkdir -p "$work/miss/__w/repo/repo" "$work/miss/github/home"
place miss __w/repo/repo github/home
[ ! -e "$work/miss/github/home/.cargo" ] || fail "place made a cargo home with no clone to put there"
printf 'place brings the clones of a container job to cargo'"'"'s home: passed\n'

"$root/tools/scripts/git_dep_cache.sh" > "$work/usage.out" 2>&1 && fail "no argument was accepted"
grep -q '^git_dep_cache: usage:' "$work/usage.out" || fail "the usage line is missing"
printf 'test_git_dep_cache: every case passed\n'
