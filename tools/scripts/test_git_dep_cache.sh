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

# fill: one locked, build-free cargo call per lockfile, in its directory.
dir=$(copy fill)
mkdir "$dir/bin"
cat > "$dir/bin/cargo" <<STUB
#!/bin/sh
printf '%s %s\n' "\$(pwd -P)" "\$*" >> "$work/fill.log"
exit "\${STUB_STATUS:-0}"
STUB
chmod +x "$dir/bin/cargo"
PATH="$dir/bin:$PATH" "$dir/tools/scripts/git_dep_cache.sh" fill
[ "$(cat "$work/fill.log")" = "$dir update --locked --workspace
$dir/examples/go2 update --locked --workspace" ] || fail "fill ran: $(cat "$work/fill.log")"
STUB_STATUS=7 PATH="$dir/bin:$PATH" "$dir/tools/scripts/git_dep_cache.sh" fill && fail "a failed cargo call did not fail fill"
printf 'fill clones over both lockfiles and fails with cargo: passed\n'

"$root/tools/scripts/git_dep_cache.sh" > "$work/usage.out" 2>&1 && fail "no argument was accepted"
grep -q '^git_dep_cache: usage:' "$work/usage.out" || fail "the usage line is missing"
printf 'test_git_dep_cache: every case passed\n'
