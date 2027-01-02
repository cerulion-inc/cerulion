#!/usr/bin/env bash

set -euo pipefail

cd "$(dirname "$0")/../.."

DEFAULT_PACKAGE=cerulion_core
DEFAULT_SHARD_COUNT=4

PINNED_TEST=macro_compile_fail_test
PINNED_SHARD=2
PINNED_PACKAGE=cerulion_core

die() {
    printf 'ci_test_shard: %s\n' "$1" >&2
    exit 2
}

require_index() {
    _what=$1; _val=$2
    case "$_val" in
        ''|*[!0-9]*) die "$_what must be a non-negative decimal integer (got '$_val')" ;;
        0) ;;
        0*) _bare="${_val#"${_val%%[!0]*}"}"
            die "$_what must not have a leading zero (got '$_val') — write it as ${_bare:-0}" ;;
    esac
}

usage() {
    cat >&2 <<'USAGE'
Usage:
  ci_test_shard.sh <package> <index> <count> [package_dir] [--with <extra>]...
  ci_test_shard.sh --list <package> <index> <count> [package_dir] [--with <extra>]...
  ci_test_shard.sh --check [package] [count] [package_dir]
  ci_test_shard.sh --selected <package>
  ci_test_shard.sh --help

Run one nextest shard or print its arguments with --list.
Use --check to verify a partition, or --selected to check CI_SELECTED_PACKAGES.
Shard indices start at zero. Use --with to add integration tests from another
package to a nonzero shard. CI runs 8 core shards on Linux and 9 on macOS.
The standalone --check defaults to 4 shards. The macro UI suite runs separately.
The macro_compile_fail_test binary stays at PINNED_SHARD % count.
See docs/internals/core-testing.md for fixture builds and serial fences.

CI_TEST_SHARD_PROFILE selects the nextest profile (default: ci).
CI_TEST_SHARD_EXTRA appends nextest arguments; CI_TEST_SHARD_NO_LIB=1 omits unit tests.
USAGE
    exit 2
}

enumerate() {
    _dir=$1
    [ -d "$_dir/tests" ] || die "$_dir/tests does not exist: pass the package DIRECTORY after the shard count if it differs from the package name"
    find "$_dir/tests" -maxdepth 1 -type f -name '*.rs' -print \
        | sed -e 's|.*/||' -e 's|\.rs$||' \
        | LC_ALL=C sort
}

shard_members() {
    _dir=$1; _index=$2; _count=$3
    enumerate "$_dir" | awk \
        -v idx="$_index" -v cnt="$_count" \
        -v pin="$PINNED_TEST" -v pinshard="$((PINNED_SHARD % _count))" '
        $0 == pin { pinned = $0; next }
        (pos++ % cnt) == idx { print }
        END { if (pinned != "" && idx == pinshard) print pinned }
    '
}

shard_args() {
    _pkg=$1; _dir=$2; _index=$3; _count=$4
    printf -- '-p\n%s\n' "$_pkg"
    if [ "$_index" -eq 0 ] && [ "${CI_TEST_SHARD_NO_LIB:-0}" != "1" ]; then
        printf -- '--lib\n'
    fi
    shard_members "$_dir" "$_index" "$_count" | while IFS= read -r t; do
        [ -n "$t" ] || continue
        printf -- '--test\n%s\n' "$t"
    done
}

shard_filterset_terms() {
    _pkg=$1; _dir=$2; _index=$3; _count=$4
    if [ "$_index" -eq 0 ] && [ "${CI_TEST_SHARD_NO_LIB:-0}" != "1" ]; then
        printf -- 'kind(lib)\n'
    fi
    shard_members "$_dir" "$_index" "$_count" | while IFS= read -r t; do
        [ -n "$t" ] || continue
        printf -- 'binary(=%s)\n' "$t"
    done
}

selection_holds() {
    case "$2" in
        "") return 0 ;;
        \[*\]) ;;
        *) return 0 ;;
    esac
    _sel_inner=${2#\[}
    _sel_inner=${_sel_inner%\]}
    _sel_found=1
    _sel_rest=$_sel_inner
    while [ -n "$_sel_rest" ]; do
        _sel_tok=${_sel_rest%%,*}
        case "$_sel_rest" in
            *,*) _sel_rest=${_sel_rest#*,} ;;
            *)   _sel_rest= ;;
        esac
        while :; do
            case "$_sel_tok" in
                " "*)  _sel_tok=${_sel_tok# } ;;
                *" ")  _sel_tok=${_sel_tok% } ;;
                *)     break ;;
            esac
        done
        case "$_sel_tok" in
            '"'*'"') ;;
            *) return 0 ;;
        esac
        _sel_name=${_sel_tok#\"}
        _sel_name=${_sel_name%\"}
        case "$_sel_name" in
            ''|*'"'*) return 0 ;;
        esac
        [ "$_sel_name" != "$1" ] || _sel_found=0
    done
    return "$_sel_found"
}

shard_riders() {
    _riders=
    for _rider in $1 $2; do
        if selection_holds "$_rider" "$3"; then
            _riders="${_riders:+$_riders }$_rider"
        fi
    done
    printf '%s\n' "$_riders"
}

package_dir_of() {
    _hits=$(find crates -maxdepth 4 -name Cargo.toml -not -path '*/target/*' -print | LC_ALL=C sort | while IFS= read -r _manifest; do
        if awk -v want="$1" '
            /^\[/ { inpkg = ($0 == "[package]"); next }
            inpkg && /^name[ \t]*=/ {
                v = $0; sub(/^name[ \t]*=[ \t]*"/, "", v); sub(/".*$/, "", v)
                found = (v == want); exit
            }
            END { exit found ? 0 : 1 }' "$_manifest"; then
            dirname "$_manifest"
        fi
    done)
    _nhits=$(printf '%s\n' "$_hits" | grep -c . || true)
    [ "$_nhits" -eq 1 ] || die "--with $1: $_nhits manifests under crates/ name that package, not exactly one${_hits:+ ($_hits)}"
    printf '%s\n' "$_hits"
}

check_extra() {
    _unit=$(grep -rlE -e '#\[([A-Za-z_][A-Za-z0-9_]*::)*test[](]' -e '#\[(test_case|rstest)' -- "$2/src" 2>/dev/null | LC_ALL=C sort | head -n 1 || true)
    [ -z "$_unit" ] || die "--with $1: $_unit holds a unit test, which this invocation cannot run (move it to $2/tests/)"
    _tab=$(printf '\t')
    _doc=$(grep -rlE -e '^[[:space:]]*//[/!].*(```|~~~)' -e "^[[:space:]]*//[/!]( {5}| *$_tab)" -e '#!?\[doc' -e '/\*[*!]' -- "$2/src" 2>/dev/null | LC_ALL=C sort | head -n 1 || true)
    [ -z "$_doc" ] || die "--with $1: $_doc holds a doc comment code block or a doc attribute, and nextest runs no doctest"
    grep -q '^\[\[test\]\]' "$2/Cargo.toml" \
        && die "--with $1: $2/Cargo.toml declares a [[test]] target, which the tests/*.rs list does not name"
    _nested=$(find "$2/tests" -mindepth 2 -maxdepth 2 -name main.rs -print 2>/dev/null | LC_ALL=C sort | head -n 1 || true)
    [ -z "$_nested" ] || die "--with $1: $_nested is a test target the tests/*.rs list does not name"
    _target=$(awk '
        function close_table() { if (table == "[[bin]]" && !off && !why) why = "a [[bin]] lacks `test = false`, so its tests would run only under --bins" }
        /^[ \t]*\[/ { close_table(); table = $0; sub(/^[ \t]+/, "", table); sub(/[ \t]*#.*$/, "", table); sub(/[ \t]+$/, "", table); off = 0; next }
        table == "[[bin]]" && /^[ \t]*test[ \t]*=[ \t]*false/ { off = 1 }
        (table == "[[example]]" || table == "[[bench]]") && /^[ \t]*test[ \t]*=[ \t]*true/ && !why { why = "a " table " has `test = true`, which the tests/*.rs list does not name" }
        table == "[lib]" && /^[ \t]*path[ \t]*=/ && !/^[ \t]*path[ \t]*=[ \t]*["\047](\.\/)?src\// && !why { why = "its [lib] path is outside src/, where the unit test scan does not look" }
        END { close_table(); print why }' "$2/Cargo.toml")
    [ -z "$_target" ] || die "--with $1: in $2/Cargo.toml, $_target"
    [ -d "$2/tests" ] || die "--with $1: $2/tests does not exist, so it would add nothing to the shard"
    _xtests=$(enumerate "$2")
    [ -n "$_xtests" ] || die "--with $1: $2/tests holds no *.rs files, so it would add nothing to the shard"
    while IFS= read -r _xt; do
        if grep -qxF -- "$_xt" <<<"$ALL_TESTS"; then
            die "--with $1: tests/$_xt.rs shares its name with $PKG_DIR/tests/$_xt.rs, and --test $_xt would run both"
        fi
    done <<<"$_xtests"
}

SELECTION_CASES='
cerulion_core|["cerulion_core"]|yes
cerulion_core|["cerulion_bag","cerulion_core"]|yes
cerulion_core|["cerulion_bag"]|no
cerulion_core|[]|no
cerulion_core||yes
cerulion_core|all|yes
cerulion_core|not json|yes
cerulion_core|[cerulion_bag]|yes
cerulion_core|[cerulion_core]|yes
cerulion_core|["cerulion_bag]|yes
cerulion_core|[cerulion_bag,"cerulion_core"]|yes
cerulion_core|[""]|yes
cerulion_core|["cerulion_bag", "cerulion_viz"]|no
cerulion_core|["cerulion_bag", "cerulion_core"]|yes
cerulion_viz|["cerulion_viz"]|yes
cerulion_viz|["cerulion_vizd"]|no
cerulion_vizd|["cerulion_viz"]|no
cerulion-wire|["cerulion-wire"]|yes
'

SHARD_SELECTION_CASES='
cerulion_core node_macro_ui|["cerulion_core"]|cerulion_core
cerulion_core node_macro_ui|["node_macro_ui"]|node_macro_ui
cerulion_core node_macro_ui|["cerulion_core","node_macro_ui"]|cerulion_core node_macro_ui
cerulion_core node_macro_ui|["cerulion_bag"]|-
cerulion_core node_macro_ui|[]|-
cerulion_core node_macro_ui||cerulion_core node_macro_ui
cerulion_core node_macro_ui|all|cerulion_core node_macro_ui
cerulion_core node_macro_ui|[node_macro_ui]|cerulion_core node_macro_ui
cerulion_core|["node_macro_ui"]|-
cerulion_core cerulion_viz|["cerulion_vizd"]|-
cerulion_core node_macro_ui cerulion_viz|["cerulion_viz","node_macro_ui"]|node_macro_ui cerulion_viz
cerulion_core node_macro_ui test_node_macro_cdylib|["test_node_macro_cdylib"]|test_node_macro_cdylib
cerulion_core node_macro_ui test_node_macro_cdylib|["test_node_macro_cdylib","node_macro_ui"]|node_macro_ui test_node_macro_cdylib
cerulion_core node_macro_ui test_node_macro_cdylib|["cerulion_core","test_node_macro_cdylib"]|cerulion_core test_node_macro_cdylib
cerulion_core node_macro_ui test_node_macro_cdylib|[]|-
'

check_selection() {
    _fails=0
    while IFS= read -r _row; do
        [ -n "$_row" ] || continue
        _pkg=${_row%%|*}
        _rest=${_row#*|}
        _sel=${_rest%|*}
        _want=${_rest##*|}
        if selection_holds "$_pkg" "$_sel"; then _got=yes; else _got=no; fi
        if [ "$_got" != "$_want" ]; then
            printf 'VIOLATION: selection_holds %s "%s" -> %s, wanted %s\n' \
                "$_pkg" "$_sel" "$_got" "$_want" >&2
            _fails=$((_fails + 1))
        fi
    done <<< "$SELECTION_CASES"
    while IFS= read -r _row; do
        [ -n "$_row" ] || continue
        _pkgs=${_row%%|*}
        _rest=${_row#*|}
        _sel=${_rest%|*}
        _want=${_rest##*|}
        _got=$(shard_riders "${_pkgs%% *}" "$(printf '%s' "$_pkgs" | sed 's/^[^ ]*//')" "$_sel")
        if [ "${_got:--}" != "$_want" ]; then
            printf 'VIOLATION: shard_riders "%s" "%s" -> %s, wanted %s\n' \
                "$_pkgs" "$_sel" "${_got:--}" "$_want" >&2
            _fails=$((_fails + 1))
        fi
    done <<< "$SHARD_SELECTION_CASES"
    [ "$_fails" -eq 0 ] || exit 1
    printf 'ci_test_shard --check: OK, the selection reader agrees with its hand tables.\n'
}

do_check() {
    _pkg=${1:-$DEFAULT_PACKAGE}
    _count=${2:-$DEFAULT_SHARD_COUNT}
    _dir=${3:-crates/$_pkg}

    require_index "shard count" "$_count"
    [ "$_count" -ge 1 ] || die "shard count must be >= 1 (got '$_count')"

    _all=$(enumerate "$_dir")
    _total=$(printf '%s\n' "$_all" | grep -c . || true)
    [ "$_total" -gt 0 ] || die "$_dir/tests holds no *.rs files — nothing to shard"

    _union=""
    _sum=0
    _i=0
    while [ "$_i" -lt "$_count" ]; do
        _members=$(shard_members "$_dir" "$_i" "$_count")
        _n=$(printf '%s\n' "$_members" | grep -c . || true)
        _sum=$((_sum + _n))
        printf 'shard %d/%d: %d test file(s)\n' "$_i" "$_count" "$_n"
        _union="$_union
$_members"
        _i=$((_i + 1))
    done

    if [ "$_sum" -ne "$_total" ]; then
        printf 'VIOLATION: shard sizes sum to %d but %s/tests holds %d file(s).\n' "$_sum" "$_dir" "$_total" >&2
        printf 'The partition is not disjoint-and-total. Fix shard_members() in %s.\n' "$0" >&2
        exit 1
    fi

    _got=$(printf '%s\n' "$_union" | grep . | LC_ALL=C sort -u)
    if [ "$_got" != "$_all" ]; then
        printf 'VIOLATION: the union of the shards is not %s/tests.\n' "$_dir" >&2
        printf 'Missing from the shards (these would run in NO job):\n' >&2
        printf '%s\n' "$_all" | LC_ALL=C comm -23 - <(printf '%s\n' "$_got") >&2 || true
        printf 'Fix shard_members() in %s.\n' "$0" >&2
        exit 1
    fi

    if grep -qx -- "$PINNED_TEST" <<<"$_all"; then
        _pin_shard=$((PINNED_SHARD % _count))
        _pin_found=$(shard_members "$_dir" "$_pin_shard" "$_count" | grep -cx "$PINNED_TEST" || true)
        if [ "$_pin_found" -ne 1 ]; then
            printf 'VIOLATION: %s is pinned to shard %d/%d but is not in it.\n' \
                "$PINNED_TEST" "$_pin_shard" "$_count" >&2
            printf 'The workflow package map in .github/workflows/ci.yml is balanced around\n' >&2
            printf 'the other files staying where the pin leaves them. Fix shard_members() in %s.\n' "$0" >&2
            exit 1
        fi
        printf 'pinned: %s -> shard %d/%d (the one routing exception)\n' \
            "$PINNED_TEST" "$_pin_shard" "$_count"
    elif [ "$_pkg" = "$PINNED_PACKAGE" ]; then
        printf 'VIOLATION: %s pins %s, but %s/tests holds no such file.\n' \
            "$PINNED_PACKAGE" "$PINNED_TEST" "$_dir" >&2
        printf 'The pin is now describing nothing, and the file positions the workflow\n' >&2
        printf 'package map is balanced against no longer hold.\n' >&2
        printf 'Fix ONE of:\n' >&2
        printf '  * restore %s/tests/%s.rs (it was renamed or deleted), or\n' "$_dir" "$PINNED_TEST" >&2
        printf '  * update PINNED_TEST in %s to the new name AND re-check the package\n' "$0" >&2
        printf '    map in .github/workflows/ci.yml still matches shard %d.\n' "$PINNED_SHARD" >&2
        exit 1
    fi

    printf 'ci_test_shard --check: OK — %d test file(s) partitioned across %d shard(s) of %s, total and disjoint.\n' \
        "$_total" "$_count" "$_pkg"

    check_selection
}

[ $# -ge 1 ] || usage

MODE=run
case "${1:-}" in
    --check) shift; do_check "${1:-}" "${2:-}" "${3:-}"; exit 0 ;;
    --list)  shift; MODE=list ;;
    --selected)
        shift
        [ $# -ge 1 ] || usage
        if selection_holds "$1" "${CI_SELECTED_PACKAGES:-}"; then
            printf 'selection: %s rides the selection (selected: %s)\n' \
                "$1" "${CI_SELECTED_PACKAGES:-}"
            exit 0
        fi
        printf 'selection: %s is not in the selection (selected: %s)\n' \
            "$1" "${CI_SELECTED_PACKAGES:-}"
        exit 1
        ;;
    -h|--help) usage ;;
    -*) die "unknown option '$1' (expected --check, --list, --selected or a package name)" ;;
esac

[ $# -ge 3 ] || usage
PACKAGE=$1
INDEX=$2
COUNT=$3
shift 3
PKG_DIR=
EXTRAS=
while [ $# -gt 0 ]; do
    case "$1" in
        --with)
            [ $# -ge 2 ] || die "--with needs a package name"
            case "$2" in
                ''|-*|*[!A-Za-z0-9_-]*) die "--with needs a package name (got '$2')" ;;
            esac
            [ "$2" != "$PACKAGE" ] || die "--with $2 names the shard's own package"
            case " $EXTRAS " in
                *" $2 "*) die "--with $2 is given twice" ;;
            esac
            EXTRAS="${EXTRAS:+$EXTRAS }$2"
            shift 2
            ;;
        -*) die "unknown option '$1' after the shard arguments (expected --with <package>)" ;;
        *)
            [ -z "$PKG_DIR" ] || die "a second package directory '$1' (the first is '$PKG_DIR')"
            PKG_DIR=$1
            shift
            ;;
    esac
done
PKG_DIR=${PKG_DIR:-crates/$PACKAGE}

require_index "shard index" "$INDEX"
require_index "shard count" "$COUNT"
[ "$COUNT" -ge 1 ] || die "shard count must be >= 1 (got '$COUNT')"
[ "$INDEX" -lt "$COUNT" ] || die "shard index $INDEX is out of range for $COUNT shard(s)"
[ "$INDEX" -ne 0 ] || [ -z "$EXTRAS" ] \
    || die "--with on shard 0: that shard carries --lib, and cargo would hand it to every --with package too"

RIDERS=$(shard_riders "$PACKAGE" "$EXTRAS" "${CI_SELECTED_PACKAGES:-}")
for _left in $PACKAGE $EXTRAS; do
    case " $RIDERS " in
        *" $_left "*) continue ;;
    esac
    if [ "$_left" = "$PACKAGE" ]; then
        _line="selection: skipped $PACKAGE shard $INDEX (selected: ${CI_SELECTED_PACKAGES:-})"
    else
        _line="selection: skipped $_left beside $PACKAGE shard $INDEX (selected: ${CI_SELECTED_PACKAGES:-})"
    fi
    if [ "$MODE" = list ]; then
        printf '%s\n' "$_line" >&2
    else
        printf '%s\n' "$_line"
    fi
done
[ -n "$RIDERS" ] || exit 0
rides() {
    case " $RIDERS " in
        *" $1 "*) return 0 ;;
    esac
    return 1
}

ALL_TESTS=$(enumerate "$PKG_DIR")
TOTAL_TESTS=$(printf '%s\n' "$ALL_TESTS" | grep -c . || true)
[ "$TOTAL_TESTS" -gt 0 ] \
    || die "$PKG_DIR/tests holds no *.rs files, so there is nothing to shard (pass the package DIRECTORY after the shard count if it differs from the package name)"

EXTRA_PAIRS=
for _extra in $EXTRAS; do
    _extra_dir=$(package_dir_of "$_extra")
    check_extra "$_extra" "$_extra_dir"
    EXTRA_PAIRS="${EXTRA_PAIRS:+$EXTRA_PAIRS }$_extra:$_extra_dir"
done

ARCHIVE=${CI_TEST_SHARD_ARCHIVE:-}
if [ -n "$ARCHIVE" ]; then
    [ -f "$ARCHIVE" ] || die "CI_TEST_SHARD_ARCHIVE points at '$ARCHIVE', which does not exist.
The archive-resolution step must run before this one (it either copies the
pool's local archive or downloads the artifact), and it must fail rather than
leave this variable set."
    _want_rustc=${CI_TEST_SHARD_ARCHIVE_RUSTC:-}
    if [ -n "$_want_rustc" ]; then
        _have_rustc=$(rustc -V 2>/dev/null || echo "rustc: not found")
        [ "$_want_rustc" = "$_have_rustc" ] || die "toolchain DRIFT between the archive job and this shard:
  archive built with: $_want_rustc
  this shard runs:    $_have_rustc
Running one compiler's test binaries under another is not a supported
configuration, and silently rebuilding would defeat the build-once job. Pin both
jobs to the same toolchain."
    fi
    _want_debug=${CI_TEST_SHARD_ARCHIVE_PROFILE_DEBUG:-}
    _have_debug=${CARGO_PROFILE_DEV_DEBUG:-}
    [ "$_want_debug" = "$_have_debug" ] || die "CARGO_PROFILE_DEV_DEBUG DRIFT between the archive job and this shard:
  archive: '$_want_debug'
  shard:   '$_have_debug'
Both jobs must carry the SAME value, or they are not talking about the same
artifacts."
fi

RUNNING=
set --
OLDIFS=$IFS
IFS='
'
if [ -n "$ARCHIVE" ]; then
    set -- --archive-file "$ARCHIVE" --workspace-remap "$PWD"
    if [ -n "${CI_TEST_SHARD_EXTRACT_DIR:-}" ]; then
        mkdir -p "$CI_TEST_SHARD_EXTRACT_DIR"
        set -- "$@" --extract-to "$CI_TEST_SHARD_EXTRACT_DIR" --extract-overwrite
    fi
    _empty_argc=$#
    _clauses=""
    _nclauses=0
    _filter=""
    if rides "$PACKAGE"; then
        for term in $(shard_filterset_terms "$PACKAGE" "$PKG_DIR" "$INDEX" "$COUNT"); do
            if [ -z "$_filter" ]; then
                _filter="$term"
            else
                _filter="$_filter + $term"
            fi
        done
    fi
    if [ -n "$_filter" ]; then
        _clauses="package($PACKAGE) and ($_filter)"
        _nclauses=1
        RUNNING=$PACKAGE
    fi
    IFS=$OLDIFS
    for _pair in $EXTRA_PAIRS; do
        rides "${_pair%%:*}" || continue
        RUNNING="${RUNNING:+$RUNNING }${_pair%%:*}"
        _filter=""
        for t in $(enumerate "${_pair#*:}"); do
            _filter="${_filter:+$_filter + }binary(=$t)"
        done
        if [ "$_nclauses" -eq 0 ]; then
            _clauses="package(${_pair%%:*}) and ($_filter)"
        elif [ "$_nclauses" -eq 1 ]; then
            _clauses="($_clauses) or (package(${_pair%%:*}) and ($_filter))"
        else
            _clauses="$_clauses or (package(${_pair%%:*}) and ($_filter))"
        fi
        _nclauses=$((_nclauses + 1))
    done
    IFS='
'
    if [ -n "$_clauses" ]; then
        set -- "$@" -E "$_clauses"
    fi
else
    _empty_argc=0
    if rides "$PACKAGE"; then
        _own=$(shard_args "$PACKAGE" "$PKG_DIR" "$INDEX" "$COUNT")
        if [ "$(printf '%s\n' "$_own" | grep -c .)" -gt 2 ]; then
            for a in $_own; do
                set -- "$@" "$a"
            done
            RUNNING=$PACKAGE
        fi
    fi
    IFS=$OLDIFS
    for _pair in $EXTRA_PAIRS; do
        rides "${_pair%%:*}" || continue
        RUNNING="${RUNNING:+$RUNNING }${_pair%%:*}"
        set -- "$@" -p "${_pair%%:*}"
        for t in $(enumerate "${_pair#*:}"); do
            set -- "$@" --test "$t"
        done
    done
    IFS='
'
fi
IFS=$OLDIFS

if [ "$MODE" = list ]; then
    printf '%s\n' "$@"
    exit 0
fi

if [ $# -eq "$_empty_argc" ]; then
    printf 'ci_test_shard: shard %s/%s of %s is EMPTY (fewer test files than shards) — nothing to run.\n' \
        "$INDEX" "$COUNT" "$PACKAGE"
    exit 0
fi

if [ -n "$EXTRAS" ]; then
    case " $RUNNING " in
        *" $PACKAGE "*) ;;
        *)
            rides "$PACKAGE" && printf 'ci_test_shard: shard %s/%s of %s holds none of its files (fewer test files than shards)\n' \
                "$INDEX" "$COUNT" "$PACKAGE"
            ;;
    esac
    printf 'ci_test_shard: shard %s/%s of %s, running %s\n' "$INDEX" "$COUNT" "$PACKAGE" "$RUNNING"
else
    printf 'ci_test_shard: shard %s/%s of %s\n' "$INDEX" "$COUNT" "$PACKAGE"
fi

command -v cargo-nextest >/dev/null 2>&1 || die \
    "cargo-nextest is not installed — this shard runs under nextest now.
Install the pinned version with:  ./tools/scripts/install_nextest.sh
(see .config/nextest.toml for the serial fence it applies)"
set -x
# shellcheck disable=SC2086
exec cargo nextest run --profile "${CI_TEST_SHARD_PROFILE:-ci}" "$@" ${CI_TEST_SHARD_EXTRA:-}
