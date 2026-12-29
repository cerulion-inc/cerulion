#!/bin/sh
# render_humble_rmw_readme.sh: write the README that ships inside a Humble rmw
# archive, or check that docs/install.md carries the same steps.
#
# The one source is docs/humble-rmw-archive.md. It writes @VERSION@ where the
# release version goes. The README in the archive gets the real version.
# docs/install.md repeats the source, one heading level deeper, from the line after
# "<!-- humble-rmw-archive:start -->" to the line before
# "<!-- humble-rmw-archive:end -->", with <version> in place of @VERSION@.
#
# Usage:
#   render_humble_rmw_readme.sh VERSION OUT_FILE
#   render_humble_rmw_readme.sh --check
set -eu

die() {
    printf 'render_humble_rmw_readme: %s\n' "$*" >&2
    exit 1
}

script_dir=$(CDPATH='' cd "$(dirname "$0")" && pwd)
root=$(CDPATH='' cd "$script_dir/../.." && pwd)
source_doc="$root/docs/humble-rmw-archive.md"
install_doc="$root/docs/install.md"
[ -f "$source_doc" ] || die "missing $source_doc"

if [ "${1:-}" = "--check" ]; then
    [ "$#" -eq 1 ] || die "usage: $0 --check"
    [ -f "$install_doc" ] || die "missing $install_doc"
    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' EXIT
    # docs/install.md nests the text one heading level deeper.
    sed 's/@VERSION@/<version>/g; s/^#\{1,5\} /#&/' "$source_doc" > "$tmp/want"
    awk '
        $0 == "<!-- humble-rmw-archive:end -->" { inside = 0; ends++ }
        inside { print }
        $0 == "<!-- humble-rmw-archive:start -->" { inside = 1; starts++ }
        END { if (starts != 1 || ends != 1) exit 3 }
    ' "$install_doc" > "$tmp/got" ||
        die "docs/install.md needs exactly one humble-rmw-archive:start and one humble-rmw-archive:end marker"
    if ! diff -u "$tmp/want" "$tmp/got"; then
        die "the Humble section of docs/install.md differs from docs/humble-rmw-archive.md"
    fi
    printf 'docs/install.md matches docs/humble-rmw-archive.md\n'
    exit 0
fi

[ "$#" -eq 2 ] || die "usage: $0 VERSION OUT_FILE | $0 --check"
version=$1
case "$version" in
    '' | *[!0-9A-Za-z.+-]*) die "VERSION must be a release version such as 2.3.0, got '$version'" ;;
esac
sed "s/@VERSION@/$version/g" "$source_doc" > "$2"
if grep -q '@VERSION@' "$2"; then
    die "$2 still holds @VERSION@"
fi
