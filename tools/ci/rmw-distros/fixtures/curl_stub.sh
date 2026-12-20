#!/usr/bin/env bash
set -euo pipefail

reject() { echo "Unexpected curl call: $*" >&2; exit 91; }

[[ "$#" == 10 &&
   "$1" == -fsSL &&
   "$2" == --retry && "$3" == 3 &&
   "$4" == --connect-timeout && "$5" == 15 &&
   "$6" == --max-time && "$7" == 60 &&
   "$8" == -o && "$9" == /*/ros.key &&
   "${10}" == "https://raw.githubusercontent.com/ros/rosdistro/master/ros.key" ]] || reject "$@"

printf '%s\n' curl >> "$APT_TEST_TRACE"
if [[ "$APT_TEST_FAULT" == fallback_curl ]]; then
    echo 'curl: (22) test download failed' >&2
    exit 22
fi

printf '%s\n' '-----BEGIN PGP PUBLIC KEY BLOCK-----' 'test-ros-key' '-----END PGP PUBLIC KEY BLOCK-----' > "$9"
