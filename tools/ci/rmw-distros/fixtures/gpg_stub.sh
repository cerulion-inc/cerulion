#!/usr/bin/env bash
set -euo pipefail

reject() { echo "Unexpected gpg call: $*" >&2; exit 92; }

[[ -n "${GNUPGHOME:-}" && "$GNUPGHOME" == /*/gnupg && -d "$GNUPGHOME" ]] || reject "missing isolated GNUPGHOME"
gnupg_mode="$(ls -ld "$GNUPGHOME")"
[[ "$gnupg_mode" == drwx------* ]] || reject "unsafe GNUPGHOME mode: $gnupg_mode"

if [[ "$#" == 4 && "$1" == --batch && "$2" == --show-keys && "$3" == --with-colons && -f "$4" ]]; then
    printf '%s\n' gpg-show-keys >> "$APT_TEST_TRACE"
    case "$APT_TEST_FAULT" in
        fallback_gpg_show_fail)
            echo 'gpg: test show-keys failed' >&2
            exit 2
            ;;
        fallback_wrong_fpr)
            printf '%s\n' \
                'pub:-:4096:1:0000000000000000:1559399094:1906554294::-:::scSC::::::23::0:' \
                'fpr:::::::::0000000000000000000000000000000000000000:'
            ;;
        fallback_extra_key)
            printf '%s\n' \
                'pub:-:4096:1:F42ED6FBAB17C654:1559399094:1906554294::-:::scSC::::::23::0:' \
                'fpr:::::::::C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654:' \
                'pub:-:4096:1:1111111111111111:1559399094:1906554294::-:::scSC::::::23::0:' \
                'fpr:::::::::1111111111111111111111111111111111111111:'
            ;;
        fallback_missing_fpr)
            printf '%s\n' \
                'pub:-:4096:1:F42ED6FBAB17C654:1559399094:1906554294::-:::scSC::::::23::0:'
            ;;
        *)
            printf '%s\n' \
                'pub:-:4096:1:F42ED6FBAB17C654:1559399094:1906554294::-:::scSC::::::23::0:' \
                'fpr:::::::::C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654:' \
                'uid:-::::1559399094::E5D1A5B7B2B1C3D4::Open Robotics <info@osrfoundation.org>::::::::::0:' \
                'sub:-:4096:1:AAAAAAAAAAAAAAAA:1559399094:1906554294::::::e::::::23:' \
                'fpr:::::::::AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA:'
            ;;
    esac
elif [[ "$#" == 5 && "$1" == --batch && "$2" == --dearmor && "$3" == -o && "$4" == /*/ros-archive-keyring.gpg && -f "$5" ]]; then
    printf '%s\n' gpg-dearmor >> "$APT_TEST_TRACE"
    if [[ "$APT_TEST_FAULT" == fallback_dearmor ]]; then
        echo 'gpg: test dearmor failed' >&2
        exit 2
    fi
    printf '%s\n' 'dearmored-ros-keyring' > "$4"
else
    reject "$@"
fi
