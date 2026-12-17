#!/usr/bin/env bash
# Build a Zephyr ECU from ecus/<name> into build/<name>.
#
# Usage:
#   scripts/ecu-build.sh powertrain              incremental build for native_sim
#   scripts/ecu-build.sh powertrain --pristine   delete build/powertrain first
#   scripts/ecu-build.sh powertrain -- <args>    extra west build arguments, e.g. -- -t menuconfig
#
# Needs the workspace from scripts/zephyr-setup.sh; uses its venv by itself.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

usage() { sed -n '4,7s/^# \{0,1\}//p' "$0"; }

board=native_sim
name=""
pristine=auto
extra=()
while (($# > 0)); do
    case "$1" in
    --pristine) pristine=always ;;
    -h | --help)
        usage
        exit 0
        ;;
    --)
        shift
        extra=("$@")
        break
        ;;
    -*)
        echo "ecu-build.sh: unknown option '$1'" >&2
        usage >&2
        exit 2
        ;;
    *) name="$1" ;;
    esac
    shift
done

if [[ -z "$name" || ! -f "ecus/$name/CMakeLists.txt" ]]; then
    echo "ecu-build.sh: give an ECU name, one of: $(ls ecus | grep -v README | tr '\n' ' ')" >&2
    exit 2
fi

venv="$(dirname "$(pwd)")/.venv"
if [[ ! -x "$venv/bin/west" ]]; then
    echo "ecu-build.sh: no west in $venv; run scripts/zephyr-setup.sh first" >&2
    exit 1
fi
# shellcheck source=/dev/null
source "$venv/bin/activate"

# --pristine=auto: west starts over by itself when the board or app changes.
west build -b "$board" "ecus/$name" -d "build/$name" --pristine="$pristine" "${extra[@]}"
