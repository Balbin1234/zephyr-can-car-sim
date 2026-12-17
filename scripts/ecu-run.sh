#!/usr/bin/env bash
# Build a Zephyr ECU (incrementally) and run it on native_sim: a normal
# Linux process that talks to vcan0. Ctrl+C stops it.
#
# Usage:
#   scripts/ecu-run.sh powertrain                  build if needed, then run
#   scripts/ecu-run.sh powertrain --no-build       run the existing build
#   scripts/ecu-run.sh powertrain -- <args>        pass <args> to zephyr.exe, e.g.
#                                                  -- --can-if=vcan1   or   -- --help
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

usage() { sed -n '5,9s/^# \{0,1\}//p' "$0"; }

name=""
build=true
args=()
while (($# > 0)); do
    case "$1" in
    --no-build) build=false ;;
    -h | --help)
        usage
        exit 0
        ;;
    --)
        shift
        args=("$@")
        break
        ;;
    -*)
        echo "ecu-run.sh: unknown option '$1' (use -- to pass arguments to zephyr.exe)" >&2
        usage >&2
        exit 2
        ;;
    *) name="$1" ;;
    esac
    shift
done

if [[ -z "$name" ]]; then
    usage >&2
    exit 2
fi

if [[ "$build" == true ]]; then
    scripts/ecu-build.sh "$name"
fi

binary="build/$name/zephyr/zephyr.exe"
if [[ ! -x "$binary" ]]; then
    echo "ecu-run.sh: $binary not found; run scripts/ecu-build.sh $name first" >&2
    exit 1
fi

exec "$binary" "${args[@]}"
