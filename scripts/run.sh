#!/usr/bin/env bash
# Build the simulator (incrementally) and run it from the repo root.
#
# Usage:
#   scripts/run.sh                  build if anything changed, then run
#   scripts/run.sh --release        same, switching to a Release build
#   scripts/run.sh --debug          same, switching to a Debug build
#   scripts/run.sh --no-build       run the existing binary without building
#   scripts/run.sh -- <args...>     pass <args> on to car_sim
set -euo pipefail

# Repo root = the parent of this script's folder, so this works from any directory.
cd "$(dirname "${BASH_SOURCE[0]}")/.."

binary=build/sim/car_sim
build=true
build_args=()
app_args=()

usage() { sed -n '4,9s/^# \{0,1\}//p' "$0"; }

while (($# > 0)); do
    case "$1" in
    --release | --debug | --clean) build_args+=("$1") ;;
    --no-build) build=false ;;
    -h | --help)
        usage
        exit 0
        ;;
    --)
        shift
        app_args=("$@")
        break
        ;;
    *)
        echo "run.sh: unknown option '$1' (use -- to pass arguments to car_sim)" >&2
        usage >&2
        exit 2
        ;;
    esac
    shift
done

if [[ "$build" == true ]]; then
    scripts/build.sh "${build_args[@]}"
fi

if [[ ! -x "$binary" ]]; then
    echo "run.sh: $binary not found; run scripts/build.sh first" >&2
    exit 1
fi

exec "$binary" "${app_args[@]}"
