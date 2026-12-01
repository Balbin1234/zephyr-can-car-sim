#!/usr/bin/env bash
# Configure (when needed) and build the simulator into build/sim.
#
# Usage:
#   scripts/build.sh              build with the current build type (Debug on a fresh tree)
#   scripts/build.sh --release    switch to an optimised Release build
#   scripts/build.sh --debug      switch back to a Debug build
#   scripts/build.sh --clean      delete build/sim first (dependencies are fetched again)
# Options can be combined, e.g. scripts/build.sh --clean --release
set -euo pipefail

# Repo root = the parent of this script's folder, so this works from any directory.
cd "$(dirname "${BASH_SOURCE[0]}")/.."

src_dir=sim
build_dir=build/sim
build_type=""   # empty = keep whatever the existing build uses
clean=false

usage() { sed -n '4,9s/^# \{0,1\}//p' "$0"; }

for arg in "$@"; do
    case "$arg" in
    --release) build_type=Release ;;
    --debug) build_type=Debug ;;
    --clean) clean=true ;;
    -h | --help)
        usage
        exit 0
        ;;
    *)
        echo "build.sh: unknown option '$arg'" >&2
        usage >&2
        exit 2
        ;;
    esac
done

if [[ "$clean" == true ]]; then
    echo "-- Removing $build_dir"
    rm -rf "$build_dir"
fi

cache="$build_dir/CMakeCache.txt"
cached_type=""
if [[ -f "$cache" ]]; then
    cached_type=$(sed -n 's/^CMAKE_BUILD_TYPE:STRING=//p' "$cache")
fi

# Configure only on a fresh tree or when the build type changes. Otherwise
# `cmake --build` re-runs CMake by itself whenever a CMakeLists.txt changes.
if [[ ! -f "$cache" ]]; then
    generator=()
    if command -v ninja >/dev/null; then
        generator=(-G Ninja)   # faster incremental builds than Make
    fi
    cmake -S "$src_dir" -B "$build_dir" "${generator[@]}" \
        -DCMAKE_BUILD_TYPE="${build_type:-Debug}"
elif [[ -n "$build_type" && "$build_type" != "$cached_type" ]]; then
    echo "-- Switching build type: ${cached_type:-<none>} -> $build_type"
    cmake -S "$src_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE="$build_type"
fi

cmake --build "$build_dir" --parallel
