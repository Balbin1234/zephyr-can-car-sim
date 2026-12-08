#!/usr/bin/env bash
# Build everything, then run the tests and show the output of any that fail.
#
# Usage:
#   scripts/test.sh             build (see build.sh) and run all tests
#   scripts/test.sh --verbose   also show the output of tests that pass
# Build options (--release, --debug, --clean) are passed on to build.sh.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

build_args=()
ctest_args=(--output-on-failure)
for arg in "$@"; do
    case "$arg" in
    --verbose) ctest_args=(--verbose) ;;
    *) build_args+=("$arg") ;;
    esac
done

scripts/build.sh "${build_args[@]}"
ctest --test-dir build/sim "${ctest_args[@]}"
