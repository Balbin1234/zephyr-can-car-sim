#!/usr/bin/env bash
# Format all tracked C/C++ sources with the repo's .clang-format.
#
# Usage:
#   scripts/format.sh           rewrite files in place
#   scripts/format.sh --check   only report, exit non-zero if anything is off (for CI)
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

mode=(-i)
if [[ "${1:-}" == "--check" ]]; then
    mode=(--dry-run --Werror)
fi

# Only files under version control, so build/ and fetched deps are never touched.
git ls-files -z -- '*.c' '*.h' '*.cpp' '*.hpp' \
    | xargs -0 --no-run-if-empty clang-format "${mode[@]}"
