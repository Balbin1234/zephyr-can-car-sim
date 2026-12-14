#!/usr/bin/env bash
# Format our C/C++ sources (tracked, plus new files not yet added) with the
# repo's .clang-format.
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

# Files git knows or would add (--others --exclude-standard: new files that
# aren't ignored), so a check before the first commit covers them too, while
# build/ and fetched deps (gitignored) are never touched.
git ls-files -z --cached --others --exclude-standard -- '*.c' '*.h' '*.cpp' '*.hpp' \
    | xargs -0 --no-run-if-empty clang-format "${mode[@]}"
