#!/usr/bin/env bash
# Format our C/C++ sources (tracked, plus new files not yet added) with the
# repo's .clang-format.
#
# Usage:
#   scripts/format.sh            rewrite files in place
#   scripts/format.sh --check    only report, exit non-zero if anything is off (for CI)
#   scripts/format.sh --staged   check what is staged for the next commit (the pre-commit hook)
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

usage() { sed -n '5,8s/^# \{0,1\}//p' "$0"; }

if ! command -v clang-format >/dev/null; then
    echo "format.sh: clang-format not found (sudo apt install clang-format)" >&2
    exit 1
fi

sources=('*.c' '*.h' '*.cpp' '*.hpp')

case "${1:-}" in
"")
    mode=(-i)
    ;;
--check)
    mode=(--dry-run --Werror)
    ;;
--staged)
    # Check the staged version of each file (what the commit will contain),
    # not the working tree: with `git add -p` the two differ. Deleted files
    # are skipped (--diff-filter: added, copied, modified, renamed).
    bad=()
    while IFS= read -r -d '' file; do
        # diff, not $(...) and a string compare: that would drop trailing
        # newlines and miss a missing or extra blank line at the end.
        if ! diff -u --label "$file (staged)" --label "$file (clang-format)" \
            <(git show ":$file") \
            <(git show ":$file" | clang-format --assume-filename="$file"); then
            bad+=("$file")
        fi
    done < <(git diff --cached --name-only -z --diff-filter=ACMR -- "${sources[@]}")

    if ((${#bad[@]} > 0)); then
        echo >&2
        echo "format.sh: not clang-formatted: ${bad[*]}" >&2
        echo "Fix with scripts/format.sh (or clang-format -i <file>), then git add them again." >&2
        exit 1
    fi
    exit 0
    ;;
-h | --help)
    usage
    exit 0
    ;;
*)
    echo "format.sh: unknown option '$1'" >&2
    usage >&2
    exit 2
    ;;
esac

# Files git knows or would add (--others --exclude-standard: new files that
# aren't ignored), so a check before the first commit covers them too, while
# build/ and fetched deps (gitignored) are never touched.
git ls-files -z --cached --others --exclude-standard -- "${sources[@]}" \
    | xargs -0 --no-run-if-empty clang-format "${mode[@]}"
