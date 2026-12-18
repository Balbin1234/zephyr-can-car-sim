#!/usr/bin/env bash
# Use the repo's git hooks in .githooks/ (the clang-format pre-commit check).
# Git never copies hooks with a clone, so run this once per clone.
#
# Usage:
#   scripts/install-hooks.sh            turn the hooks on
#   scripts/install-hooks.sh --remove   back to git's default (.git/hooks)
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

case "${1:-}" in
"")
    # core.hooksPath instead of copying into .git/hooks: the hooks stay
    # versioned, and a change to them applies without re-installing.
    git config core.hooksPath .githooks
    echo "Hooks on: git runs .githooks/pre-commit before every commit."
    ;;
--remove)
    git config --unset core.hooksPath || true
    echo "Hooks off."
    ;;
*)
    echo "install-hooks.sh: unknown option '$1'" >&2
    sed -n '5,7s/^# \{0,1\}//p' "$0" >&2
    exit 2
    ;;
esac
