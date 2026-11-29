#!/usr/bin/env bash
# Create (or update) the issue labels used for planning. Safe to re-run.
#
# Usage: scripts/setup-github-labels.sh
# Needs the GitHub CLI (`gh`), logged in, run inside the repo after it has a
# GitHub remote.
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

label() { gh label create "$1" --color "$2" --description "$3" --force; }

# What kind of work
label "type:feature"  "1d76db" "New behaviour"
label "type:bug"      "d73a4a" "Something is broken"
label "type:chore"    "c5def5" "Tooling, cleanup, refactoring"
label "type:docs"     "0075ca" "Documentation"

# Where in the repo
label "area:sim"      "fbca04" "Host simulator (sim/)"
label "area:ecu"      "0e8a16" "Zephyr ECUs (ecus/)"
label "area:common"   "5319e7" "Shared CAN definitions (common/)"
label "area:ci"       "bfd4f2" "Build, CI, scripts"

# Planning
label "planning"      "ededed" "Weekly plan issue"
label "blocked"       "b60205" "Waiting on something else"
label "idea"          "f9d0c4" "Maybe later; not planned yet"
