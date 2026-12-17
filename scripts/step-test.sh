#!/usr/bin/env bash
# Step test for the cruise control: sends a set-speed profile as CRUISE_SET,
# records the response and writes metrics, a CSV and a plot to build/step-test/.
#
# Usage (with the sim and the ECU running, the sim without its own HMI):
#   scripts/run.sh -- --can --no-hmi        # terminal 1
#   scripts/ecu-run.sh powertrain           # terminal 2
#   scripts/step-test.sh                    # terminal 3: default profile, 48 s
#   scripts/step-test.sh --label kp0.3      # tag the output files
#   scripts/step-test.sh --profile 0:0,2:25 --duration 20
#   scripts/step-test.sh --self-test        # check the metrics code (no bus needed)
#   scripts/step-test.sh --help             # all options
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

venv="$(dirname "$(pwd)")/.venv"
if [[ ! -x "$venv/bin/python" ]]; then
    echo "step-test.sh: no venv in $venv; run scripts/zephyr-setup.sh first" >&2
    exit 1
fi

exec "$venv/bin/python" scripts/step_test.py "$@"
