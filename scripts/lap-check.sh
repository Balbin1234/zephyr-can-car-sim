#!/usr/bin/env bash
# Lap check for lane keeping: starts the headless car and the ECUs, drives a
# few laps at a set speed and scores the lane error. Exit status 0 = PASS.
#
# Usage:
#   scripts/lap-check.sh                       3 laps at 36 km/h (10 m/s)
#   scripts/lap-check.sh --speeds 8,12 --laps 2   2 laps at each speed
#   scripts/lap-check.sh --label ky0.3         tag the output files
#   scripts/lap-check.sh --only powertrain     start only these ECUs (something else steers)
#   scripts/lap-check.sh --attach              score a setup that's already running
#                                              (e.g. scripts/up.sh -- --no-hmi, to watch it)
#   scripts/lap-check.sh --self-test           check the scoring code (no bus needed)
#   scripts/lap-check.sh --help                all options of the scorer
#
# Writes a CSV and a PNG to build/lap-check/; the car's and ECUs' output goes
# to build/lap-check/system.log.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

venv="$(dirname "$(pwd)")/.venv"
if [[ ! -x "$venv/bin/python" ]]; then
    echo "lap-check.sh: no venv in $venv; run scripts/zephyr-setup.sh first" >&2
    exit 1
fi

attach=false
build=true
up_args=()
check_args=()
while (($# > 0)); do
    case "$1" in
    --attach) attach=true ;;
    --no-build) build=false ;;
    --only)
        up_args+=(--only "${2:?--only needs a list of ECU names}")
        shift
        ;;
    --self-test | -h | --help) exec "$venv/bin/python" scripts/lap_check.py "$1" ;;
    *) check_args+=("$1") ;;
    esac
    shift
done

if [[ "$attach" == false ]]; then
    mkdir -p build/lap-check
    log=build/lap-check/system.log
    # Build first, in the foreground, so a compile error shows up here.
    if [[ "$build" == true ]]; then
        scripts/up.sh "${up_args[@]}" --headless --build-only
    fi
    scripts/up.sh "${up_args[@]}" --headless --no-build >"$log" 2>&1 &
    up_pid=$!
    trap 'kill -TERM "$up_pid" 2>/dev/null || true; wait "$up_pid" 2>/dev/null || true' EXIT
    sleep 1.5 # let the car and the ECUs boot
    if ! kill -0 "$up_pid" 2>/dev/null; then
        echo "lap-check.sh: the car or an ECU didn't start; see $log" >&2
        tail -5 "$log" >&2
        exit 1
    fi
    echo "lap-check.sh: car and ECUs running (log: $log)"
fi

status=0
"$venv/bin/python" scripts/lap_check.py "${check_args[@]}" || status=$?
exit "$status"
