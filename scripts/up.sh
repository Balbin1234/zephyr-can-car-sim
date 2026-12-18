#!/usr/bin/env bash
# Start the whole car in one terminal: vcan0, the simulator and every ECU.
#
# Usage:
#   scripts/up.sh                      build what changed, then run the car (CAN mode) and all ECUs
#   scripts/up.sh --only steering      just this ECU (comma-separated list for several)
#   scripts/up.sh --headless           the car without a window (as scripts/lap-check.sh uses it)
#   scripts/up.sh --no-build           run the existing builds
#   scripts/up.sh --build-only         build the sim and the ECUs, run nothing
#   scripts/up.sh -- --no-hmi          pass arguments on to car_sim
#
# Every line of output is tagged with the process it came from, e.g.
# [car] or [steering]. Ctrl+C, or closing the sim's window, stops everything.
# If any one process exits by itself (an ECU crashed, say), the rest are
# stopped too and the exit status says so.
#
# vcan0 is created first if it's missing (asks for sudo, see scripts/vcan-up.sh).
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

usage() { sed -n '4,10s/^# \{0,1\}//p' "$0"; }

build=true
build_only=false
headless=false
only=""
sim_args=()
while (($# > 0)); do
    case "$1" in
    --no-build) build=false ;;
    --build-only) build_only=true ;;
    --headless) headless=true ;;
    --only)
        only="${2:?--only needs a list of ECU names}"
        shift
        ;;
    -h | --help)
        usage
        exit 0
        ;;
    --)
        shift
        sim_args=("$@")
        break
        ;;
    *)
        echo "up.sh: unknown option '$1' (use -- to pass arguments to car_sim)" >&2
        usage >&2
        exit 2
        ;;
    esac
    shift
done

# --- Which ECUs -----------------------------------------------------------------
all_ecus=()
for dir in ecus/*/; do
    [[ -f "$dir/CMakeLists.txt" ]] && all_ecus+=("$(basename "$dir")")
done
if [[ -n "$only" ]]; then
    IFS=, read -r -a ecus <<<"$only"
    for name in "${ecus[@]}"; do
        if [[ ! -f "ecus/$name/CMakeLists.txt" ]]; then
            echo "up.sh: no ECU '$name'; there are: ${all_ecus[*]}" >&2
            exit 2
        fi
    done
else
    ecus=("${all_ecus[@]}")
fi

# --- Builds and bus ---------------------------------------------------------------
if [[ "$build" == true || "$build_only" == true ]]; then
    scripts/build.sh
    for name in "${ecus[@]}"; do
        scripts/ecu-build.sh "$name"
    done
fi
if [[ "$build_only" == true ]]; then
    exit 0
fi

if ! ip link show vcan0 >/dev/null 2>&1; then
    echo "up.sh: vcan0 is missing, creating it"
    scripts/vcan-up.sh >/dev/null
fi

car_cmd=(build/sim/car_sim)
if [[ "$headless" == true ]]; then
    car_cmd+=(--headless)
else
    car_cmd+=(--can) # the bus drives from the start; C switches to the keyboard
fi
car_cmd+=("${sim_args[@]}")

for bin in build/sim/car_sim "${ecus[@]/#/build/}"; do
    [[ "$bin" == build/sim/car_sim ]] || bin="$bin/zephyr/zephyr.exe"
    if [[ ! -x "$bin" ]]; then
        echo "up.sh: $bin not found; run without --no-build" >&2
        exit 1
    fi
done

# --- Run ------------------------------------------------------------------------------
# Tags: coloured on a terminal, plain in a log file.
colours=(36 33 35 32 34 91)
tag() { # name index
    if [[ -t 1 ]]; then
        printf '\033[%sm[%s]\033[0m' "${colours[$2 % ${#colours[@]}]}" "$1"
    else
        printf '[%s]' "$1"
    fi
}

declare -A names # pid -> name
pids=()
start() { # name index command...
    local name=$1 index=$2
    shift 2
    local prefix
    prefix="$(tag "$name" "$index") "
    # Through a process substitution, so $! is the program's own PID (not
    # sed's) and stopping it is a plain kill. sed -u: line by line, no delay.
    "$@" > >(sed -u "s/^/${prefix//\//\\/}/") 2>&1 &
    names[$!]=$name
    pids+=("$!")
}

stopping=false
stop_all() {
    [[ "$stopping" == true ]] && return
    stopping=true
    for pid in "${pids[@]}"; do
        kill -TERM "$pid" 2>/dev/null || true
    done
    wait "${pids[@]}" 2>/dev/null || true
    sleep 0.1 # let the last tagged lines through
}
# Background programs of a script ignore Ctrl+C, so the script catches it
# (and a closed terminal, and its own exit) and stops them itself.
trap 'echo; echo "up.sh: stopping"; stop_all; exit 130' INT
trap 'stop_all; exit 143' TERM HUP
trap stop_all EXIT

# The car first, like powering up the vehicle, then the ECUs on its bus.
start car 0 "${car_cmd[@]}"
for i in "${!ecus[@]}"; do
    start "${ecus[$i]}" "$((i + 1))" "build/${ecus[$i]}/zephyr/zephyr.exe"
done
echo "up.sh: car + ${ecus[*]} running on vcan0; Ctrl+C stops all"

# Until the first of them exits, for whatever reason.
status=0
wait -n -p finished "${pids[@]}" || status=$?
echo "up.sh: ${names[$finished]} exited (status $status), stopping the rest"
stop_all
# The sim's window closed normally: a clean exit. Anything else: report it.
if [[ "${names[$finished]}" == car && $status -eq 0 ]]; then
    exit 0
fi
exit $((status == 0 ? 1 : status))
