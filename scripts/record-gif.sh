#!/usr/bin/env bash
# Record the README's GIF: the car drives itself (both ECUs on vcan0) while
# the sim saves frames, then the frames become docs/media/demo.gif.
#
# Usage:
#   scripts/record-gif.sh                     50 km/h, the clip from 8 s to 20 s after start
#   scripts/record-gif.sh --speed 60          cruise set speed [km/h]
#   scripts/record-gif.sh --at 8 --for 12     start and length of the clip [s]
#   scripts/record-gif.sh --fps 12 --width 800   frame rate and GIF width [px]
#   scripts/record-gif.sh --out my.gif        write somewhere else
#   scripts/record-gif.sh --no-build          use the existing builds
#
# Needs WSLg (the sim's window is what gets recorded) and the venv from
# scripts/zephyr-setup.sh. The sim's window opens for the run (about 25 s
# with the defaults) and closes by itself after the clip. The frames are read
# from the sim's own framebuffer, not grabbed from the screen. They stay in
# build/record/; to re-cut the GIF from them without recording again:
#   ../.venv/bin/python scripts/make_gif.py build/record out.gif --from 2 --to 9
#
# With the defaults the clip shows the fast left-hander, the hairpin and the
# S-bend, with the speed plot still showing the start from standstill.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

usage() { sed -n '5,11s/^# \{0,1\}//p' "$0"; }

speed=50
at=8
length=12
fps=12
width=800
out=docs/media/demo.gif
up_args=()
while (($# > 0)); do
    case "$1" in
    --speed | --at | --for | --fps | --width | --out)
        [[ $# -ge 2 ]] || {
            echo "record-gif.sh: $1 needs a value" >&2
            exit 2
        }
        case "$1" in
        --speed) speed=$2 ;;
        --at) at=$2 ;;
        --for) length=$2 ;;
        --fps) fps=$2 ;;
        --width) width=$2 ;;
        --out) out=$2 ;;
        esac
        shift
        ;;
    --no-build) up_args+=(--no-build) ;;
    -h | --help)
        usage
        exit 0
        ;;
    *)
        echo "record-gif.sh: unknown option '$1'" >&2
        usage >&2
        exit 2
        ;;
    esac
    shift
done

venv="$(dirname "$(pwd)")/.venv"
if [[ ! -x "$venv/bin/python" ]]; then
    echo "record-gif.sh: no venv in $venv; run scripts/zephyr-setup.sh first" >&2
    exit 1
fi
if [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    echo "record-gif.sh: no display; this needs WSLg (or another X/Wayland session)" >&2
    exit 1
fi

# Old frames would end up in the new GIF.
rm -rf build/record

echo "record-gif.sh: recording ${length} s from ${at} s at ${speed} km/h (the window closes when done)"
# up.sh: vcan0, the car with its window and every ECU. --record makes the
# car quit after the clip, and up.sh then stops the ECUs. Their output goes
# to a log, as it's only needed when something fails.
mkdir -p build
log=build/record-gif.log
if ! scripts/up.sh "${up_args[@]}" -- --cruise "$speed" --record "$at,$length,$fps" >"$log" 2>&1; then
    echo "record-gif.sh: the run failed; the last lines of $log:" >&2
    tail -n 20 "$log" >&2
    exit 1
fi
grep -h '^\[car\] record' "$log" || true

"$venv/bin/python" scripts/make_gif.py build/record "$out" --width "$width"
