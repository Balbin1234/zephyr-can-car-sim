#!/usr/bin/env bash
# Set up (or update) the Zephyr workspace around this repo. Safe to run again:
# every step is skipped or brought up to date when it is already done.
#
# Usage:
#   scripts/zephyr-setup.sh            venv, west, Zephyr as pinned in west.yml, Python deps, SDK
#   scripts/zephyr-setup.sh --no-sdk   skip the Zephyr SDK (native_sim builds with the host gcc)
#
# The workspace is this repo's parent folder (see west.yml): .west/, .venv/,
# zephyr/ and modules/ end up next to the repo. The apt packages it needs are
# listed in ecus/README.md; this script only checks that they are there.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
repo=$(pwd)
topdir=$(dirname "$repo")
venv="$topdir/.venv"
sdk=true

usage() { sed -n '4,6s/^# \{0,1\}//p' "$0"; }

for arg in "$@"; do
    case "$arg" in
    --no-sdk) sdk=false ;;
    -h | --help)
        usage
        exit 0
        ;;
    *)
        echo "zephyr-setup.sh: unknown option '$arg'" >&2
        usage >&2
        exit 2
        ;;
    esac
done

step() { echo -e "\n== $*"; }

step "Checking apt packages"
missing=()
for pkg in gcc-multilib g++-multilib python3-venv python3-dev device-tree-compiler gperf \
    ninja-build cmake wget xz-utils file; do
    dpkg -s "$pkg" >/dev/null 2>&1 || missing+=("$pkg")
done
if ((${#missing[@]})); then
    echo "Missing: ${missing[*]}" >&2
    echo "Install with: sudo apt install --no-install-recommends ${missing[*]}" >&2
    exit 1
fi
echo "all there"

step "Python venv in $venv"
if [[ ! -x "$venv/bin/python" ]]; then
    python3 -m venv "$venv"
fi
# shellcheck source=/dev/null
source "$venv/bin/activate"
pip install --quiet --upgrade pip west

step "West workspace in $topdir"
if [[ ! -d "$topdir/.west" ]]; then
    west init -l "$repo"
fi
# --narrow and depth 1: fetch only the pinned revision, not Zephyr's whole
# history (about 1 GB more). Re-running after a revision change in west.yml
# fetches the new one.
west update --narrow --fetch-opt=--depth=1

step "Zephyr's Python requirements"
west packages pip --install -- --quiet

step "Python tools for scripts/ (step test)"
pip install --quiet -r scripts/requirements.txt

step "Registering Zephyr's CMake package"
west zephyr-export

if [[ "$sdk" == true ]]; then
    step "Zephyr SDK (version from zephyr/SDK_VERSION, ARM toolchain only)"
    # native_sim compiles with the host's gcc; the SDK's cross compiler is
    # for real boards later. Skips the download when it is already installed.
    west sdk install --gnu-toolchains arm-zephyr-eabi
fi

step "Done"
# west list, not git describe: the shallow clone has no tags to describe.
echo "Zephyr $(west list zephyr -f "{revision}") in $topdir/zephyr"
echo "Build the ECU with: scripts/ecu-build.sh powertrain"
