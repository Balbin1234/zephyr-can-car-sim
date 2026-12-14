#!/usr/bin/env bash
# Create the virtual CAN bus the simulator and the ECUs talk on.
#
# Usage:
#   scripts/vcan-up.sh            load the vcan module, create vcan0 if missing, bring it up
#   scripts/vcan-up.sh vcan1      the same for another interface name
#   scripts/vcan-up.sh --down     delete vcan0 again (or: --down vcan1)
#
# Needs root for modprobe and ip, so it re-runs itself with sudo when needed.
# Safe to run twice. The interface does not survive a WSL restart
# (wsl --shutdown), so run it again after one.
set -euo pipefail

usage() { sed -n '4,7s/^# \{0,1\}//p' "$0"; }

down=false
iface=vcan0
for arg in "$@"; do
    case "$arg" in
    --down) down=true ;;
    -h | --help)
        usage
        exit 0
        ;;
    -*)
        echo "vcan-up.sh: unknown option '$arg'" >&2
        usage >&2
        exit 2
        ;;
    *) iface="$arg" ;;
    esac
done

if [[ $EUID -ne 0 ]]; then
    exec sudo "$0" "$@"
fi

if [[ "$down" == true ]]; then
    if ip link show "$iface" >/dev/null 2>&1; then
        ip link delete "$iface"
        echo "$iface deleted"
    else
        echo "$iface does not exist, nothing to do"
    fi
    exit 0
fi

# vcan ships as a module in the WSL2 kernel (CONFIG_CAN_VCAN=m).
modprobe vcan
if ! ip link show "$iface" >/dev/null 2>&1; then
    ip link add dev "$iface" type vcan
fi
ip link set up "$iface"

ip -details link show "$iface"
echo "$iface is up. Watch the traffic with: candump -td $iface"
