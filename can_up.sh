#!/usr/bin/env bash
# Bring up a USB-CAN adapter as CLASSIC CAN @ 1 Mbps for Pupper GIM4305 motors.
# Usage: ./can_up.sh [interface] [bitrate]
set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-1000000}"

echo "Bringing up ${IFACE} as classic CAN @ ${BITRATE} bps ..."
sudo ip link set "${IFACE}" down 2>/dev/null || true
sudo ip link set "${IFACE}" up type can bitrate "${BITRATE}" restart-ms 1000

echo "Done. Interface state:"
ip -details -statistics link show "${IFACE}" | sed -n '1,4p'
echo
echo "Tip: watch traffic with:  candump ${IFACE}"
