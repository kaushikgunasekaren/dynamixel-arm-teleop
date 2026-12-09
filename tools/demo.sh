#!/usr/bin/env bash
# Demo: the real arm driven from a phone, with a live Isaac Sim mirror on the laptop.
#
#   phone browser --Wi-Fi--> server.py on the laptop --Bluetooth (or USB)--> arm
#                                   |
#                                   +--> isaac/mirror.py (Isaac Sim window: the arm, live)
#
# Usage: tools/demo.sh [--usb] [--cmd] [--code 123456]
#   --usb      talk to the arm over USB instead of Bluetooth (more robust; cable to the OpenRB)
#   --cmd      the Isaac arm shows the commanded trajectory (smoother) instead of the
#              measured servo positions
#   --code N   fixed 6-digit access code for the phone (default: a random one)
#   --plain    plain Isaac scene (grid floor) instead of the studio table, pads and tool trail
#
# The phone and the laptop must be on the same network. Campus Wi-Fi often blocks
# phone-to-laptop traffic: if the phone can't open the page, turn on the phone's hotspot,
# join it from the laptop and start the demo again.
#
# Ctrl+C stops the mirror and the server, and the server turns torque OFF on the way out:
# rest or hold the arm first.
set -euo pipefail
PROJECT="$(cd "$(dirname "$0")/.." && pwd)"
ISAACLAB="${ISAACLAB:-$HOME/IsaacLab}"
LOG="${XDG_RUNTIME_DIR:-/tmp}/dxl-demo"
mkdir -p "$LOG"

LINK=(--ble) SOURCE=meas CODE=() MIRROR_ARGS=()
while [ $# -gt 0 ]; do
    case "$1" in
        --usb)  LINK=() ;;
        --cmd)  SOURCE=cmd ;;
        --code) CODE=(--code "$2"); shift ;;
        --plain) MIRROR_ARGS+=(--plain) ;;
        *) echo "unknown option $1 (see the top of $0)"; exit 1 ;;
    esac
    shift
done

# Bluetooth PIN: DXL_BLE_PIN, else the firmware's (gitignored) ble_pin.h
if [ ${#LINK[@]} -gt 0 ] && [ -z "${DXL_BLE_PIN:-}" ]; then
    PIN_H="$PROJECT/firmware/esp32_ble_bridge/ble_pin.h"
    DXL_BLE_PIN="$(sed -n 's/^#define BLE_PIN "\(.*\)"/\1/p' "$PIN_H" 2>/dev/null || true)"
    [ -n "$DXL_BLE_PIN" ] || { echo "Set DXL_BLE_PIN (no PIN found in $PIN_H)"; exit 1; }
    export DXL_BLE_PIN
fi

cleanup() {
    trap - EXIT INT TERM
    echo; echo "Stopping the mirror and the server (torque goes off)..."
    [ -n "${TAIL_PID:-}" ] && kill "$TAIL_PID" 2>/dev/null || true
    # the mirror runs in its own process group (setsid): stop all of Isaac Sim, not just
    # its launcher script, which can exit and leave the Kit process orphaned
    [ -n "${MIRROR_PID:-}" ] && kill -- -"$MIRROR_PID" 2>/dev/null || true
    [ -n "${SERVER_PID:-}" ] && kill "$SERVER_PID" 2>/dev/null || true
    # Isaac Sim (Kit) can ignore a polite stop: give everything 10 s, then force it
    for _ in $(seq 1 10); do
        kill -0 -- -"${MIRROR_PID:-0}" 2>/dev/null || kill -0 "${SERVER_PID:-0}" 2>/dev/null || break
        sleep 1
    done
    kill -9 -- -"${MIRROR_PID:-0}" 2>/dev/null || true
    kill -9 "${SERVER_PID:-0}" 2>/dev/null || true
    # a killed Bluetooth session can leave BlueZ connected to the bridge, which then stops
    # advertising ("DXL-Arm not found" next time): drop that connection
    busctl call org.bluez /org/bluez/hci0/dev_28_84_85_B3_92_79 org.bluez.Device1 Disconnect \
        > /dev/null 2>&1 || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM          # Ctrl+C / kill: exit, which runs cleanup once

# 1. the robot server, reachable from the phone (--lan) with an access code
cd "$PROJECT"
.venv/bin/python -u server.py "${LINK[@]}" --lan "${CODE[@]}" > "$LOG/server.log" 2>&1 &
SERVER_PID=$!
echo "Starting the robot server ($([ ${#LINK[@]} -gt 0 ] && echo Bluetooth || echo USB))..."
for _ in $(seq 1 60); do
    grep -q "^Access code" "$LOG/server.log" && break
    if ! kill -0 "$SERVER_PID" 2>/dev/null; then
        echo "The server stopped:"; tail -20 "$LOG/server.log"; exit 1
    fi
    sleep 1
done
URL="$(sed -n 's/^On other devices.*: \(http[^ ]*\)$/\1/p' "$LOG/server.log")"
ACCESS="$(sed -n 's/^Access code: //p' "$LOG/server.log")"
[ -n "$URL" ] || { echo "No LAN address in the server log:"; cat "$LOG/server.log"; exit 1; }

echo
echo "  On the phone, open:  $URL"
echo "  Access code:         $ACCESS"
command -v qrencode > /dev/null && qrencode -t ansiutf8 -m 1 "$URL"
echo

# 2. the Isaac Sim mirror (takes a minute or two to open the window). If it closes or crashes
# the demo carries on: the server (and the arm's torque) stay up, and the mirror is
# reopened automatically after 10 s. Only the server stopping, or Ctrl+C, ends the demo.
echo "Opening Isaac Sim (mirror log: $LOG/mirror.log). Ctrl+C here ends the demo."
echo "Server log: $LOG/server.log"
start_mirror() {
    (cd "$ISAACLAB" && exec setsid ./_isaac_sim/python.sh "$PROJECT/isaac/mirror.py" --viz kit \
        --source "$SOURCE" "${MIRROR_ARGS[@]}" >> "$LOG/mirror.log" 2>&1) &
    MIRROR_PID=$!
}
: > "$LOG/mirror.log"
start_mirror
tail -n +1 -f "$LOG/mirror.log" | grep --line-buffered "\[mirror\]" &
TAIL_PID=$!
while kill -0 "$SERVER_PID" 2>/dev/null; do
    if ! kill -0 "$MIRROR_PID" 2>/dev/null; then
        echo "The Isaac Sim mirror closed; the server and the arm keep running. Reopening in 10 s."
        sleep 10
        kill -0 "$SERVER_PID" 2>/dev/null && start_mirror
    fi
    sleep 2
done
echo "The server stopped; see $LOG/server.log."
