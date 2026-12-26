#!/usr/bin/env bash
# One command: setup if needed, port check, firmware check, then the arrows window.
# Nothing moves until you press Start in the window. Power adapter first, USB last.
set -euo pipefail
cd "$(dirname "$0")"

[ -x .venv/bin/python ] || bash setup.sh

port="${MICROMANIPULATOR_PORT:-$(ls /dev/cu.usbmodem* 2>/dev/null | head -1 || true)}"
[ -n "$port" ] || { echo "No ESP32 found. Plug in the power adapter, then the USB cable." >&2; exit 1; }
if busy="$(lsof -t "$port" 2>/dev/null)"; then
  echo "The ESP32 port is in use by another program:" >&2
  ps -o pid,command -p "$(paste -sd, - <<<"$busy")" >&2
  echo "Close it (Ctrl-C in its window, or: kill <pid>) and run this again." >&2
  exit 1
fi

bash flash.sh check
echo "Check the 6.5 V adapter is on, then press Start in the window."
exec bash arrows.sh "$@"
