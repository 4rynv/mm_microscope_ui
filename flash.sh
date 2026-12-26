#!/usr/bin/env bash
# Is the right firmware on the ESP32? Loads it if not. Never moves anything, never touches the saved calibration.
#   ./flash.sh check    only looks
#   ./flash.sh          loads it if it is not there yet
set -euo pipefail
cd "$(dirname "$0")"
[ -x .venv/bin/python ] || { echo "Run ./setup.sh first." >&2; exit 1; }
case "${1:-}" in ""|check) ;; *) echo "usage: ./flash.sh [check]" >&2; exit 1;; esac
(cd firmware && shasum -a 256 -c SHA256SUMS >/dev/null) || { echo "The firmware files are damaged. Unzip the folder again." >&2; exit 1; }
port="${MICROMANIPULATOR_PORT:-$(ls /dev/cu.usbmodem* 2>/dev/null | head -1 || true)}"
[ -n "$port" ] || { echo "No ESP32 found. Plug in the USB cable." >&2; exit 1; }
parts=(0x0 firmware/bootloader.bin 0x8000 firmware/partition-table.bin 0x20000 firmware/stage.bin)
tool=(.venv/bin/python -m esptool --chip esp32s3 -p "$port")
if out="$("${tool[@]}" verify_flash --flash_mode keep --flash_freq keep --flash_size keep "${parts[@]}" 2>&1)"; then .venv/bin/python restart.py "$port"; echo "OK: the right firmware is loaded."; exit 0; fi
if ! grep -qi "verify failed\|digest mismatch" <<<"$out"; then tail -3 <<<"$out" >&2; echo "Could not read the ESP32. Is another script still running?" >&2; exit 1; fi
echo "DIFFERENT firmware is on the ESP32."
[ "${1:-}" != check ] || { "${tool[@]}" run >/dev/null 2>&1 || true; echo "Load the right one with ./flash.sh"; exit 1; }
echo "This firmware is only for the machine with the 6.5 V supply. With another voltage the motors get the wrong current."
read -r -p "Type the voltage of your supply: " volts
[ "$volts" = "6.5" ] || { echo "Nothing loaded. Ask the person who sent you this." >&2; exit 1; }
"${tool[@]}" -b 460800 write_flash --flash_mode keep --flash_freq keep --flash_size keep "${parts[@]}"
"${tool[@]}" verify_flash --flash_mode keep --flash_freq keep --flash_size keep "${parts[@]}" >/dev/null
.venv/bin/python restart.py "$port"
echo "OK: the right firmware is loaded."
