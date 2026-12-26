#!/usr/bin/env bash
# Live microscope picture with a focus bar. Moves nothing.
set -euo pipefail
cd "$(dirname "$0")"
[ -x .venv/bin/python ] || { echo "Run ./setup.sh first." >&2; exit 1; }
exec .venv/bin/python focus.py
