#!/usr/bin/env bash
# Asks for 5 points, shows the simulation, then MOVES THE STAGE when you type go.
set -euo pipefail
cd "$(dirname "$0")"
[ -x .venv/bin/python ] || { echo "Run ./setup.sh first." >&2; exit 1; }
exec .venv/bin/python demo.py ask "$@"
