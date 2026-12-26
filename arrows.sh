#!/usr/bin/env bash
# Keys move the stage very slowly, with the live microscope picture. MOVES THE STAGE after Start.
set -euo pipefail
cd "$(dirname "$0")"
[ -x .venv/bin/python ] || { echo "Run ./setup.sh first." >&2; exit 1; }
exec .venv/bin/python arrows.py "$@"
