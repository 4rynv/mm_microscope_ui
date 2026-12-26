#!/usr/bin/env bash
# look (moves nothing) | centre | nudge | jog | move x y z. All but look MOVE THE STAGE.
set -euo pipefail
cd "$(dirname "$0")"
[ -x .venv/bin/python ] || { echo "Run ./setup.sh first." >&2; exit 1; }
case "${1:-}" in look|centre|nudge|jog|move) ;; *) echo "usage: ./stage.sh look|centre|nudge|jog|move x y z" >&2; exit 1;; esac
exec .venv/bin/python -m micromanipulator.scripts.stage "$@"
