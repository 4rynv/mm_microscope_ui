#!/usr/bin/env bash
# Once per Mac: puts the needed Python packages in this folder. Does not touch the machine.
set -euo pipefail
cd "$(dirname "$0")"
python=""
for name in python3.12 python3.13 python3.14 python3; do
  if command -v "$name" >/dev/null && "$name" -c 'import sys; sys.exit(sys.version_info < (3, 12))'; then python="$name"; break; fi
done
[ -n "$python" ] || { echo "Python 3.12 or newer is needed: brew install python@3.12" >&2; exit 1; }
"$python" -m venv .venv
.venv/bin/python -m pip install --quiet --disable-pip-version-check -r requirements.txt
echo "Ready."
