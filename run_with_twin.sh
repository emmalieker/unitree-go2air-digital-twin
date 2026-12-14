#!/usr/bin/env bash
# run_with_twin.sh - run one of your Go2 scripts against the digital twin instead of the dog.
#
# Usage:  ./run_with_twin.sh path/to/go2_gesture.py [script args]
#         PYTHON=~/.venvs/go2/bin/python ./run_with_twin.sh go2_keyboard.py
#
# How: twin_autostart.sh reuses the running twin or starts `mjpython go2_twin.py` (left running
# afterwards; TWIN_AUTOSTART=0 turns that off). Then twin_shim/ goes first on PYTHONPATH, so the
# script's `import unitree_webrtc_connect` loads the twin stand-in. The script itself is unchanged.
#
# Author: Emma L. D. Lieker, 2026-12-10, Version 1.1.0
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="${PYTHON:-python3}"
if [ $# -lt 1 ]; then echo "Usage: $0 script.py [args]"; exit 1; fi
PYTHON="$PY" bash "$HERE/twin_autostart.sh" || exit 1
SCRIPT_DIR="$(cd "$(dirname "$1")" && pwd)"
cd "$SCRIPT_DIR" || exit 1
PYTHONPATH="$HERE/twin_shim${PYTHONPATH:+:$PYTHONPATH}" exec "$PY" "$(basename "$1")" "${@:2}"
