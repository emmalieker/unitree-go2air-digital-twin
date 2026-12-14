#!/usr/bin/env bash
# twin_autostart.sh - makes sure a Go2 digital twin is running: reuses one that listens on the
# twin port, otherwise starts `mjpython go2_twin.py` in the background (viewer window) and waits
# until it is up. The twin keeps running after your script ends, so one shared twin serves many
# runs. Stop it by closing its viewer window (or: pkill -f go2_twin.py).
# Called by run_with_twin.sh here and by the control repos' presets; exit 0 = twin ready.
#
# Master values (environment): TWIN_AUTOSTART 1 (0 = only check, never start), GO2_TWIN_PORT 8765,
#   TWIN_WAIT_S 60, MJPYTHON (default: mjpython next to $PYTHON, else on PATH, else ~/.venvs/go2/bin).
# A twin started here has no terminal: use its viewer keys or the panel (http://127.0.0.1:8766).
# Its output goes to data/twin_autostart.log.
#
# Author: Emma L. D. Lieker, 2026-12-10, Version 1.0.0

# ---- MASTER VALUES ------------------------------------------------------------
HERE="$(cd "$(dirname "$0")" && pwd)"
HOST="${GO2_TWIN_HOST:-127.0.0.1}"     # = go2_twin.py HOST / twin_shim TWIN_HOST
PORT="${GO2_TWIN_PORT:-8765}"          # = go2_twin.py PORT / twin_shim TWIN_PORT
AUTOSTART="${TWIN_AUTOSTART:-1}"       # 1 = start a twin if none is running
WAIT_S="${TWIN_WAIT_S:-60}"            # give up after this many seconds (whole number)
LOG="$HERE/data/twin_autostart.log"
# -------------------------------------------------------------------------------

listening() {   # lsof checks without connecting (a test connection would show up in the twin's log)
  if command -v lsof >/dev/null 2>&1; then
    lsof -nP -iTCP:"$PORT" -sTCP:LISTEN >/dev/null 2>&1
  else
    (exec 3<>"/dev/tcp/$HOST/$PORT") 2>/dev/null
  fi
}

if listening; then echo "[twin] using the twin already running on port $PORT" >&2; exit 0; fi
if [ "$AUTOSTART" != 1 ]; then
  echo "[twin] no twin on $HOST:$PORT. Start it first: mjpython go2_twin.py" >&2; exit 1
fi

MJ="${MJPYTHON:-}"
[ -z "$MJ" ] && [ -n "${PYTHON:-}" ] && [ -x "$(dirname "$PYTHON")/mjpython" ] && MJ="$(dirname "$PYTHON")/mjpython"
[ -z "$MJ" ] && MJ="$(command -v mjpython 2>/dev/null)"
[ -z "$MJ" ] && [ -x "$HOME/.venvs/go2/bin/mjpython" ] && MJ="$HOME/.venvs/go2/bin/mjpython"
[ -z "$MJ" ] && [ "$(uname)" != Darwin ] && MJ="${PYTHON:-python3}"   # Linux: plain Python opens the viewer
if [ -z "$MJ" ]; then echo "[twin] mjpython not found (set MJPYTHON=/path/to/mjpython)" >&2; exit 1; fi

mkdir -p "$HERE/data"
echo "[twin] no twin on port $PORT, starting one: $MJ go2_twin.py (log: data/twin_autostart.log)" >&2
cd "$HERE" || exit 1
# Ctrl+C in your script's terminal must not stop the shared twin: ignore INT/QUIT/HUP in the twin.
( trap '' INT QUIT HUP; exec "$MJ" go2_twin.py --port "$PORT" </dev/null >>"$LOG" 2>&1 ) &
PID=$!
for ((i = 0; i < WAIT_S * 2; i++)); do
  if listening; then echo "[twin] twin ready (pid $PID); it stays open when your script ends" >&2; exit 0; fi
  if ! kill -0 "$PID" 2>/dev/null; then
    echo "[twin] the twin exited during start-up. Last lines of data/twin_autostart.log:" >&2
    tail -n 15 "$LOG" >&2; exit 1
  fi
  sleep 0.5
done
echo "[twin] no twin on port $PORT after $WAIT_S s (see data/twin_autostart.log)" >&2; exit 1
