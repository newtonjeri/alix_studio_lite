#!/usr/bin/env bash
# ALIX Studio Lite EASY: the same Lite with the real arms (tools/run_robot.sh, untouched), opened on the Easy page
# (web/easy/index.html: a copy of the UI with the traffic light and plain words). The normal Lite stays at
# http://127.0.0.1:8766/ and can be opened beside it.
#   bash tools/run_robot_easy.sh
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
ROOT="$(pwd)"
PY="$ROOT/.venv/bin/python"; [ -x "$PY" ] || PY=python3
PORT=8766
URL="http://127.0.0.1:$PORT/easy/index.html"

# opens the Easy page in Lite's own Chrome window once Lite answers (after the camera is ready)
(
  for _ in $(seq 1 180); do
    if "$PY" - "$PORT" <<'PYEOF' 2>/dev/null; then break; fi
import sys, urllib.request
urllib.request.urlopen(f"http://127.0.0.1:{sys.argv[1]}/api/lite/hello", timeout=1).read()
PYEOF
    sleep 1
  done
  echo "Opening ALIX Studio Lite Easy: $URL"
  PYTHONPATH="$ROOT/src" "$PY" -c "from alix_studio_lite.server import _open_browser; _open_browser('$URL')" \
    || xdg-open "$URL" >/dev/null 2>&1
) &

exec bash tools/run_robot.sh --no-browser "$@"
