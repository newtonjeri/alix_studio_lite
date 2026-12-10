#!/usr/bin/env bash
# Start ALIX Studio Lite connected to the REAL arms (UI 2.0): the same as  tools/run_lite.sh --robot realman .
# Without --robot, run_lite.sh uses the stand-in (no hardware; the top bar shows a red STAND-IN chip then).
#
#   bash tools/run_robot.sh                      # the real arms, in Lite's own Chrome window
#   bash tools/run_robot.sh --link 0.0.0.0:8780  # ... and the UGV link (any run_lite.sh option is passed on)
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${PYTHON:-python3}" "$ROOT/tools/run_lite.py" --robot realman "$@"
