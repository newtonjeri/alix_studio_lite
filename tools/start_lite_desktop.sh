#!/usr/bin/env bash
# Desktop shortcut target: start ALIX Studio Lite with the real arms (same as  bash tools/run_robot.sh).
# The terminal stays open while Lite runs; close it (or Ctrl+C) to stop Lite.
cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 1
echo "ALIX Studio Lite - starting with the real arms ($(pwd))"
echo "Keep this window open. Close it or press Ctrl+C to stop Lite."
echo
bash tools/run_robot.sh "$@"
code=$?
echo
echo "Lite stopped (exit code $code). Press Enter to close this window."
read -r _
