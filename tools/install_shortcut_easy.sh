#!/usr/bin/env bash
# Puts the "ALIX Studio Lite Easy" shortcut (butterfli logo) on the Desktop and in Show Apps.
#   bash tools/install_shortcut_easy.sh
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APPS="$HOME/.local/share/applications"
DESK="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"
chmod +x "$HERE/start_lite_easy_desktop.sh" "$HERE/run_robot_easy.sh"
mkdir -p "$APPS" "$DESK"
install -m 755 "$HERE/ALIX_Studio_Lite_Easy.desktop" "$APPS/ALIX_Studio_Lite_Easy.desktop"
install -m 755 "$HERE/ALIX_Studio_Lite_Easy.desktop" "$DESK/ALIX_Studio_Lite_Easy.desktop"
gio set "$DESK/ALIX_Studio_Lite_Easy.desktop" metadata::trusted true 2>/dev/null || true
update-desktop-database "$APPS" 2>/dev/null || true
echo "Done: 'ALIX Studio Lite Easy' is on the Desktop and in Show Apps."
echo "If the Desktop icon does nothing: right-click it -> Allow Launching."
