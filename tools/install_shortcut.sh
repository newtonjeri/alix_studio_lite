#!/usr/bin/env bash
# Put the ALIX Studio Lite shortcut (butterfli logo) on the Desktop and in the app list (Show Apps / dock).
#   bash tools/install_shortcut.sh
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC="$HERE/ALIX_Studio_Lite.desktop"
APPS="$HOME/.local/share/applications"
DESK="$(xdg-user-dir DESKTOP 2>/dev/null || echo "$HOME/Desktop")"

chmod +x "$HERE/start_lite_desktop.sh" "$HERE/run_robot.sh"
mkdir -p "$APPS" "$DESK"
install -m 755 "$SRC" "$APPS/ALIX_Studio_Lite.desktop"
install -m 755 "$SRC" "$DESK/ALIX_Studio_Lite.desktop"
gio set "$DESK/ALIX_Studio_Lite.desktop" metadata::trusted true 2>/dev/null || true
update-desktop-database "$APPS" 2>/dev/null || true
echo "Done:"
echo "  $DESK/ALIX_Studio_Lite.desktop   (Desktop icon)"
echo "  $APPS/ALIX_Studio_Lite.desktop   (Show Apps; right-click it there → Add to Favorites for the dock)"
echo "If the Desktop icon shows a cross or does nothing: right-click it → Allow Launching."
