#!/usr/bin/env bash
set -euo pipefail

TUNER_SCRIPT="$HOME/shoot_zhou_ws_ros2/docker/waypoint_tune.sh"
if [[ ! -x "$TUNER_SCRIPT" ]]; then
    echo "Waypoint tuner launcher is missing or not executable: $TUNER_SCRIPT" >&2
    exit 1
fi

desktop_dir=""
for candidate in "$HOME/Desktop" "$HOME/桌面"; do
    if [[ -d "$candidate" ]]; then
        desktop_dir="$candidate"
        break
    fi
done

if [[ -z "$desktop_dir" ]]; then
    desktop_dir="$HOME/Desktop"
    mkdir -p "$desktop_dir"
fi

shortcut="$desktop_dir/Abot点位标定.desktop"
cat > "$shortcut" <<'DESKTOP'
[Desktop Entry]
Version=1.0
Type=Application
Name=Abot点位标定
Comment=地图键盘标点与导航点位校准
Exec=bash -lc "$HOME/shoot_zhou_ws_ros2/docker/waypoint_tune.sh"
Terminal=true
Categories=Utility;
DESKTOP

chmod +x "$shortcut"
if command -v gio >/dev/null 2>&1; then
    gio set "$shortcut" metadata::trusted true || \
        echo "Could not mark the desktop shortcut as trusted; trust it from the desktop if needed." >&2
else
    echo "gio is unavailable; skipped desktop trust metadata."
fi

echo "Installed desktop shortcut: $shortcut"
