#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
select_ui_python() {
  local candidate
  local candidates=()
  if [[ -n "${SHOOT_UI_PYTHON:-}" ]]; then
    candidates+=("$SHOOT_UI_PYTHON")
  fi
  candidates+=("$HOME/anaconda3/bin/python" "$HOME/miniconda3/bin/python" /usr/bin/python3)

  for candidate in "${candidates[@]}"; do
    [[ -x "$candidate" ]] || continue
    if "$candidate" -c 'import numpy; from PyQt6 import QtCore, QtGui, QtWidgets' >/dev/null 2>&1 ||
       "$candidate" -c 'import numpy; from PyQt5 import QtCore, QtGui, QtWidgets' >/dev/null 2>&1; then
      printf '%s\n' "$candidate"
      return 0
    fi
  done

  echo "未找到同时具备 PyQt6/PyQt5 与 numpy 的 Python；可通过 SHOOT_UI_PYTHON 指定解释器。" >&2
  return 1
}

PYTHON="$(select_ui_python)"
DESKTOP="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
[[ -n "$DESKTOP" ]] || DESKTOP="$HOME/Desktop"
APPLICATIONS="$HOME/.local/share/applications"
UI="$ROOT/real_car_desktop_ui.py"
ICON="$ROOT/icons/shootcar-console.svg"

mkdir -p "$DESKTOP" "$APPLICATIONS"
write_shortcut() {
  local filename="$1" title="$2" mode="$3" output
  for output in "$DESKTOP/$filename" "$APPLICATIONS/$filename"; do
    cat > "$output" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Name=$title
Comment=ShootCar 原生实车控制台（$title）
Exec="$PYTHON" "$UI" --mode $mode
Path=$ROOT
Icon=$ICON
Terminal=false
Categories=Utility;
StartupNotify=true
EOF
    chmod +x "$output"
    gio set "$output" metadata::trusted true 2>/dev/null || true
  done
}

write_shortcut '一键跑全程.desktop' 'ShootCar 一键跑全程' race
write_shortcut '一键建图.desktop' 'ShootCar 一键建图' slam
write_shortcut '射击测试.desktop' 'ShootCar 射击测试' shoot
write_shortcut 'IMU校准.desktop' 'ShootCar IMU校准' imu

echo "桌面快捷方式：$DESKTOP/{一键跑全程.desktop,一键建图.desktop,射击测试.desktop,IMU校准.desktop}"
echo "应用菜单快捷方式：$APPLICATIONS/"
