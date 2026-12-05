#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT"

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
exec "$PYTHON" "$ROOT/real_car_desktop_ui.py" --mode "${1:-race}"
