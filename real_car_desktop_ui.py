#!/usr/bin/env python3
"""Native Qt console for the ShootCar real-car Docker workflow."""
import json
import math
import os
import queue
import re
import shlex
import shutil
import threading
import subprocess
import sys
import time
import urllib.request
from collections import deque
from pathlib import Path

from remote_car_control import (
    RemoteSaveVisionWorker, RemoteSettingsWorker, RemoteStartPreflightWorker, RemoteStatusWorker, RemoteTunnelWorker,
    build_ssh_args, remote_bash_command, remote_root_expression, resolve_remote_configuration,
    run_process, run_remote,
)

import numpy as np

try:
    from PyQt6.QtCore import QProcess, QProcessEnvironment, QThread, QTimer, Qt, pyqtSignal, QPointF, QRectF
    from PyQt6.QtGui import QColor, QImage, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
    from PyQt6.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox,
        QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton, QPlainTextEdit,
        QGridLayout, QProgressBar, QScrollArea, QSizePolicy, QSpinBox, QSplitter,
        QStackedWidget, QTabBar, QTabWidget, QVBoxLayout, QWidget,
    )
    QT_API = "PyQt6"
except ImportError:
    from PyQt5.QtCore import QProcess, QProcessEnvironment, QThread, QTimer, Qt, pyqtSignal, QPointF, QRectF
    from PyQt5.QtGui import QColor, QImage, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
    from PyQt5.QtWidgets import (
        QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox,
        QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton, QPlainTextEdit,
        QGridLayout, QProgressBar, QScrollArea, QSizePolicy, QSpinBox, QSplitter,
        QStackedWidget, QTabBar, QTabWidget, QVBoxLayout, QWidget,
    )
    QT_API = "PyQt5"


def _enum_value(owner, group_name, member_name):
    """Resolve Qt5 flat enums and Qt6 scoped enums through one call site."""
    group = getattr(owner, group_name, None)
    if group is not None and hasattr(group, member_name):
        return getattr(group, member_name)
    return getattr(owner, member_name)


class ElidedLabel(QLabel):
    """One-line label that elides text to its width; optional click-to-expand."""

    def __init__(self, text="", parent=None, clickable=False):
        super().__init__(parent)
        self._full_text = ""
        self._expanded = False
        self._clickable = bool(clickable)
        self._collapsed_height = max(26, self.fontMetrics().height() + 10)
        self.setTextFormat(_enum_value(Qt, "TextFormat", "PlainText"))
        self.setWordWrap(False)
        self.setAlignment(_enum_value(Qt, "AlignmentFlag", "AlignLeft")
                          | _enum_value(Qt, "AlignmentFlag", "AlignVCenter"))
        self.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.setFixedHeight(self._collapsed_height)
        if self._clickable:
            self.setCursor(_enum_value(Qt, "CursorShape", "PointingHandCursor"))
            self.setToolTip("点击展开 / 收起完整内容")
        self.setText(text)

    def fullText(self):
        return self._full_text

    def isExpanded(self):
        return self._expanded

    def setText(self, text):
        self._full_text = "" if text is None else str(text)
        self._refresh_elide()

    def _refresh_elide(self):
        if self._expanded:
            QLabel.setText(self, self._full_text)
            return
        width = max(40, self.width() - 2)
        QLabel.setText(self, self.fontMetrics().elidedText(
            self._full_text, _enum_value(Qt, "TextElideMode", "ElideRight"), width))
        if not self._clickable:
            self.setToolTip(self._full_text if len(self._full_text) > 20 else "")

    def resizeEvent(self, event):
        super().resizeEvent(event)
        self._refresh_elide()

    def mousePressEvent(self, event):
        if not self._clickable:
            super().mousePressEvent(event)
            return
        self._expanded = not self._expanded
        if self._expanded:
            self.setWordWrap(True)
            self.setMaximumHeight(self._collapsed_height * 3)
            self.setMinimumHeight(self._collapsed_height)
            self.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Preferred"))
        else:
            self.setWordWrap(False)
            self.setFixedHeight(self._collapsed_height)
            self.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self._refresh_elide()
        self.updateGeometry()
        event.accept()


class DetachedLogWindow(QWidget):
    """Manually opened full-log window; it never appears on its own."""

    def __init__(self, log_tabs, parent=None):
        super().__init__(parent)
        self.setWindowTitle("ShootCar 完整日志")
        self.setWindowFlag(_enum_value(Qt, "WindowType", "Window"), True)
        self.resize(980, 640)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(8, 8, 8, 8)
        layout.setSpacing(4)
        self.tabs = QTabWidget()
        self.edits = {}
        for title, _logfile in log_tabs:
            edit = QPlainTextEdit()
            edit.setObjectName("logView")
            edit.setReadOnly(True)
            edit.setMaximumBlockCount(12000)
            edit.setLineWrapMode(_enum_value(QPlainTextEdit, "LineWrapMode", "WidgetWidth"))
            self.tabs.addTab(edit, title)
            self.edits[title] = edit
        layout.addWidget(self.tabs)

    def populate(self, contents):
        for title, text in contents.items():
            edit = self.edits.get(title)
            if edit is None:
                continue
            edit.setPlainText(text or "")
            bar = edit.verticalScrollBar()
            bar.setValue(bar.maximum())

    def append(self, title, text):
        edit = self.edits.get(title)
        if edit is None:
            return
        edit.appendPlainText(text.rstrip("\n"))
        edit.verticalScrollBar().setValue(edit.verticalScrollBar().maximum())

    def clear(self):
        for edit in self.edits.values():
            edit.clear()

ROOT = Path(__file__).resolve().parent
BRIDGE = "http://127.0.0.1:8766"
VISION_SETTINGS_PATH = ROOT / "real_maps" / "vision_settings.json"
UI_FONT_FAMILY = "Microsoft YaHei UI"
UI_FONT_STACK = f"'{UI_FONT_FAMILY}','Segoe UI','Noto Sans CJK SC',sans-serif"
MONO_FONT_STACK = "'Cascadia Mono','Consolas','Courier New',monospace"
BUTTON_MIN_HEIGHT = 32
CANVAS_MIN_HEIGHT = 120
LOG_DRAWER_HEIGHT = 160
DEFAULT_VISION_SETTINGS = {
    "video_device": "/dev/video0", "tag_size": 0.07, "target_rate": 50.0,
    "apply_v4l2": False, "exposure_mode": "", "exposure_absolute": 156,
    "show_crosshair": True, "crosshair_offset_x": 0, "crosshair_offset_y": 0,
}


def _bounded_float(value, default, minimum, maximum):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(number):
        return default
    return min(maximum, max(minimum, number))


def _bounded_int(value, default, minimum, maximum):
    try:
        number = int(value)
    except (TypeError, ValueError):
        return default
    return min(maximum, max(minimum, number))


def _parse_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        lowered = value.strip().lower()
        if lowered in ("1", "true", "yes", "on"):
            return True
        if lowered in ("0", "false", "no", "off", ""):
            return False
    return None


def apply_app_font(app):
    """Apply the shared UI font; factored out so the main() path stays testable."""
    font = app.font()
    font.setFamily(UI_FONT_FAMILY)
    font.setPointSize(9)
    app.setFont(font)


def normalize_vision_settings(values):
    values = values if isinstance(values, dict) else {}
    device = values.get("video_device", "/dev/video0")
    device = str(device).strip() if device is not None else ""
    mode = str(values.get("exposure_mode", ""))
    if mode not in ("", "1", "3"):
        mode = ""
    apply_v4l2 = _parse_bool(values.get("apply_v4l2", False))
    show_crosshair = _parse_bool(values.get("show_crosshair", True))
    return {
        "video_device": device or "/dev/video0",
        "tag_size": _bounded_float(values.get("tag_size"), 0.07, 0.0200, 0.2000),
        "target_rate": _bounded_float(values.get("target_rate"), 50.0, 5.0, 60.0),
        "apply_v4l2": False if apply_v4l2 is None else apply_v4l2,
        "exposure_mode": mode,
        "exposure_absolute": _bounded_int(values.get("exposure_absolute"), 156, 1, 5000),
        "show_crosshair": True if show_crosshair is None else show_crosshair,
        "crosshair_offset_x": _bounded_int(values.get("crosshair_offset_x"), 0, -200, 200),
        "crosshair_offset_y": _bounded_int(values.get("crosshair_offset_y"), 0, -200, 200),
    }


def apply_vision_environment_overrides(values, environ=None):
    environ = os.environ if environ is None else environ
    merged = dict(values) if isinstance(values, dict) else {}
    fields = {
        "VIDEO_DEVICE": "video_device", "TAG_SIZE": "tag_size", "TARGET_RATE": "target_rate",
        "CAMERA_APPLY_V4L2": "apply_v4l2", "CAMERA_EXPOSURE_AUTO": "exposure_mode",
        "CAMERA_EXPOSURE_ABSOLUTE": "exposure_absolute",
    }
    for env_name, key in fields.items():
        if env_name not in environ:
            continue
        value = environ[env_name]
        if key == "apply_v4l2":
            parsed = _parse_bool(value)
            if parsed is not None:
                merged[key] = parsed
        elif key == "video_device":
            if str(value).strip():
                merged[key] = value
        elif key == "exposure_mode":
            if value in ("", "1", "3"):
                merged[key] = value
        elif key == "exposure_absolute":
            try:
                merged[key] = int(value)
            except (TypeError, ValueError):
                pass
        else:
            try:
                merged[key] = float(value)
            except (TypeError, ValueError):
                pass
    return normalize_vision_settings(merged)


def load_vision_settings(path=None, include_environment=True):
    settings_path = Path(path) if path is not None else VISION_SETTINGS_PATH
    try:
        raw = json.loads(settings_path.read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        raw = {}
    merged = dict(DEFAULT_VISION_SETTINGS)
    if isinstance(raw, dict):
        merged.update(raw)
    if include_environment:
        env_values = {
            "video_device": os.environ.get("VIDEO_DEVICE"),
            "tag_size": os.environ.get("TAG_SIZE"),
            "target_rate": os.environ.get("TARGET_RATE"),
            "apply_v4l2": os.environ.get("CAMERA_APPLY_V4L2"),
            "exposure_mode": os.environ.get("CAMERA_EXPOSURE_AUTO"),
            "exposure_absolute": os.environ.get("CAMERA_EXPOSURE_ABSOLUTE"),
        }
        for key, value in env_values.items():
            if value is None:
                continue
            if key == "apply_v4l2":
                parsed = _parse_bool(value)
                if parsed is not None:
                    merged[key] = parsed
            elif key == "video_device":
                if value.strip():
                    merged[key] = value
            elif key == "exposure_mode":
                if value in ("", "1", "3"):
                    merged[key] = value
            elif key == "exposure_absolute":
                try:
                    merged[key] = int(value)
                except ValueError:
                    pass
            else:
                try:
                    merged[key] = float(value)
                except ValueError:
                    pass
    return normalize_vision_settings(merged)


def save_vision_settings(settings, path=None):
    settings_path = Path(path) if path is not None else VISION_SETTINGS_PATH
    settings_path.parent.mkdir(parents=True, exist_ok=True)
    temporary_path = settings_path.with_name(settings_path.name + ".tmp")
    try:
        temporary_path.write_text(
            json.dumps(normalize_vision_settings(settings), ensure_ascii=False, indent=2) + "\n",
            encoding="utf-8",
        )
        temporary_path.replace(settings_path)
    except OSError:
        try:
            temporary_path.unlink()
        except OSError:
            pass
        raise


def map_v4l2_control_names(listing):
    lines = (listing or "").splitlines()

    def supported(name):
        pattern = re.compile(r"^\s*" + re.escape(name) + r"(?:\s|$)")
        return any(pattern.search(line) for line in lines)

    auto_name = next((name for name in ("auto_exposure", "exposure_auto") if supported(name)), None)
    absolute_name = next(
        (name for name in ("exposure_time_absolute", "exposure_absolute") if supported(name)), None
    )
    return auto_name, absolute_name


class TelemetryWorker(QThread):
    received = pyqtSignal(dict)

    def __init__(self, bridge_url=BRIDGE, parent=None):
        super().__init__(parent)
        self.bridge_url = bridge_url.rstrip("/")
        self._stop_event = threading.Event()
        self._active_event = threading.Event()
        self._lock = threading.Lock()
        self._response = None

    def set_active(self, active):
        if active:
            self._active_event.set()
        else:
            self._active_event.clear()
            self._close_response()

    def _close_response(self):
        with self._lock:
            resp = self._response
            self._response = None
        if resp is not None:
            try:
                resp.close()
            except Exception:
                pass

    def stop(self):
        self.requestInterruption()
        self._stop_event.set()
        self._active_event.set()
        self._close_response()

    def run(self):
        map_version = None
        cached_map = None
        while not self.isInterruptionRequested() and not self._stop_event.is_set():
            if not self._active_event.is_set():
                map_version = None
                cached_map = None
                self._stop_event.wait(0.25)
                continue
            try:
                url = self.bridge_url + "/api/telemetry"
                if map_version is not None:
                    url += "?map_version={}".format(map_version)
                response = urllib.request.urlopen(url, timeout=1.2)
                with self._lock:
                    self._response = response
                try:
                    raw = response.read()
                finally:
                    self._close_response()
                if self._stop_event.is_set():
                    break
                data = json.loads(raw)
                current_version = data.get("map_version")
                if current_version is not None and current_version != map_version:
                    map_version = current_version
                    cached_map = data.get("map")
                elif data.get("map") is not None:
                    cached_map = data["map"]
                data["map"] = cached_map
                self.received.emit(data)
            except Exception:
                map_version = None
                cached_map = None
            self._stop_event.wait(0.5)


class CameraWorker(QThread):
    frame = pyqtSignal(bytes)
    state = pyqtSignal(str)

    def __init__(self, bridge_url=BRIDGE, parent=None):
        super().__init__(parent)
        self.bridge_url = bridge_url.rstrip("/")
        self._stop_event = threading.Event()
        self._active_event = threading.Event()
        self._lock = threading.Lock()
        self._response = None

    def set_active(self, active):
        if active:
            self._active_event.set()
        else:
            self._active_event.clear()
            self._close_response()

    def _close_response(self):
        with self._lock:
            resp = self._response
            self._response = None
        if resp is not None:
            try:
                resp.close()
            except Exception:
                pass

    def stop(self):
        self.requestInterruption()
        self._stop_event.set()
        self._active_event.set()
        self._close_response()

    def run(self):
        while not self.isInterruptionRequested() and not self._stop_event.is_set():
            if not self._active_event.is_set():
                self._stop_event.wait(0.25)
                continue
            try:
                self.state.emit("正在连接遥测桥相机流…")
                response = urllib.request.urlopen(self.bridge_url + "/stream/camera.mjpg", timeout=2.5)
                with self._lock:
                    self._response = response
                try:
                    buf = bytearray()
                    while not self.isInterruptionRequested() and not self._stop_event.is_set() and self._active_event.is_set():
                        chunk = response.read(4096)
                        if not chunk:
                            break
                        buf.extend(chunk)
                        latest_jpeg = None
                        while True:
                            start = buf.find(b"\xff\xd8")
                            end = buf.find(b"\xff\xd9", start + 2) if start >= 0 else -1
                            if start < 0:
                                if len(buf) > 2:
                                    del buf[:-1]
                                break
                            if end < 0:
                                if start:
                                    del buf[:start]
                                break
                            latest_jpeg = bytes(buf[start:end + 2])
                            del buf[:end + 2]
                        if latest_jpeg is not None:
                            self.frame.emit(latest_jpeg)
                finally:
                    self._close_response()
            except Exception:
                if self._stop_event.is_set() or not self._active_event.is_set():
                    continue
                self.state.emit(f"等待相机/遥测桥（{self.bridge_url}）")
                self._stop_event.wait(1.0)


class ImuMonitorPanel(QWidget):
    SERIES_COLORS = (QColor("#ff5c68"), QColor("#54d98c"), QColor("#4e9cff"))

    def __init__(self, parent=None):
        super().__init__(parent)
        self.samples = deque()
        self.last_sample_time = None
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw_unwrapped = 0.0
        self.yaw_zero = 0.0
        self.orientation_initialized = False
        self.frame_count = 0
        self.window_seconds = 10
        self.paused = False
        self._last_ui_refresh = 0.0
        self.metric_values = {}

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)
        cards = QGridLayout()
        cards.setSpacing(4)
        for index, title in enumerate((
            "横滚 Roll (°)", "俯仰 Pitch (°)", "航向 Yaw (°)", "采样率 (Hz)",
            "角速度 X (°/s)", "角速度 Y (°/s)", "角速度 Z (°/s)", "校准状态",
        )):
            card = QGroupBox(title)
            card.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
            card_layout = QVBoxLayout(card)
            card_layout.setContentsMargins(3, 2, 3, 3)
            card_layout.setSpacing(0)
            value = QLabel("--")
            value.setObjectName("numeric")
            value.setAlignment(_enum_value(Qt, "AlignmentFlag", "AlignCenter"))
            value.setStyleSheet("font-size:16px;font-weight:700;color:#eaf2fa;padding:0")
            card_layout.addWidget(value)
            cards.addWidget(card, index // 4, index % 4)
            self.metric_values[title] = value
        layout.addLayout(cards)

        toolbar = QHBoxLayout()
        toolbar.setSpacing(4)
        toolbar.addWidget(QLabel("波形"))
        self.plot_mode = QComboBox()
        self.plot_mode.addItems(("姿态角", "角速度"))
        self.plot_mode.setMinimumHeight(28)
        toolbar.addWidget(self.plot_mode)
        toolbar.addWidget(QLabel("时间窗"))
        self.time_window = QComboBox()
        self.time_window.addItems(("5s", "10s", "30s", "60s"))
        self.time_window.setCurrentText("10s")
        self.time_window.setMinimumHeight(28)
        self.time_window.currentTextChanged.connect(self._set_time_window)
        toolbar.addWidget(self.time_window)
        self.axis_checks = []
        for axis in ("X", "Y", "Z"):
            check = QCheckBox(axis)
            check.setChecked(True)
            check.stateChanged.connect(lambda _state: self._refresh_waveform())
            self.axis_checks.append(check)
            toolbar.addWidget(check)
        self.pause_button = QPushButton("暂停波形")
        self.pause_button.setCheckable(True)
        self.pause_button.setMinimumHeight(28)
        self.pause_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Fixed"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.pause_button.toggled.connect(self._set_paused)
        toolbar.addWidget(self.pause_button)
        clear_button = QPushButton("清空")
        clear_button.setMinimumHeight(28)
        clear_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Fixed"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        clear_button.clicked.connect(self.clear_waveform)
        toolbar.addWidget(clear_button)
        toolbar.addStretch(1)
        layout.addLayout(toolbar)

        self.waveform = ImuWaveformWidget(self)
        self.waveform.setMinimumHeight(CANVAS_MIN_HEIGHT)
        self.waveform.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Expanding"))
        layout.addWidget(self.waveform, 1)
        stats = QHBoxLayout()
        stats.setSpacing(0)
        self.stats_values = {}
        for title in ("接收帧数", "Yaw 漂移 (°/min)", "Gz 均值 (°/s)", "Gz 标准差 (°/s)"):
            label = QLabel(f"{title}：--")
            label.setObjectName("numeric")
            label.setStyleSheet("color:#bdcad8;padding:0 8px;font-size:11px")
            label.setFixedHeight(22)
            label.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
            stats.addWidget(label, 1)
            self.stats_values[title] = label
        layout.addLayout(stats)
        self.plot_mode.currentIndexChanged.connect(self._refresh_waveform)

    def _set_time_window(self, value):
        self.window_seconds = int(value.rstrip("s"))
        self._refresh_waveform()

    def _set_paused(self, paused):
        self.paused = paused
        self.pause_button.setText("继续波形" if paused else "暂停波形")
        if not paused:
            self._refresh_waveform()

    def set_calibration_status(self, status):
        self.metric_values["校准状态"].setText(status)

    def zero_yaw(self):
        self.yaw_zero = self.yaw_unwrapped
        self._refresh_values()

    def clear_waveform(self):
        self.samples.clear()
        self._refresh_waveform()
        self._refresh_values()

    def reset_stream(self):
        self.samples.clear()
        self.last_sample_time = None
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw_unwrapped = 0.0
        self.yaw_zero = 0.0
        self.orientation_initialized = False
        self.frame_count = 0
        for title in ("横滚 Roll (°)", "俯仰 Pitch (°)", "航向 Yaw (°)", "采样率 (Hz)",
                      "角速度 X (°/s)", "角速度 Y (°/s)", "角速度 Z (°/s)"):
            self.metric_values[title].setText("--")
        for title in self.stats_values:
            self.stats_values[title].setText(f"{title}：--")
        self._refresh_waveform()

    def add_sample(self, ax, ay, az, gx, gy, gz):
        self.frame_count += 1
        now = time.monotonic()
        dt = 0.0 if self.last_sample_time is None else min(0.1, max(0.0, now - self.last_sample_time))
        self.last_sample_time = now
        roll_acc = math.degrees(math.atan2(ay, az))
        pitch_acc = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        gx_deg, gy_deg, gz_deg = map(math.degrees, (gx, gy, gz))
        if not self.orientation_initialized:
            self.roll, self.pitch = roll_acc, pitch_acc
            self.orientation_initialized = True
        else:
            alpha = 0.98
            self.roll = alpha * (self.roll + gx_deg * dt) + (1.0 - alpha) * roll_acc
            self.pitch = alpha * (self.pitch + gy_deg * dt) + (1.0 - alpha) * pitch_acc
            self.yaw_unwrapped += gz_deg * dt
        self.samples.append((now, self.roll, self.pitch, self.yaw_unwrapped, gx_deg, gy_deg, gz_deg))
        while self.samples and now - self.samples[0][0] > 60.0:
            self.samples.popleft()
        if now - self._last_ui_refresh >= 0.10:
            self._last_ui_refresh = now
            self._refresh_values()
            self._refresh_waveform()

    def _refresh_values(self):
        now = time.monotonic()
        recent = [sample for sample in self.samples if now - sample[0] <= 1.0]
        rate = (len(recent) - 1) / max(1e-3, recent[-1][0] - recent[0][0]) if len(recent) > 1 else 0.0
        yaw = (self.yaw_unwrapped - self.yaw_zero + 180.0) % 360.0 - 180.0
        values = (self.roll, self.pitch, yaw, rate)
        for title, value in zip(("横滚 Roll (°)", "俯仰 Pitch (°)", "航向 Yaw (°)", "采样率 (Hz)"), values):
            self.metric_values[title].setText(f"{value:.1f}")
        if self.samples:
            for title, value in zip(("角速度 X (°/s)", "角速度 Y (°/s)", "角速度 Z (°/s)"), self.samples[-1][4:7]):
                self.metric_values[title].setText(f"{value:.2f}")
            mean_gz = sum(sample[6] for sample in self.samples) / len(self.samples)
            std_gz = math.sqrt(sum((sample[6] - mean_gz) ** 2 for sample in self.samples) / len(self.samples))
            drift = 0.0
            if len(self.samples) > 1:
                t0 = self.samples[0][0]
                mean_t = sum(sample[0] - t0 for sample in self.samples) / len(self.samples)
                mean_yaw = sum(sample[3] for sample in self.samples) / len(self.samples)
                variance_t = sum(((sample[0] - t0) - mean_t) ** 2 for sample in self.samples)
                if variance_t > 0:
                    drift = 60.0 * sum(((sample[0] - t0) - mean_t) * (sample[3] - mean_yaw)
                                       for sample in self.samples) / variance_t
            self.stats_values["接收帧数"].setText(f"接收帧数：{self.frame_count}")
            self.stats_values["Yaw 漂移 (°/min)"].setText(f"Yaw 漂移：{drift:.2f} °/min")
            self.stats_values["Gz 均值 (°/s)"].setText(f"Gz 均值：{mean_gz:.3f} °/s")
            self.stats_values["Gz 标准差 (°/s)"].setText(f"Gz 标准差：{std_gz:.3f} °/s")

    def _refresh_waveform(self):
        if not self.paused:
            self.waveform.set_samples(self.samples, self.window_seconds, self.plot_mode.currentIndex(),
                                      [check.isChecked() for check in self.axis_checks])


class ImuWaveformWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.samples = ()
        self.window_seconds = 10
        self.mode = 0
        self.axes = (True, True, True)
        self.setMinimumHeight(CANVAS_MIN_HEIGHT)
        self.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Expanding"))

    def set_samples(self, samples, window_seconds, mode, axes):
        self.samples = tuple(samples)
        self.window_seconds = window_seconds
        self.mode = mode
        self.axes = tuple(axes)
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(_enum_value(QPainter, "RenderHint", "Antialiasing"))
        painter.fillRect(self.rect(), QColor("#0e151e"))
        area = self.rect().adjusted(48, 14, -16, -28)
        painter.setPen(QPen(QColor("#263443"), 1))
        for row in range(5):
            y = area.top() + area.height() * row / 4.0
            painter.drawLine(area.left(), int(y), area.right(), int(y))
        for col in range(5):
            x = area.left() + area.width() * col / 4.0
            painter.drawLine(int(x), area.top(), int(x), area.bottom())
        end = self.samples[-1][0] if self.samples else 0.0
        visible = [sample for sample in self.samples if end - sample[0] <= self.window_seconds]
        if not visible:
            painter.setPen(QColor("#8795a4"))
            painter.drawText(area, _enum_value(Qt, "AlignmentFlag", "AlignCenter"), "等待 IMU 数据…")
            return
        indices = (1, 2, 3) if self.mode == 0 else (4, 5, 6)
        series = [[sample[index] if self.mode == 0 else sample[index]
                   for sample in visible] for index in indices]
        if self.mode == 0:
            series[2] = [(value - self.parent().yaw_zero + 180.0) % 360.0 - 180.0
                         for value in series[2]]
        max_abs = max((abs(value) for values in series for value in values), default=0.0)
        limit = max(45.0, min(180.0, max_abs * 1.15)) if self.mode == 0 else max(5.0, max_abs * 1.2)
        painter.setPen(QColor("#9aaaba"))
        painter.drawText(4, int(area.top() + 5), f"+{limit:.0f}")
        painter.drawText(12, int(area.center().y() + 4), "0")
        painter.drawText(4, int(area.bottom()), f"-{limit:.0f}")
        painter.drawText(area.left(), self.height() - 6, f"-{self.window_seconds}s")
        painter.drawText(area.right() - 24, self.height() - 6, "现在")
        for axis, values in enumerate(series):
            if not self.axes[axis]:
                continue
            points = [QPointF(area.left() + area.width() * (sample[0] - (end - self.window_seconds)) / self.window_seconds,
                              area.center().y() - value / limit * area.height() * 0.46)
                      for sample, value in zip(visible, values)]
            if len(points) < 2:
                continue
            path = QPainterPath(points[0])
            for index in range(1, len(points) - 1):
                midpoint = (points[index] + points[index + 1]) / 2
                path.quadTo(points[index], midpoint)
            path.lineTo(points[-1])
            painter.setPen(QPen(self.parent().SERIES_COLORS[axis], 2))
            painter.drawPath(path)


class MapCanvas(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(260, CANVAS_MIN_HEIGHT)
        self.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Expanding"))
        self.telemetry = {}
        self.zoom = 1.0
        self.center = None
        self.map_image = None
        self.map_key = None
        self.setFocusPolicy(_enum_value(Qt, "FocusPolicy", "StrongFocus"))

    def set_telemetry(self, data):
        grid = data.get("map")
        if grid:
            width = int(grid.get("width", 0))
            height = int(grid.get("height", 0))
            key = (data.get("map_version"), width, height)
            if key != self.map_key and width > 0 and height > 0:
                cells = np.asarray(grid.get("data", []), dtype=np.int16)
                if cells.size >= width * height:
                    cells = cells[:width * height].reshape((height, width))
                    shades = np.where(
                        cells < 0,
                        28,
                        245 - np.clip(cells, 0, 100) * 1.8,
                    ).astype(np.uint8)
                    pixels = np.ascontiguousarray(np.flipud(shades))
                    self.map_image = QImage(
                        pixels.data, width, height, int(pixels.strides[0]),
                        _enum_value(QImage, "Format", "Format_Grayscale8"),
                    ).copy()
                    self.map_key = key
        self.telemetry = data
        self.update()

    def wheelEvent(self, event):
        self.zoom = max(0.4, min(8.0, self.zoom * (1.15 if event.angleDelta().y() > 0 else 1 / 1.15)))
        self.update()

    def mousePressEvent(self, event):
        if event.button() == _enum_value(Qt, "MouseButton", "RightButton"):
            self.center = None
            self.zoom = 1.0
            self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(_enum_value(QPainter, "RenderHint", "Antialiasing"))
        p.fillRect(self.rect(), QColor("#111821"))
        data = self.telemetry
        grid = data.get("map")
        pose = data.get("pose")
        if not grid:
            p.setPen(QColor("#94a3b8"))
            p.drawText(self.rect(), _enum_value(Qt, "AlignmentFlag", "AlignCenter"), "等待地图遥测…\n右键复位 · 滚轮缩放")
            return
        w, h, res = int(grid.get("width", 0)), int(grid.get("height", 0)), float(grid.get("resolution", 0.05))
        origin = grid.get("origin") or {"x": 0, "y": 0}
        if not w or not h or res <= 0 or self.map_image is None:
            return
        image = self.map_image
        world_w, world_h = w * res, h * res
        scale = min((self.width() - 40) / world_w, (self.height() - 40) / world_h) * self.zoom
        pxw, pxh = world_w * scale, world_h * scale
        if self.center is None:
            ox, oy = self.width() / 2 - pxw / 2, self.height() / 2 - pxh / 2
        else:
            cx, cy = self.center
            ox = self.width() / 2 - (cx - origin["x"]) * scale
            oy = self.height() / 2 + (cy - origin["y"]) * scale
        def screen(x, y):
            return QPointF(ox + (x - origin["x"]) * scale, oy + pxh - (y - origin["y"]) * scale)
        p.drawImage(QRectF(ox, oy, pxw, pxh), image)
        path = data.get("path") or []
        if len(path) > 1:
            p.setPen(QPen(QColor("#39d5e5"), 2.5))
            p.drawPolyline(QPolygonF([screen(float(x), float(y)) for x, y in path]))
        if pose:
            yaw = float(pose.get("yaw", 0))
            px, py = float(pose.get("x", 0)), float(pose.get("y", 0))
            p.setPen(QPen(QColor("#ff5364"), 1.5))
            p.setBrush(QColor("#ff5364"))
            for sx, sy in data.get("scan", []):
                wx = px + sx * math.cos(yaw) - sy * math.sin(yaw)
                wy = py + sx * math.sin(yaw) + sy * math.cos(yaw)
                q = screen(wx, wy)
                p.drawEllipse(q, 2.0, 2.0)
            c = screen(px, py)
            p.save()
            p.translate(c)
            p.rotate(-math.degrees(yaw))
            p.setPen(QPen(QColor("#8be28b"), 2))
            p.setBrush(QColor(40, 110, 65, 210))
            p.drawRoundedRect(QRectF(-0.12 * scale, -0.15 * scale, 0.40 * scale, 0.30 * scale), 4, 4)
            p.setBrush(QColor("#f6c85f"))
            p.drawPolygon(QPolygonF([QPointF(0.30 * scale, 0), QPointF(0.18 * scale, -0.055 * scale), QPointF(0.18 * scale, 0.055 * scale)]))
            p.restore()
            if self.center is None:
                self.center = (px, py)
        p.setPen(QColor("#9eabb9"))
        p.drawText(12, 22, f"{pose.get('frame', 'map') if pose else 'map'} · {w}×{h} · {res:.3f} m/格 · 滚轮缩放 / 右键复位")


class CrosshairCamera(QLabel):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.show_crosshair = True
        self.offset_x = 0
        self.offset_y = 0

    def set_crosshair(self, show=None, offset_x=None, offset_y=None):
        if show is not None:
            self.show_crosshair = bool(show)
        if offset_x is not None:
            self.offset_x = int(offset_x)
        if offset_y is not None:
            self.offset_y = int(offset_y)
        self.update()

    def paintEvent(self, event):
        super().paintEvent(event)
        if self.pixmap() is None or not self.show_crosshair:
            return
        painter = QPainter(self)
        painter.setPen(QPen(QColor(255, 72, 72, 210), 2))
        cx = self.width() // 2 + self.offset_x
        cy = self.height() // 2 + self.offset_y
        painter.drawLine(cx - 18, cy, cx + 18, cy)
        painter.drawLine(cx, cy - 18, cx, cy + 18)


def _build_remote_v4l2_script(container_name, image, arguments):
    container = shlex.quote(str(container_name))
    image = shlex.quote(str(image))
    args = " ".join(shlex.quote(str(value)) for value in arguments)
    return (
        f"container_name={container}; image={image}; "
        "run_v4l2() { "
        'if [[ "$(docker inspect --format {{.State.Running}} "$container_name" 2>/dev/null)" == true ]]; then '
        'docker exec "$container_name" v4l2-ctl "$@"; '
        'elif command -v v4l2-ctl >/dev/null 2>&1; then v4l2-ctl "$@"; '
        'else docker run --rm --privileged --network=none -v /dev:/dev '
        '--entrypoint v4l2-ctl "$image" "$@"; fi; }; '
        f"run_v4l2 {args}"
    )


def run_v4l2_command(device, arguments, remote_config=None, container_name=None, image=None, timeout=5):
    container_name = container_name or os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
    image = image or os.environ.get("SHOOT_ZHOU_IMAGE", "shoot_zhou_real:jazzy")
    if remote_config:
        script = _build_remote_v4l2_script(container_name, image, ["-d", device, *arguments])
        return run_remote(remote_config, remote_bash_command(script), timeout=timeout)

    try:
        state = run_process(
            ["docker", "inspect", "--format", "{{.State.Running}}", container_name],
            capture_output=True, text=True, timeout=3, check=False,
        )
    except (OSError, subprocess.TimeoutExpired):
        state = None
    if state is not None and state.returncode == 0 and state.stdout.strip().lower() == "true":
        command = ["docker", "exec", container_name, "v4l2-ctl", "-d", device, *arguments]
    elif shutil.which("v4l2-ctl"):
        command = ["v4l2-ctl", "-d", device, *arguments]
    else:
        command = ["docker", "run", "--rm", "--privileged", "--network=none", "-v", "/dev:/dev",
                   "--entrypoint", "v4l2-ctl", image, "-d", device, *arguments]
    return run_process(command, capture_output=True, text=True, timeout=timeout, check=False)


class V4L2ExposureWorker(QThread):
    completed = pyqtSignal(str, bool, str)

    def __init__(self, device, mode, absolute_value, remote_config=None, parent=None):
        super().__init__(parent)
        self.device = device
        self.mode = mode
        self.absolute_value = absolute_value
        self.remote_config = dict(remote_config) if remote_config else None
        self.container_name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        self.image = os.environ.get("SHOOT_ZHOU_IMAGE", "shoot_zhou_real:jazzy")

    def _run_v4l2(self, arguments):
        return run_v4l2_command(
            self.device, arguments, self.remote_config, self.container_name, self.image, timeout=5
        )

    def run(self):
        try:
            listed = self._run_v4l2(["--list-ctrls"])
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.completed.emit("exposure", False, f"读取 {self.device} 控件失败：{exc}")
            return
        if listed.returncode != 0:
            detail = (listed.stderr or listed.stdout).strip()
            self.completed.emit("exposure", False, f"读取 {self.device} 控件失败：{detail}")
            return
        auto_name, absolute_name = map_v4l2_control_names(listed.stdout + "\n" + listed.stderr)
        controls = []
        warnings = []
        if self.mode in ("1", "3"):
            if auto_name:
                controls.append(f"{auto_name}={self.mode}")
            else:
                warnings.append("摄像头未提供 auto_exposure/exposure_auto")
        if self.mode == "1":
            if absolute_name:
                controls.append(f"{absolute_name}={self.absolute_value}")
            else:
                warnings.append("摄像头未提供 exposure_time_absolute/exposure_absolute")
        if not controls:
            self.completed.emit("exposure", not warnings, "；".join(warnings) or "曝光模式为保持默认，未修改控件")
            return
        try:
            applied = self._run_v4l2([f"--set-ctrl={','.join(controls)}"])
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.completed.emit("exposure", False, f"实时应用曝光失败：{exc}")
            return
        details = [part.strip() for part in (applied.stdout, applied.stderr) if part.strip()]
        details.extend(warnings)
        if applied.returncode != 0:
            self.completed.emit("exposure", False, "实时应用曝光失败：" + ("；".join(details) or f"退出码 {applied.returncode}"))
        else:
            message = "已应用 " + ", ".join(controls)
            if details:
                message += "；" + "；".join(details)
            self.completed.emit("exposure", not warnings, message)


class ClueDetectionWorker(QThread):
    completed = pyqtSignal(str, bool, str)

    def __init__(self, container_name, remote_config=None, parent=None):
        super().__init__(parent)
        self.container_name = container_name
        self.remote_config = dict(remote_config) if remote_config else None

    def run(self):
        if self.remote_config:
            name = shlex.quote(str(self.container_name))
            clue = "source /opt/ros/jazzy/setup.bash && source /ws/ros2_ws/install/setup.bash && ros2 service call /clue_detection std_srvs/srv/Trigger '{}'"
            script = (
                f'name={name}; state=$(docker inspect --format {{{{.State.Running}}}} "$name" 2>/dev/null || true); '
                'if [[ "$state" != true ]]; then echo unavailable >&2; exit 4; fi; '
                f'docker exec "$name" bash -lc {shlex.quote(clue)}'
            )
            try:
                result = run_remote(self.remote_config, remote_bash_command(script), timeout=10)
            except (OSError, subprocess.TimeoutExpired) as exc:
                self.completed.emit("clue", False, f"线索识别服务调用失败：{exc}")
                return
            output = "\n".join(part.strip() for part in (result.stdout, result.stderr) if part.strip())
            if result.returncode == 4:
                self.completed.emit("clue", False, "容器未运行，请先点“连接驱动”。")
            else:
                self.completed.emit("clue", result.returncode == 0, output or f"服务调用退出码 {result.returncode}")
            return

        try:
            state = run_process(
                ["docker", "inspect", "--format", "{{.State.Running}}", self.container_name],
                capture_output=True, text=True, timeout=3, check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.completed.emit("clue", False, f"检查容器状态失败：{exc}")
            return
        if state.returncode != 0:
            detail = (state.stderr or state.stdout).strip()
            if any(marker in detail.lower() for marker in ("no such object", "no such container")):
                self.completed.emit("clue", False, "容器未运行，请先点“连接驱动”。")
            else:
                self.completed.emit("clue", False, f"检查容器 {self.container_name} 失败：{detail}")
            return
        if state.stdout.strip().lower() != "true":
            self.completed.emit("clue", False, "容器未运行，请先点“连接驱动”。")
            return
        command = "source /opt/ros/jazzy/setup.bash && source /ws/ros2_ws/install/setup.bash && ros2 service call /clue_detection std_srvs/srv/Trigger '{}'"
        try:
            result = run_process(
                ["docker", "exec", self.container_name, "bash", "-lc", command],
                capture_output=True, text=True, timeout=10, check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.completed.emit("clue", False, f"线索识别服务调用失败：{exc}")
            return
        output = "\n".join(part.strip() for part in (result.stdout, result.stderr) if part.strip())
        self.completed.emit("clue", result.returncode == 0, output or f"服务调用退出码 {result.returncode}")


class MainWindow(QMainWindow):
    MODE_NAMES = {"race": "一键跑全程", "slam": "一键建图", "imu": "IMU 校准", "shoot": "射击测试"}
    FAILURE_KEYWORDS = {
        "底盘": ("abot_base_driver", "base_driver", "/dev/abot"),
        "底盘串口": ("abot_base_driver", "base_driver", "/dev/abot"),
        "IMU 已校准": ("abot_imu_filter", "imu_filter", "imu"),
        "IMU": ("abot_imu_filter", "imu_filter", "imu"),
        "A1 雷达": ("rplidar", "sllidar", "/dev/rplidar"),
        "相机": ("v4l2_camera", "/dev/video", "camera"),
        "Nav2": ("nav2", "bt_navigator", "controller_server", "planner_server", "lifecycle_manager"),
        "SLAM": ("slam_toolbox", "async_slam_toolbox_node"),
        "视觉": ("shoot_target_detector", "shoot_clue_detection"),
        "主控": ("shoot_control", "competition_node"),
        "射击串口": ("abot_shoot_driver", "/dev/shoot", "shooter"),
    }

    TAB_ORDER = ("race", "slam", "imu", "shoot")
    LOG_TABS = (("底盘/IMU", "hardware.log"), ("雷达/Nav2/SLAM", "nav.log"),
                ("视觉/相机", "vision.log"), ("主控", "control.log"), ("遥测桥", "bridge.log"))

    def __init__(self, mode, remote_config=None, remote_config_error="", worker_factories=None):
        super().__init__()
        if mode not in self.TAB_ORDER:
            raise ValueError(f"Unsupported initial mode: {mode}")
        self.current_tab = mode
        self.remote_config = dict(remote_config) if remote_config and remote_config.get("remote") else None
        self.is_remote = self.remote_config is not None
        self.remote_config_error = remote_config_error
        self.bridge_port = self.remote_config["bridge_port"] if self.is_remote else 8766
        self.bridge_url = f"http://127.0.0.1:{self.bridge_port}"
        self.container_name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        self.worker_factories = {"status": RemoteStatusWorker, "tunnel": RemoteTunnelWorker,
            "preflight": RemoteStartPreflightWorker, "settings": RemoteSettingsWorker,
            "telemetry": TelemetryWorker, "camera": CameraWorker, "process": QProcess}
        if worker_factories:
            self.worker_factories.update(worker_factories)
        self.remote_status, self.remote_logs = {}, {}
        self.remote_video_devices = []
        self.remote_connection_state, self.tunnel_state = "等待 SSH", "未启用"
        self.remote_status_worker = self.remote_tunnel_worker = None
        self.remote_settings_ready = False
        self.remote_start_worker = None
        self.remote_start_pending = self.remote_start_cancelled = False
        self._pending_task_generation = 0
        self._last_status_at = None
        self._vision_workers, self.remote_workers = [], []
        self.vision_settings = load_vision_settings()
        self.process = None
        self.action_mode = self.running_task_mode = self.pending_task_mode = None
        self.task_owned_by_window = False
        self.pending_stop_action = None
        self._cleanup_done = self._cleanup_running = False
        self._process_stdout_buffer = ""
        self.process_stop_requested = self.race_ready_for_go = self.auto_start_pending = False
        self.readiness_text = ""
        self.calibration_started_at = None
        self.imu_calibration_status, self.imu_stage = "未校准", "静止采样"
        self.teleop_keys = set()
        self._teleop_post_lock = threading.Lock()
        self._teleop_pending_cmd = None
        self._teleop_post_active = False
        self.teleop_linear_speed, self.teleop_angular_speed = 0.25, 0.70
        self.last_camera_frame_at = None
        self.camera_widgets, self.camera_titles, self.map_canvases = {}, {}, {}
        self.device_state_labels = {}
        self.log_offsets, self.log_cache, self.log_widgets = {}, {}, {}
        self.log_window = None
        self.container_stop_thread = None
        self.container_stop_messages = queue.Queue()
        self.docker_ok, self.docker_error = self.check_docker()
        suffix = f" [远程: {self.remote_config['remote']}]" if self.is_remote else ""
        self.setWindowTitle(f"ShootCar 统一工作台{suffix}")
        self.resize(1180, 760)
        self.setMinimumSize(900, 620)

        root = QWidget()
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(8, 6, 8, 6)
        root_layout.setSpacing(4)
        self.title_label = QLabel("SHOOTCAR  /  统一工作台")
        self.title_label.setObjectName("title")
        self.title_label.setFixedHeight(28)
        self.title_label.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Preferred"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        root_layout.addWidget(self.title_label)
        status_row = QHBoxLayout()
        status_row.setSpacing(5)
        self.status_labels = {}
        for key, caption in (("ssh", "SSH"), ("tunnel", "隧道"), ("docker", "Docker 服务"),
                             ("container", "车端容器"), ("task", "当前任务")):
            label = QLabel(f"{caption}：无法确认")
            label.setObjectName("commonStatus")
            label.setMinimumWidth(100)
            label.setMinimumHeight(28)
            label.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
            status_row.addWidget(label, 1)
            self.status_labels[key] = label
        self.stop_button = QPushButton("停止任务")
        self.stop_button.setObjectName("emergency")
        self.stop_button.setMinimumHeight(BUTTON_MIN_HEIGHT)
        self.stop_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Minimum"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.stop_button.clicked.connect(lambda: self.action(self._global_stop_action()))
        status_row.addWidget(self.stop_button)
        root_layout.addLayout(status_row)
        self.status_label = ElidedLabel("无法确认：等待车端状态（状态超过 6 秒未更新会过期）")
        self.status_label.setObjectName("status")
        root_layout.addWidget(self.status_label)
        self.tab_bar = QTabBar()
        self.tab_bar.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        for tab in self.TAB_ORDER:
            self.tab_bar.addTab(self.MODE_NAMES[tab])
        root_layout.addWidget(self.tab_bar)
        self.page_stack = QStackedWidget()
        self.page_scroll = QScrollArea()
        self.page_scroll.setWidgetResizable(True)
        self.page_scroll.setHorizontalScrollBarPolicy(
            _enum_value(Qt, "ScrollBarPolicy", "ScrollBarAlwaysOff"))
        self.page_scroll.setStyleSheet("QScrollArea { border: 0; background: transparent; }")
        self.page_scroll.setWidget(self.page_stack)
        root_layout.addWidget(self.page_scroll, 1)
        self.page_widgets, self.buttons, self.node_badges = {}, {}, {}
        self.node_status_layout = QHBoxLayout()
        self.node_status_stretch_added = True
        self._build_race_page()
        self._build_slam_page()
        self._build_imu_page()
        self._build_shoot_page()
        self.tab_bar.setCurrentIndex(self.TAB_ORDER.index(mode))
        self.page_stack.setCurrentIndex(self.TAB_ORDER.index(mode))
        self._set_active_camera(mode)
        self.tab_bar.currentChanged.connect(self._on_tab_changed)
        drawer_row = QHBoxLayout()
        drawer_row.setSpacing(5)
        self.log_toggle_button = QPushButton("展开日志")
        self.log_toggle_button.setCheckable(True)
        self.log_toggle_button.setMinimumWidth(94)
        self.log_toggle_button.setMinimumHeight(BUTTON_MIN_HEIGHT)
        self.log_toggle_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Fixed"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.log_toggle_button.toggled.connect(self._toggle_log_drawer)
        drawer_row.addWidget(self.log_toggle_button)
        self.log_window_button = QPushButton("独立窗口")
        self.log_window_button.setToolTip("手动在独立窗口查看完整日志")
        self.log_window_button.setMinimumHeight(BUTTON_MIN_HEIGHT)
        self.log_window_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Fixed"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.log_window_button.clicked.connect(self._open_log_window)
        drawer_row.addWidget(self.log_window_button)
        self.recent_error_label = ElidedLabel("最近异常：暂无", clickable=True)
        self.recent_error_label.setObjectName("errorSummary")
        drawer_row.addWidget(self.recent_error_label, 1)
        root_layout.addLayout(drawer_row)
        self.log_drawer = QWidget()
        self.log_drawer.setFixedHeight(LOG_DRAWER_HEIGHT)
        drawer_layout = QVBoxLayout(self.log_drawer)
        drawer_layout.setContentsMargins(0, 0, 0, 0)
        drawer_layout.setSpacing(0)
        self.log_tabs = QTabWidget()
        for title, logfile in self.LOG_TABS:
            edit = QPlainTextEdit()
            edit.setObjectName("logView")
            edit.setReadOnly(True)
            edit.setMaximumBlockCount(3000)
            edit.setLineWrapMode(_enum_value(QPlainTextEdit, "LineWrapMode", "WidgetWidth"))
            self.log_tabs.addTab(edit, title)
            self.log_widgets[title] = (edit, logfile)
        drawer_layout.addWidget(self.log_tabs)
        self.log_drawer.hide()
        root_layout.addWidget(self.log_drawer)
        self.setCentralWidget(root)
        self.setStyleSheet(f"""
            QMainWindow,QWidget {{ background:#151d27;color:#dce5ee;font-family:{UI_FONT_STACK};font-size:13px; }}
            QLabel#title {{ color:#6dd6c8;font-size:18px;font-weight:700;padding:1px 3px; }}
            QLabel#commonStatus {{ background:#202c39;border:1px solid #304253;border-radius:5px;padding:4px 6px;color:#c7d2df; }}
            QLabel#status {{ background:#4b3b20;border:1px solid #b98228;border-radius:5px;padding:4px 6px;color:#ffe4a3; }}
            QLabel#errorSummary {{ background:#1b2631;border:1px solid #304253;border-radius:4px;padding:2px 6px;color:#f0c9c9; }}
            QLabel#numeric {{ font-family:{MONO_FONT_STACK}; }}
            QPushButton {{ background:#253646;border:1px solid #3b566c;border-radius:5px;padding:4px 10px;color:#e3edf5;min-height:30px; }}
            QPushButton:disabled {{ color:#71808d;background:#202833; }}
            QPushButton#emergency {{ background:#9f2635;border:2px solid #ed5969;color:white;font-size:15px;font-weight:700;padding:4px 12px;min-height:32px; }}
            QPlainTextEdit,QTabWidget::pane {{ background:#0e141c;border:1px solid #293746;border-radius:4px; }}
            QPlainTextEdit#logView {{ font-family:{MONO_FONT_STACK};font-size:12px; }}
            QTabBar::tab {{ background:#202b37;padding:5px 12px;margin-right:2px; }}
            QTabBar::tab:selected {{ background:#31516a;color:white; }}
            QGroupBox {{ border:1px solid #304253;border-radius:5px;margin-top:7px;padding:5px;font-weight:600;color:#78b9d4; }}
            QGroupBox::title {{ subcontrol-origin:margin;left:8px;padding:0 4px; }}
            QComboBox,QDoubleSpinBox,QSpinBox {{ background:#0e141c;border:1px solid #344b5d;border-radius:5px;padding:3px 5px;color:#dce5ee;font-family:{MONO_FONT_STACK}; }}
            QProgressBar {{ border:1px solid #344b5d;border-radius:4px;text-align:center;background:#0e141c;min-height:16px;max-height:18px;font-family:{MONO_FONT_STACK}; }}
            QProgressBar::chunk {{ background:#36b7a9;border-radius:3px; }}
        """)

        self.telemetry = self.worker_factories["telemetry"](self.bridge_url, self)
        self.telemetry.received.connect(self.update_telemetry)
        self.telemetry.start()
        self.camera_worker = self.worker_factories["camera"](self.bridge_url, self)
        self.camera_worker.frame.connect(self.show_frame)
        self.camera_worker.state.connect(self.set_camera_waiting)
        self.camera_worker.start()
        self.teleop_timer = QTimer(self)
        self.teleop_timer.timeout.connect(self._send_teleop_tick)
        self.teleop_timer.start(100)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_status_and_logs)
        self.timer.start(500)
        if self.is_remote:
            self._start_remote_connections()
        if mode in ("race", "slam", "shoot"):
            self._ensure_tunnel_started()
        self.refresh_status_and_logs()
        self.append_log(f"统一工作台就绪：初始页签 {mode}；切页不会启停车端任务。")
        if remote_config_error:
            self.append_log(remote_config_error)

    @property
    def ui_mode(self):
        return self.current_tab

    @ui_mode.setter
    def ui_mode(self, value):
        self.current_tab = value

    def _add_page(self, mode, page):
        self.page_widgets[mode] = page
        self.page_stack.addWidget(page)

    def _make_map_panel(self, mode):
        box = QWidget()
        layout = QVBoxLayout(box)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(3)
        title = QLabel("MAP / ODOM / SCAN / PLAN")
        title.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Preferred"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        title.setFixedHeight(20)
        canvas = MapCanvas()
        canvas.setMinimumSize(260, CANVAS_MIN_HEIGHT)
        canvas.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Expanding"))
        self.map_canvases[mode] = canvas
        layout.addWidget(title, 0)
        layout.addWidget(canvas, 1)
        return box

    def _button(self, text, action, layout):
        button = QPushButton(text)
        button.setMinimumHeight(BUTTON_MIN_HEIGHT)
        button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Minimum"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        button.clicked.connect(lambda _checked=False, key=action: self.action(key))
        layout.addWidget(button)
        self.buttons[action] = button
        return button

    def _build_race_page(self):
        page = QWidget()
        outer = QHBoxLayout(page)
        outer.setContentsMargins(0, 0, 0, 0)
        split = QSplitter(_enum_value(Qt, "Orientation", "Horizontal"))
        split.addWidget(self._make_map_panel("race"))
        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(4)
        right_layout.addWidget(self.make_camera_panel("race", (240, CANVAS_MIN_HEIGHT)), 3)
        card, controls = QGroupBox("全程控制"), QVBoxLayout()
        card.setLayout(controls)
        controls.setContentsMargins(6, 4, 6, 5)
        controls.setSpacing(3)
        self.race_phase_label = QLabel("阶段：空闲")
        self.race_phase_label.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.race_reason_label = ElidedLabel("启动原因：等待检查", clickable=True)
        controls.addWidget(self.race_phase_label)
        controls.addWidget(self.race_reason_label)
        row = QHBoxLayout()
        self.race_start_button = self._button("启动系统", "start", row)
        self.go_button = self._button("一键起跑", "go", row)
        controls.addLayout(row)
        right_layout.addWidget(card, 1)
        split.addWidget(right)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        outer.addWidget(split)
        self._add_page("race", page)

    def _build_slam_page(self):
        page = QWidget()
        outer = QHBoxLayout(page)
        outer.setContentsMargins(0, 0, 0, 0)
        split = QSplitter(_enum_value(Qt, "Orientation", "Horizontal"))
        left = QWidget()
        left_layout = QVBoxLayout(left)
        left_layout.setContentsMargins(0, 0, 0, 0)
        left_layout.setSpacing(4)
        left_layout.addWidget(self._make_map_panel("slam"), 1)
        self.slam_teleop_panel = self.make_slam_teleop_panel()
        left_layout.addWidget(self.slam_teleop_panel, 0)
        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(4)
        right_layout.addWidget(self.make_camera_panel("slam", (240, CANVAS_MIN_HEIGHT)), 3)
        card, controls = QGroupBox("建图任务"), QVBoxLayout()
        card.setLayout(controls)
        controls.setContentsMargins(6, 4, 6, 5)
        controls.setSpacing(3)
        self.slam_save_state = ElidedLabel("地图保存：未请求", clickable=True)
        controls.addWidget(self.slam_save_state)
        slam_actions = QHBoxLayout()
        slam_actions.setSpacing(4)
        self._button("开始建图", "slam", slam_actions)
        self._button("保存地图并停止", "save-stop", slam_actions)
        controls.addLayout(slam_actions)
        right_layout.addWidget(card, 1)
        split.addWidget(left)
        split.addWidget(right)
        split.setStretchFactor(0, 3)
        split.setStretchFactor(1, 2)
        outer.addWidget(split)
        self._add_page("slam", page)

    def _build_imu_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        card = QGroupBox("IMU 校准流程")
        card_layout = QVBoxLayout(card)
        card_layout.setContentsMargins(6, 4, 6, 5)
        card_layout.setSpacing(3)
        status_row = QHBoxLayout()
        status_row.setSpacing(6)
        self.imu_stage_label = QLabel("阶段：静止采样")
        self.imu_stage_label.setMinimumWidth(104)
        self.imu_stage_label.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Minimum"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        status_row.addWidget(self.imu_stage_label)
        self.countdown_label = ElidedLabel("等待校准启动")
        status_row.addWidget(self.countdown_label, 1)
        self.progress = QProgressBar()
        self.progress.setRange(0, 60)
        self.progress.setFormat("%v / 60 s")
        self.progress.setMinimumWidth(180)
        self.progress.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        status_row.addWidget(self.progress, 1)
        card_layout.addLayout(status_row)
        controls = QHBoxLayout()
        controls.setSpacing(5)
        self._button("开始 60s 校准", "imu-cal", controls)
        self._button("实时监控", "imu-monitor", controls)
        self._button("姿态归零", "imu-zero", controls)
        controls.addStretch(1)
        card_layout.addLayout(controls)
        card.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        layout.addWidget(card, 0)
        self.imu_panel = ImuMonitorPanel()
        self.imu_panel.set_calibration_status(self.imu_calibration_status)
        layout.addWidget(self.imu_panel, 1)
        self._add_page("imu", page)

    def _build_shoot_page(self):
        page = QWidget()
        outer = QHBoxLayout(page)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(6)
        outer.addWidget(self.make_camera_panel("shoot", (300, CANVAS_MIN_HEIGHT)), 3)
        side = QWidget()
        side.setMinimumWidth(300)
        side_layout = QVBoxLayout(side)
        side_layout.setContentsMargins(0, 0, 0, 0)
        side_layout.setSpacing(5)
        states = QGroupBox("只读设备诊断")
        state_grid = QGridLayout(states)
        state_grid.setContentsMargins(6, 4, 6, 5)
        state_grid.setHorizontalSpacing(8)
        state_grid.setVerticalSpacing(3)
        state_labels = (("dev_shoot", "射击设备"), ("camera", "相机"),
                        ("container", "容器"))
        for index, (key, title) in enumerate(state_labels):
            label = QLabel(f"{title}：无法确认")
            label.setMinimumHeight(22)
            label.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
            state_grid.addWidget(label, index // 2, index % 2)
            self.device_state_labels[key] = label
        log_jump = QPushButton("查看视觉 / 主控日志")
        log_jump.setMinimumHeight(BUTTON_MIN_HEIGHT)
        log_jump.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        log_jump.clicked.connect(self._jump_to_vision_logs)
        state_grid.addWidget(log_jump, 1, 1)
        self.shoot_fault_label = ElidedLabel("最近故障：暂无", clickable=True)
        state_grid.addWidget(self.shoot_fault_label, 2, 0, 1, 2)
        side_layout.addWidget(states, 0)
        self.vision_panel = self.make_vision_settings_panel()
        side_layout.addWidget(self.vision_panel, 1)
        outer.addWidget(side, 2)
        self._add_page("shoot", page)

    def _jump_to_vision_logs(self):
        if not self.log_toggle_button.isChecked():
            self.log_toggle_button.setChecked(True)
        for index, (title, _logfile) in enumerate(self.LOG_TABS):
            if title == "视觉/相机":
                self.log_tabs.setCurrentIndex(index)
                break
        self.log_tabs.setFocus()

    def _on_tab_changed(self, index):
        if not 0 <= index < len(self.TAB_ORDER):
            return
        next_tab = self.TAB_ORDER[index]
        if self.current_tab == "slam" and next_tab != "slam" and self.teleop_keys:
            self.teleop_keys.clear()
            self._post_cmd_vel(0.0, 0.0, 0.0)
            self.teleop_status_label.setText("切页停止 · vx=0 vy=0 wz=0")
        self.current_tab = next_tab
        self.page_stack.setCurrentIndex(index)
        self.page_scroll.verticalScrollBar().setValue(0)
        if next_tab in ("race", "slam", "shoot"):
            self._ensure_tunnel_started()
        self._set_active_camera(next_tab)
        self.refresh_status_and_logs()

    def _set_active_camera(self, mode):
        if mode in self.camera_widgets:
            self.camera = self.camera_widgets[mode]
            self.camera_title = self.camera_titles[mode]

    def _toggle_log_drawer(self, expanded):
        expanded = bool(expanded)
        self.log_drawer.setVisible(expanded)
        self.log_toggle_button.setText("折叠日志" if expanded else "展开日志")

    def _open_log_window(self):
        if self.log_window is None:
            self.log_window = DetachedLogWindow(self.LOG_TABS, self)
            self.log_window.populate({
                title: self.log_text(logfile) for title, logfile in self.LOG_TABS
            })
        self.log_window.show()
        self.log_window.raise_()
        self.log_window.activateWindow()

    def _append_log_text(self, title, text):
        if not text:
            return
        entry = self.log_widgets.get(title)
        if entry is not None:
            edit = entry[0]
            edit.appendPlainText(text.rstrip("\n"))
            edit.verticalScrollBar().setValue(edit.verticalScrollBar().maximum())
        if self.log_window is not None:
            self.log_window.append(title, text)

    def _clear_log_widgets(self):
        for edit, _logfile in self.log_widgets.values():
            edit.clear()
        if self.log_window is not None:
            self.log_window.clear()

    def _clear_log_text(self, title):
        entry = self.log_widgets.get(title)
        if entry is not None:
            entry[0].clear()
        if self.log_window is not None:
            edit = self.log_window.edits.get(title)
            if edit is not None:
                edit.clear()

    def _ensure_tunnel_started(self):
        task_mode = self.running_task_mode or self.pending_task_mode
        if not self.is_remote or (self.current_tab == "imu" and task_mode not in ("race", "slam", "shoot")):
            return
        if self.remote_tunnel_worker is not None and self.remote_tunnel_worker.isRunning():
            return
        self.remote_tunnel_worker = self.worker_factories["tunnel"](self.remote_config, self.bridge_port, self)
        self.remote_tunnel_worker.connection_state.connect(self._on_tunnel_state)
        self.remote_tunnel_worker.start()

    def _start_remote_connections(self):
        if self.remote_status_worker is not None:
            return
        self.remote_status_worker = self.worker_factories["status"](
            self.remote_config, self.current_video_device(), self.container_name, self)
        self.remote_status_worker.frame_received.connect(self._on_remote_status_frame)
        self.remote_status_worker.log_received.connect(self._on_remote_log)
        self.remote_status_worker.connection_state.connect(self._on_remote_connection_state)
        self.remote_status_worker.start()
        self.tunnel_state = "无需隧道" if self.current_tab == "imu" else "等待启动"

    def check_docker(self):
        if self.is_remote:
            return False, "等待 SSH 状态流确认远端 Docker。"
        try:
            result = run_process(["docker", "info"], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                 text=True, timeout=4, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return False, str(exc)
        return result.returncode == 0, result.stderr.strip()

    def _start_remote_settings_worker(self, fetch_settings=True):
        worker = RemoteSettingsWorker(self.remote_config, fetch_settings=fetch_settings, parent=self)
        worker.completed.connect(
            lambda settings, devices, error, fetch=fetch_settings:
                self._on_remote_settings_completed(settings, devices, error, fetch)
        )
        worker.finished.connect(self._prune_remote_workers)
        self.remote_workers.append(worker)
        worker.start()

    def _prune_remote_workers(self):
        self.remote_workers = [worker for worker in self.remote_workers if not worker.isFinished()]

    def _on_remote_settings_completed(self, settings, devices, error, fetch_settings):
        self.remote_video_devices = list(devices)
        if fetch_settings:
            merged = dict(DEFAULT_VISION_SETTINGS)
            if isinstance(settings, dict):
                merged.update(settings)
            self.vision_settings = apply_vision_environment_overrides(merged)
            self.remote_settings_ready = not bool(error)
            if hasattr(self, "tag_size_spin"):
                self._populate_vision_controls(self.vision_settings)
        if error:
            self.append_log(error)
        elif fetch_settings:
            self.append_log("已读取远端视觉设置与相机设备列表。")
        elif devices:
            self.append_log("远端相机设备扫描：" + ", ".join(devices))
        else:
            self.append_log("远端相机设备扫描：未发现 /dev/video*")
        self.refresh_status_and_logs()

    def _on_remote_save_completed(self, ok, message, settings):
        self.save_vision_button.setEnabled(True)
        self.vision_settings_status.setText(message)
        self.vision_settings_status.setVisible(bool(message))
        if ok:
            self.vision_settings = settings
        self.append_log(message)

    def _selected_video_device_changed(self, _device):
        self.refresh_status_and_logs()

    def _on_remote_connection_state(self, state):
        self.remote_connection_state = state
        self.refresh_status_and_logs()

    def _on_tunnel_state(self, state):
        self.tunnel_state = state
        self.refresh_status_and_logs()

    def _on_remote_status_frame(self, status):
        self.remote_status = status
        self._last_status_at = time.monotonic()
        docker_state = status.get("docker", "unknown")
        self.docker_ok = docker_state == "ready"
        self.docker_error = "" if self.docker_ok else (
            "SSH 尚未返回状态" if docker_state == "unknown" else "远端 Docker daemon 不可用"
        )
        self.refresh_status_and_logs()

    def _on_remote_log(self, logfile, content):
        if content == "\x00RESET\x00":
            self.remote_logs[logfile] = ""
            for title, (_widget, name) in self.log_widgets.items():
                if name == logfile:
                    self._clear_log_text(title)
                    break
            if logfile == "control.log":
                self.readiness_text = ""
            return
        previous = self.remote_logs.get(logfile, "")
        self.remote_logs[logfile] = (previous + content)[-262144:]
        for title, (_widget, name) in self.log_widgets.items():
            if name == logfile:
                self._append_log_text(title, content)
                break
        if not self._has_running_process() or self.running_task_mode is None:
            return
        self.readiness_text += content
        if self.running_task_mode == "imu" and self.action_mode == "imu-cal" and (
            "Starting a 60-second static IMU calibration" in content
            or "Static IMU calibration is active" in content
        ):
            self.calibration_started_at = time.monotonic()
            self.imu_stage = "静止采样"
            self.imu_calibration_status = "校准中"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
        if self.running_task_mode == "imu" and self.action_mode == "imu-cal" and "60-second Welford calibration complete" in self.readiness_text:
            self.progress.setValue(60)
            self.calibration_started_at = None
            self.imu_stage = "等待保存"
            self.countdown_label.setText("60s 采样完成 · 等待保存回执")
        if self.running_task_mode == "imu" and "IMU calibration saved to /ws/real_maps/imu_calibration.yaml" in self.readiness_text:
            self.progress.setValue(60)
            self.calibration_started_at = None
            self.imu_stage = "已保存"
            self.imu_calibration_status = "已校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.countdown_label.setText("校准文件已保存 · 实时监控中")
        if self.running_task_mode == "race" and "Enter 1 in the foreground" in self.readiness_text:
            self.race_ready_for_go = True
            if self.auto_start_pending:
                self.auto_start_pending = False
                target_process = self.process
                QTimer.singleShot(400, lambda process=target_process: self._send_start_signal(process))
        if self.running_task_mode == "slam" and "Saving map to" in content:
            self.slam_save_state.setText("地图保存：等待回执")
        self.refresh_status_and_logs()

    def add_action_buttons(self, parent):
        row = QHBoxLayout()
        if self.ui_mode == "race":
            actions = [("启动系统", "start", False), ("一键起跑", "go", False), ("急停", "stop", True)]
        elif self.ui_mode == "slam":
            actions = [("开始建图", "slam", False), ("保存地图并停止", "save-stop", False), ("急停", "stop", True)]
        elif self.ui_mode == "shoot":
            actions = [("连接驱动", "shoot", False), ("单发射击", "fire", False), ("急停", "stop", True)]
        else:
            actions = [("开始 60s 校准", "imu-cal", False), ("实时监控", "imu-monitor", False),
                       ("姿态归零", "imu-zero", False), ("停止", "stop", True)]
        for label, key, emergency in actions:
            button = QPushButton(label)
            button.setMinimumHeight(BUTTON_MIN_HEIGHT)
            button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Minimum"), _enum_value(QSizePolicy, "Policy", "Fixed"))
            if emergency:
                button.setObjectName("emergency")
            button.clicked.connect(lambda _checked=False, action=key: self.action(action))
            row.addWidget(button)
            self.buttons[key] = button
        parent.addLayout(row)

    def make_slam_teleop_panel(self):
        box = QGroupBox("建图遥控 · WASD 全向移动 / QE 旋转 / 空格急停，松手即停")
        layout = QVBoxLayout(box)
        layout.setContentsMargins(6, 4, 6, 5)
        layout.setSpacing(4)
        top = QHBoxLayout()
        top.setSpacing(5)
        top.addWidget(QLabel("速度档位"))
        self.teleop_speed_combo = QComboBox()
        self.teleop_speed_combo.addItem("低速 0.15 / 0.45", (0.15, 0.45))
        self.teleop_speed_combo.addItem("中速 0.25 / 0.70", (0.25, 0.70))
        self.teleop_speed_combo.addItem("高速 0.35 / 1.00", (0.35, 1.00))
        self.teleop_speed_combo.setCurrentIndex(1)
        self.teleop_speed_combo.setMinimumWidth(150)
        self.teleop_speed_combo.setMinimumHeight(30)
        self.teleop_speed_combo.currentIndexChanged.connect(self._on_teleop_speed_changed)
        self.teleop_speed_combo.setFocusPolicy(_enum_value(Qt, "FocusPolicy", "NoFocus"))
        top.addWidget(self.teleop_speed_combo)
        stop_btn = QPushButton("空格 急停")
        stop_btn.setMinimumHeight(BUTTON_MIN_HEIGHT)
        stop_btn.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Fixed"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        stop_btn.setFocusPolicy(_enum_value(Qt, "FocusPolicy", "NoFocus"))
        stop_btn.clicked.connect(self._teleop_stop_now)
        top.addWidget(stop_btn)
        self.pid_record_active = False
        self.pid_record_button = QPushButton("录 PID/斜坡 CSV")
        self.pid_record_button.setMinimumHeight(BUTTON_MIN_HEIGHT)
        self.pid_record_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Fixed"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.pid_record_button.setFocusPolicy(_enum_value(Qt, "FocusPolicy", "NoFocus"))
        self.pid_record_button.clicked.connect(self._toggle_pid_recording)
        top.addWidget(self.pid_record_button)
        self.teleop_status_label = ElidedLabel("待命")
        self.teleop_status_label.setStyleSheet("color:#8fd3f4;padding:0 4px")
        self.teleop_status_label.setMinimumWidth(70)
        top.addWidget(self.teleop_status_label, 1)
        layout.addLayout(top)
        bottom = QHBoxLayout()
        bottom.setSpacing(5)
        for label, key_name in (
            ("Q 左转", "q"), ("W 前进", "w"), ("E 右转", "e"),
            ("A 左移", "a"), ("S 后退", "s"), ("D 右移", "d"),
        ):
            btn = QPushButton(label)
            btn.setMinimumHeight(BUTTON_MIN_HEIGHT)
            btn.setMinimumWidth(72)
            btn.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
            btn.setFocusPolicy(_enum_value(Qt, "FocusPolicy", "NoFocus"))
            btn.pressed.connect(lambda k=key_name: self._teleop_press(k))
            btn.released.connect(lambda k=key_name: self._teleop_release(k))
            bottom.addWidget(btn, 1)
        layout.addLayout(bottom)
        return box

    def _on_teleop_speed_changed(self, _index):
        data = self.teleop_speed_combo.currentData()
        if data:
            self.teleop_linear_speed, self.teleop_angular_speed = data

    def _teleop_press(self, key_name):
        if self.current_tab != "slam" or self.running_task_mode != "slam" or not self.task_owned_by_window:
            self.teleop_keys.clear()
            self.teleop_status_label.setText("请先启动本窗口建图任务")
            return
        self.teleop_keys.add(key_name)
        self._send_teleop_tick()

    def _teleop_release(self, key_name):
        self.teleop_keys.discard(key_name)
        if not self.teleop_keys:
            if self.running_task_mode == "slam" and self.task_owned_by_window:
                self._post_cmd_vel(0.0, 0.0, 0.0)
            if hasattr(self, "teleop_status_label"):
                self.teleop_status_label.setText("已停")

    def _teleop_stop_now(self):
        self.teleop_keys.clear()
        if self.running_task_mode == "slam" and self.task_owned_by_window:
            self._post_cmd_vel(0.0, 0.0, 0.0)
        if hasattr(self, "teleop_status_label"):
            self.teleop_status_label.setText("急停 0.0" if self.task_owned_by_window else "无本窗口建图任务")

    def _send_teleop_tick(self):
        if self.current_tab != "slam" or self.running_task_mode != "slam" or not self.task_owned_by_window or not self.teleop_keys:
            return
        if not (self.process and self.process.state() != _enum_value(QProcess, "ProcessState", "NotRunning")):
            self.teleop_keys.clear()
            return
        vx = (1.0 if "w" in self.teleop_keys else 0.0) - (1.0 if "s" in self.teleop_keys else 0.0)
        vy = (1.0 if "a" in self.teleop_keys else 0.0) - (1.0 if "d" in self.teleop_keys else 0.0)
        wz = (1.0 if "q" in self.teleop_keys else 0.0) - (1.0 if "e" in self.teleop_keys else 0.0)
        vx *= self.teleop_linear_speed
        vy *= self.teleop_linear_speed
        wz *= self.teleop_angular_speed
        self._post_cmd_vel(vx, vy, wz)
        if hasattr(self, "teleop_status_label"):
            self.teleop_status_label.setText(f"vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f}")

    def _toggle_pid_recording(self):
        if not (self.running_task_mode == "slam" and self.task_owned_by_window and self._has_running_process()):
            self.append_log("请先点“开始建图”，再录制 PID/斜坡数据。")
            return
        starting = not self.pid_record_active
        action = "start" if starting else "stop"
        url = self.bridge_url.rstrip("/") + "/api/record_pid"
        csv_url = self.bridge_url.rstrip("/") + "/api/pid_csv"
        payload = json.dumps({"action": action}).encode("utf-8")
        self.pid_record_button.setEnabled(False)

        def _worker():
            try:
                req = urllib.request.Request(
                    url, data=payload, headers={"Content-Type": "application/json"}, method="POST"
                )
                with urllib.request.urlopen(req, timeout=2.0) as resp:
                    info = json.loads(resp.read().decode("utf-8"))
                saved_local = ""
                if not starting and info.get("ok") and info.get("file"):
                    with urllib.request.urlopen(csv_url, timeout=4.0) as csv_resp:
                        csv_bytes = csv_resp.read()
                    local_dir = ROOT / "real_logs"
                    local_dir.mkdir(parents=True, exist_ok=True)
                    local_file = local_dir / info["file"]
                    local_file.write_bytes(csv_bytes)
                    saved_local = str(local_file)
                QTimer.singleShot(
                    0, lambda i=info, s=saved_local, st=starting: self._on_pid_record_done(True, i, s, st)
                )
            except Exception as exc:
                QTimer.singleShot(
                    0, lambda e=str(exc), st=starting: self._on_pid_record_done(False, {"error": e}, "", st)
                )

        threading.Thread(target=_worker, daemon=True).start()

    def _on_pid_record_done(self, ok, info, saved_local, was_starting):
        self.pid_record_button.setEnabled(True)
        if not ok:
            self.append_log(f"PID 数据录制操作失败：{info.get('error', '未知错误')}")
            return
        if was_starting:
            self.pid_record_active = True
            self.pid_record_button.setText("停止并保存 CSV")
            self.teleop_status_label.setText("录制 50Hz CSV 中…")
            self.append_log(f"开始 50Hz 录制 PID/斜坡数据：{info.get('file', '')}（可依次跑前后/横移/旋转/急停）")
        else:
            self.pid_record_active = False
            self.pid_record_button.setText("录 PID/斜坡 CSV")
            rows = info.get("rows", 0)
            self.teleop_status_label.setText(f"已保存 {rows} 帧")
            if saved_local:
                self.append_log(f"PID/斜坡数据已自动下载到本机：{saved_local}（共 {rows} 帧）")
            else:
                self.append_log(f"远端录制已停止（共 {rows} 帧，文件位于实车 real_logs/{info.get('file', '')}）")

    def _post_cmd_vel(self, vx, vy, wz):
        url = self.bridge_url.rstrip("/") + "/api/cmd_vel"
        payload = json.dumps({"vx": vx, "vy": vy, "wz": wz}).encode("utf-8")
        with self._teleop_post_lock:
            self._teleop_pending_cmd = (url, payload)
            if self._teleop_post_active:
                return
            self._teleop_post_active = True

        def _drain():
            while True:
                with self._teleop_post_lock:
                    item = self._teleop_pending_cmd
                    self._teleop_pending_cmd = None
                    if item is None:
                        self._teleop_post_active = False
                        return
                target_url, body = item
                try:
                    req = urllib.request.Request(
                        target_url, data=body, headers={"Content-Type": "application/json"}, method="POST"
                    )
                    with urllib.request.urlopen(req, timeout=0.35):
                        pass
                except Exception:
                    pass

        threading.Thread(target=_drain, daemon=True).start()

    def keyPressEvent(self, event):
        if self.ui_mode == "slam" and not event.isAutoRepeat():
            mapping = {
                _enum_value(Qt, "Key", "Key_W"): "w", _enum_value(Qt, "Key", "Key_S"): "s", _enum_value(Qt, "Key", "Key_A"): "a",
                _enum_value(Qt, "Key", "Key_D"): "d", _enum_value(Qt, "Key", "Key_Q"): "q", _enum_value(Qt, "Key", "Key_E"): "e",
            }
            if event.key() == _enum_value(Qt, "Key", "Key_Space"):
                self._teleop_stop_now()
                event.accept()
                return
            key_name = mapping.get(event.key())
            if key_name:
                self._teleop_press(key_name)
                event.accept()
                return
        super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if self.ui_mode == "slam" and not event.isAutoRepeat():
            mapping = {
                _enum_value(Qt, "Key", "Key_W"): "w", _enum_value(Qt, "Key", "Key_S"): "s", _enum_value(Qt, "Key", "Key_A"): "a",
                _enum_value(Qt, "Key", "Key_D"): "d", _enum_value(Qt, "Key", "Key_Q"): "q", _enum_value(Qt, "Key", "Key_E"): "e",
            }
            key_name = mapping.get(event.key())
            if key_name:
                self._teleop_release(key_name)
                event.accept()
                return
        super().keyReleaseEvent(event)

    def make_camera_panel(self, mode=None, minimum_size=(240, CANVAS_MIN_HEIGHT)):
        mode = mode or self.current_tab
        camera_box = QWidget()
        camera_box.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Expanding"))
        camera_layout = QVBoxLayout(camera_box)
        camera_layout.setContentsMargins(0, 0, 0, 0)
        camera_layout.setSpacing(3)
        camera_title = QLabel("LIVE CAMERA  /  等待图像源")
        camera_title.setObjectName("section")
        camera_title.setFixedHeight(20)
        camera_title.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Preferred"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        camera = CrosshairCamera("等待相机画面")
        camera.setAlignment(_enum_value(Qt, "AlignmentFlag", "AlignCenter"))
        camera.setMinimumSize(minimum_size[0], CANVAS_MIN_HEIGHT)
        camera.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Expanding"))
        camera.set_crosshair(
            self.vision_settings["show_crosshair"],
            self.vision_settings["crosshair_offset_x"],
            self.vision_settings["crosshair_offset_y"],
        )
        camera.setStyleSheet("background:#0b1016;border:1px solid #293746;color:#94a3b8")
        camera_layout.addWidget(camera_title, 0)
        camera_layout.addWidget(camera, 1)
        self.camera_widgets[mode] = camera
        self.camera_titles[mode] = camera_title
        if mode == self.current_tab:
            self.camera = camera
            self.camera_title = camera_title
        return camera_box

    def make_vision_settings_panel(self):
        scroll = QScrollArea()
        scroll.setObjectName("visionScroll")
        scroll.setWidgetResizable(True)
        scroll.setStyleSheet("QScrollArea { border: 0; background: transparent; }")
        scroll.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Expanding"))
        scroll.setMinimumHeight(120)
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        group = QGroupBox("视觉设置 · Orbbec Gemini Max")
        form = QFormLayout(group)
        form.setContentsMargins(6, 4, 6, 5)
        form.setSpacing(3)

        self.tag_size_spin = QDoubleSpinBox()
        self.tag_size_spin.setRange(0.0200, 0.2000)
        self.tag_size_spin.setDecimals(4)
        self.tag_size_spin.setSingleStep(0.005)
        self.tag_size_spin.setSuffix(" m")
        self.tag_size_spin.setToolTip("实测 ArUco 黑框外缘边长，不含白边")
        self.tag_size_spin.setMinimumHeight(28)
        form.addRow("TAG_SIZE (m)", self.tag_size_spin)

        self.target_rate_spin = QDoubleSpinBox()
        self.target_rate_spin.setRange(5.0, 60.0)
        self.target_rate_spin.setDecimals(1)
        self.target_rate_spin.setSingleStep(1.0)
        self.target_rate_spin.setSuffix(" Hz")
        self.target_rate_spin.setMinimumHeight(28)
        form.addRow("TARGET_RATE (Hz)", self.target_rate_spin)

        self.show_crosshair_checkbox = QCheckBox("显示准星")
        self.show_crosshair_checkbox.toggled.connect(self.update_crosshair)
        form.addRow(self.show_crosshair_checkbox)

        offset_row = QHBoxLayout()
        offset_row.setSpacing(4)
        offset_row.addWidget(QLabel("X"))
        self.crosshair_offset_x_spin = QSpinBox()
        self.crosshair_offset_x_spin.setRange(-200, 200)
        self.crosshair_offset_x_spin.setMinimumHeight(28)
        offset_row.addWidget(self.crosshair_offset_x_spin)
        offset_row.addWidget(QLabel("Y"))
        self.crosshair_offset_y_spin = QSpinBox()
        self.crosshair_offset_y_spin.setRange(-200, 200)
        self.crosshair_offset_y_spin.setMinimumHeight(28)
        offset_row.addWidget(self.crosshair_offset_y_spin)
        self.reset_crosshair_button = QPushButton("归零")
        self.reset_crosshair_button.setMinimumHeight(30)
        self.reset_crosshair_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Fixed"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.reset_crosshair_button.clicked.connect(self.reset_crosshair_offsets)
        offset_row.addWidget(self.reset_crosshair_button)
        form.addRow("准星偏移 (px)", offset_row)
        self.crosshair_offset_x_spin.valueChanged.connect(self.update_crosshair)
        self.crosshair_offset_y_spin.valueChanged.connect(self.update_crosshair)
        layout.addWidget(group)

        self.save_vision_button = QPushButton("保存默认设置")
        self.save_vision_button.setMinimumHeight(BUTTON_MIN_HEIGHT)
        self.save_vision_button.setSizePolicy(_enum_value(QSizePolicy, "Policy", "Expanding"), _enum_value(QSizePolicy, "Policy", "Fixed"))
        self.save_vision_button.clicked.connect(self.save_vision_defaults)
        layout.addWidget(self.save_vision_button)
        self.vision_settings_status = ElidedLabel("")
        self.vision_settings_status.setToolTip("保存结果")
        self.vision_settings_status.setVisible(False)
        layout.addWidget(self.vision_settings_status)
        layout.addStretch(1)
        scroll.setWidget(panel)

        self._populate_vision_controls(self.vision_settings)
        return scroll

    def _populate_vision_controls(self, settings):
        settings = normalize_vision_settings(settings)
        for spin, value in (
            (self.tag_size_spin, settings["tag_size"]),
            (self.target_rate_spin, settings["target_rate"]),
            (self.crosshair_offset_x_spin, settings["crosshair_offset_x"]),
            (self.crosshair_offset_y_spin, settings["crosshair_offset_y"]),
        ):
            spin.blockSignals(True)
            spin.setValue(value)
            spin.blockSignals(False)
        self.show_crosshair_checkbox.blockSignals(True)
        self.show_crosshair_checkbox.setChecked(settings["show_crosshair"])
        self.show_crosshair_checkbox.blockSignals(False)
        self.update_crosshair()

    def scan_video_devices(self, log_result=True):
        if self.is_remote:
            self._start_remote_settings_worker(fetch_settings=False)
            return list(self.remote_video_devices)
        devices = sorted(str(item) for item in Path("/dev").glob("video*"))
        if log_result:
            self.append_log("相机设备扫描：" + (", ".join(devices) if devices else "未发现 /dev/video*"))
        return devices

    def update_crosshair(self, *_args):
        if not hasattr(self, "show_crosshair_checkbox"):
            return
        show = self.show_crosshair_checkbox.isChecked()
        offset_x = self.crosshair_offset_x_spin.value()
        offset_y = self.crosshair_offset_y_spin.value()
        for camera in self.camera_widgets.values():
            camera.set_crosshair(show, offset_x, offset_y)
            camera.update()
        if hasattr(self, "camera"):
            self.camera.update()

    def reset_crosshair_offsets(self):
        self.crosshair_offset_x_spin.setValue(0)
        self.crosshair_offset_y_spin.setValue(0)
        self.update_crosshair()

    def _vision_settings_from_controls(self):
        settings = dict(self.vision_settings)
        if hasattr(self, "tag_size_spin"):
            settings.update({
                "tag_size": self.tag_size_spin.value(),
                "target_rate": self.target_rate_spin.value(),
                "show_crosshair": self.show_crosshair_checkbox.isChecked(),
                "crosshair_offset_x": self.crosshair_offset_x_spin.value(),
                "crosshair_offset_y": self.crosshair_offset_y_spin.value(),
            })
        return normalize_vision_settings(settings)

    def current_video_device(self):
        return self.vision_settings["video_device"]

    def save_vision_defaults(self):
        settings = self._vision_settings_from_controls()
        if self.is_remote:
            worker = RemoteSaveVisionWorker(self.remote_config, settings, self)
            worker.completed.connect(
                lambda ok, message, saved=settings: self._on_remote_save_completed(ok, message, saved)
            )
            worker.finished.connect(self._prune_remote_workers)
            self.remote_workers.append(worker)
            self.save_vision_button.setEnabled(False)
            self.vision_settings_status.setText("正在通过 SSH 保存到实车…")
            self.vision_settings_status.setVisible(True)
            self.append_log("正在通过 SSH 原子保存远端视觉设置…")
            worker.start()
            return
        try:
            save_vision_settings(settings)
        except OSError as exc:
            self.vision_settings_status.setText(f"保存失败：{exc}")
            self.vision_settings_status.setVisible(True)
            self.append_log(f"保存视觉设置失败：{exc}")
            return
        self.vision_settings = settings
        self.vision_settings_status.setText(f"已保存：{VISION_SETTINGS_PATH}")
        self.vision_settings_status.setVisible(True)
        self.append_log(f"视觉设置已保存为实车默认：{VISION_SETTINGS_PATH}")

    def apply_live_exposure(self):
        if not hasattr(self, "exposure_mode_combo"):
            self.append_log("当前 Orbbec 相机后端不使用 V4L2 曝光控制；曝光字段仍保留在配置文件中。")
            return
        device = self.vision_settings["video_device"]
        worker = V4L2ExposureWorker(
            device, self.exposure_mode_combo.currentData(), self.exposure_absolute_spin.value(),
            self.remote_config, self
        )
        if hasattr(self, "apply_exposure_button"):
            self.apply_exposure_button.setEnabled(False)
        self._start_vision_worker(worker, "正在后台查询并应用相机曝光…")

    def test_clue_detection(self):
        name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        worker = ClueDetectionWorker(name, self.remote_config, self)
        self._start_vision_worker(worker, "正在后台测试线索识别服务…")

    def _start_vision_worker(self, worker, message):
        self._vision_workers.append(worker)
        worker.completed.connect(self._on_vision_task_completed)
        worker.finished.connect(self._prune_vision_workers)
        self.append_log(message)
        worker.start()

    def _prune_vision_workers(self):
        self._vision_workers = [worker for worker in self._vision_workers if not worker.isFinished()]

    def _on_vision_task_completed(self, kind, ok, message):
        self.append_log(("完成：" if ok else "失败：") + message)
        if kind == "exposure" and hasattr(self, "apply_exposure_button"):
            self.apply_exposure_button.setEnabled(True)
        elif kind == "clue" and hasattr(self, "clue_test_result"):
            self.clue_test_result.setText(message or ("识别服务调用成功" if ok else "识别服务调用失败"))

    def update_telemetry(self, data):
        for canvas in self.map_canvases.values():
            canvas.set_telemetry(data)
        source = data.get("image_source")
        source_label = {"detection": "/target/detection_image · 视觉框选", "raw": "/camera/image_raw · 原图"}.get(
            source, "等待图像源"
        )
        for title in self.camera_titles.values():
            title.setText("LIVE CAMERA  /  " + source_label)

    def badge(self, label, state):
        colors = {"ready": "#53d68a", "running": "#f6c85f", "offline": "#f07178", "unknown": "#91a2b3"}
        text = {"ready": "就绪", "running": "运行中/待确认", "offline": "离线", "unknown": "等待"}[state]
        return f"<span style='color:{colors[state]}'>●</span> {label} {text}"

    @staticmethod
    def log_has_failure(text, module_name):
        keywords = MainWindow.FAILURE_KEYWORDS.get(module_name, ())
        for line in (text or "").splitlines():
            lowered = line.lower()
            if not any(keyword in lowered for keyword in keywords):
                continue
            if (
                "[fatal]" in lowered
                or "process has died" in lowered
                or re.search(r"\bexit code\s*[1-9]\d*\b", lowered)
            ):
                return True
            serial_initialization_failure = (
                "serial" in lowered
                and any(word in lowered for word in ("fail", "failure", "error", "unable", "cannot", "could not"))
                and any(word in lowered for word in ("open", "initializ", "initialis"))
            )
            if serial_initialization_failure:
                return True
        return False

    def _remote_device_exists(self, key):
        value = self.remote_status.get(key)
        return None if value is None else value == "1"

    def _remote_map_exists(self, key):
        value = self.remote_status.get(key)
        return None if value is None else value == "1"

    def _refresh_remote_status(self):
        self._update_common_status()
        self._update_race_controls()
        self._refresh_shoot_diagnostics()

    def _has_running_process(self):
        return self.process is not None and self.process.state() != _enum_value(QProcess, "ProcessState", "NotRunning")

    def _task_busy(self):
        return self.pending_task_mode is not None or self.running_task_mode is not None or self._has_running_process()

    def _remote_status_fresh(self):
        return (not self.is_remote or (self._last_status_at is not None
                and time.monotonic() - self._last_status_at <= 6.0
                and self.remote_connection_state == "SSH 已连接"))

    def _update_imu_stage(self):
        if self.running_task_mode == "imu" and self.action_mode == "imu-cal" and self._has_running_process():
            if self.calibration_started_at is not None:
                elapsed = max(0, time.monotonic() - self.calibration_started_at)
                self.progress.setValue(min(60, int(elapsed)))
                if elapsed >= 60:
                    self.imu_stage = "等待保存"
                    self.countdown_label.setText("60s 采样完成 · 等待保存回执")
                else:
                    self.imu_stage = "静止采样"
                    self.countdown_label.setText(f"静止采样中 · 剩余 {60 - int(elapsed)}s")
        self.imu_stage_label.setText(f"阶段：{self.imu_stage}")

    def _race_block_reason(self):
        if self.pending_task_mode and self.pending_task_mode != "race":
            mode = self.pending_task_mode
            return f"已有任务占用：{self.MODE_NAMES[mode]}"
        if self.running_task_mode and self.running_task_mode != "race":
            return f"已有任务占用：{self.MODE_NAMES[self.running_task_mode]}"
        if self.is_remote:
            if not self._remote_status_fresh():
                return "SSH 断连或状态超过 6 秒未更新"
            if "断开" in self.tunnel_state or "不可用" in self.tunnel_state:
                return "SSH 隧道断开"
            if self.remote_status.get("docker") != "ready":
                return "Docker 服务不可用或尚未确认"
            if self.remote_status.get("container") == "true" and not self.task_owned_by_window:
                return "车端已有外部容器运行，当前仅观察，不接管"
            if self.remote_status.get("field_map") != "1":
                return "缺少 real_maps/field_map.yaml"
        elif not (ROOT / "real_maps/field_map.yaml").is_file():
            return "缺少 real_maps/field_map.yaml"
        if not self.race_ready_for_go:
            return "等待本窗口全程任务就绪" if self._has_running_process() else "请先启动系统"
        return "起跑条件已满足"

    def _update_race_controls(self):
        if not hasattr(self, "race_phase_label"):
            return
        if self.pending_task_mode == "race":
            phase = "检查中"
        elif self.running_task_mode == "race":
            phase = "等待起跑" if self.race_ready_for_go else "运行中"
        elif self._task_busy():
            phase = "被其他任务占用"
        else:
            phase = "空闲"
        self.race_phase_label.setText(f"阶段：{phase}")
        reason = self._race_block_reason()
        self.race_reason_label.setText(f"起跑不可用原因：{reason}" if reason != "起跑条件已满足" else reason)
        self.go_button.setEnabled(self.running_task_mode == "race" and self.task_owned_by_window
                                  and self.race_ready_for_go and not self.process_stop_requested)
        busy_or_external = self._task_busy()
        external = self.is_remote and self.remote_status.get("container") == "true" and not self.task_owned_by_window
        self.race_start_button.setEnabled(not busy_or_external and not external)
        for key in ("slam", "imu-cal", "imu-monitor"):
            if key in self.buttons:
                self.buttons[key].setEnabled(not busy_or_external and not external)
        if "save-stop" in self.buttons:
            self.buttons["save-stop"].setEnabled(self.running_task_mode == "slam" and self.task_owned_by_window)

    def _refresh_shoot_diagnostics(self):
        if not hasattr(self, "shoot_fault_label"):
            return
        fresh = self._remote_status_fresh()
        if self.is_remote:
            device = self.remote_status.get("dev_shoot") if fresh else None
            container = self.remote_status.get("container", "unknown") if fresh else "unknown"
        else:
            device = "1" if Path("/dev/shoot").exists() else "0"
            container = "true" if self._has_running_process() else "stopped"
        self.device_state_labels["dev_shoot"].setText(
            "射击设备：" + ("无法确认" if device is None else "已连接" if device == "1" else "未连接"))
        container_text = {"true": "运行中", "false": "已停止", "stopped": "已停止"}.get(container, "无法确认")
        self.device_state_labels["container"].setText(f"容器：{container_text}")
        stale = self.last_camera_frame_at is None or time.monotonic() - self.last_camera_frame_at > 3.0
        self.device_state_labels["camera"].setText("相机：停帧（>3s）" if stale else "相机：有新帧")
        self.device_state_labels["camera"].setStyleSheet("color:#f07178;font-weight:700" if stale else "color:#53d68a")
        excerpt = "\n".join((self.log_text("vision.log") + "\n" + self.log_text("control.log")).splitlines()[-12:])
        faults = [line for line in excerpt.splitlines()
                  if re.search(r"fatal|error|failed|failure|process has died|exception", line, re.I)]
        fault_text = "最近故障：" + (faults[-1] if faults else "暂无")
        if self.shoot_fault_label.fullText() != fault_text:
            self.shoot_fault_label.setText(fault_text)

    def _update_common_status(self):
        fresh = self._remote_status_fresh()
        if self.is_remote:
            self.status_labels["ssh"].setText("SSH：" + ("已连接" if fresh else "无法确认"))
            self.status_labels["tunnel"].setText("隧道：" + (self.tunnel_state if fresh else "无法确认"))
            docker_state = self.remote_status.get("docker", "unknown") if fresh else "unknown"
            container_state = self.remote_status.get("container", "unknown") if fresh else "unknown"
        else:
            self.status_labels["ssh"].setText("SSH：本地模式")
            self.status_labels["tunnel"].setText("隧道：本地模式")
            docker_state = "ready" if self.docker_ok else "offline"
            container_state = "true" if self._has_running_process() else "unknown"
        docker_text = {"ready": "可用", "offline": "不可用"}.get(docker_state, "无法确认")
        container_text = {"true": "运行中", "false": "已停止", "stopped": "已停止"}.get(container_state, "无法确认")
        self.status_labels["docker"].setText(f"Docker 服务：{docker_text}")
        self.status_labels["container"].setText(f"车端容器：{container_text}")
        task_mode = self.running_task_mode or self.pending_task_mode
        task_text = "检查中" if self.pending_task_mode else self.MODE_NAMES.get(task_mode, "空闲") if task_mode else (
            "外部任务（只读）" if container_state == "true" else "空闲")
        self.status_labels["task"].setText(f"当前任务：{task_text}")
        if task_mode and self.task_owned_by_window:
            stop_text = {"race": "停止全程", "slam": "保存地图并停止", "imu": "停止 IMU", "shoot": "停止任务"}[task_mode]
        elif self.pending_task_mode:
            stop_text = "取消预检"
        else:
            stop_text = "停止任务"
        self.stop_button.setText(stop_text)
        self.stop_button.setEnabled(bool((self.task_owned_by_window and (task_mode or self._has_running_process()))
                                         or self.remote_start_pending))
        tunnel_lost = ((self.current_tab in ("race", "slam", "shoot") or task_mode in ("race", "slam", "shoot"))
                       and ("断开" in self.tunnel_state or "不可用" in self.tunnel_state))
        if not fresh or tunnel_lost:
            reason = "SSH 隧道已断开" if tunnel_lost and fresh else "SSH 已断开或车端状态超过 6 秒未更新"
            self.status_label.setText(f"无法确认：{reason}。")
            self.status_label.setStyleSheet("background:#4b2028;border:1px solid #d94a5c;padding:4px 6px;color:#ffdce0")
        elif docker_state == "offline":
            self.status_label.setText("车端 Docker 服务不可用。")
            self.status_label.setStyleSheet("background:#4b2028;border:1px solid #d94a5c;padding:4px 6px;color:#ffdce0")
        else:
            self.status_label.setText("状态已更新；切页不会停止或重启车端任务。")
            self.status_label.setStyleSheet("background:#153528;border:1px solid #2c8b65;padding:4px 6px;color:#86edb6")

    def _sync_bridge_workers(self):
        active = self._has_running_process() or (self.is_remote and self.remote_status.get("container") == "true")
        self.telemetry.set_active(active)
        self.camera_worker.set_active(active)

    def refresh_status_and_logs(self):
        self._drain_container_stop_messages()
        self._sync_bridge_workers()
        self._update_imu_stage()
        if not self.is_remote:
            for title, (_widget, logfile) in self.log_widgets.items():
                path = ROOT / "real_logs" / logfile
                try:
                    size = path.stat().st_size
                except FileNotFoundError:
                    continue
                offset = self.log_offsets.get(logfile, 0)
                if size < offset:
                    offset = 0
                if size > offset:
                    with path.open("r", encoding="utf-8", errors="replace") as stream:
                        stream.seek(offset)
                        chunk = stream.read()
                        self.log_offsets[logfile] = stream.tell()
                    if chunk:
                        self._append_log_text(title, chunk)
        self._update_common_status()
        self._update_race_controls()
        self._refresh_shoot_diagnostics()
        errors = []
        for _title, (_widget, logfile) in self.log_widgets.items():
            for line in self.log_text(logfile).splitlines():
                if re.search(r"fatal|error|failed|failure|process has died|exception", line, re.I):
                    errors.append(line.strip())
        self.recent_error_label.setText("最近异常：" + (errors[-1] if errors else "暂无"))

    def log_text(self, logfile):
        if self.is_remote:
            return self.remote_logs.get(logfile, "")
        path = ROOT / "real_logs" / logfile
        try:
            stat = path.stat()
        except FileNotFoundError:
            self.log_cache.pop(logfile, None)
            return ""
        key = (stat.st_size, stat.st_mtime_ns)
        cached = self.log_cache.get(logfile)
        if cached and cached["key"] == key:
            return cached["text"]
        offset = 0 if cached is None else cached["offset"]
        content = "" if cached is None else cached["text"]
        if stat.st_size < offset or (stat.st_size == offset and cached and stat.st_mtime_ns != cached["key"][1]):
            offset = max(0, stat.st_size - 262144)
            content = ""
        with path.open("r", encoding="utf-8", errors="replace") as stream:
            stream.seek(offset)
            chunk = stream.read()
            offset = stream.tell()
        content = (content + chunk)[-262144:]
        self.log_cache[logfile] = {
            "key": key,
            "offset": offset,
            "text": content,
        }
        return content

    def append_log(self, text, mode=None):
        mode = mode or self.running_task_mode or self.pending_task_mode or self.current_tab
        name = {"race": "主控", "slam": "雷达/Nav2/SLAM", "shoot": "主控", "imu": "底盘/IMU"}[mode]
        self._append_log_text(name, text)

    def set_camera_waiting(self, text):
        for camera in self.camera_widgets.values():
            if camera.pixmap() is None:
                camera.setText(text)

    def show_frame(self, jpeg):
        image = QImage.fromData(jpeg, "JPEG")
        if not image.isNull():
            self.last_camera_frame_at = time.monotonic()
            for camera in self.camera_widgets.values():
                camera.setPixmap(QPixmap.fromImage(image).scaled(
                    camera.size(), _enum_value(Qt, "AspectRatioMode", "KeepAspectRatio"),
                    _enum_value(Qt, "TransformationMode", "FastTransformation")))
            self._refresh_shoot_diagnostics()

    def _prepare_remote_logs_for_start(self):
        name = shlex.quote(self.container_name)
        inspect_command = f"docker inspect --format '{{{{.State.Running}}}}' {name}"
        try:
            state = run_remote(self.remote_config, inspect_command, timeout=3)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.append_log(f"SSH 不可达，未清理远端旧日志：{exc}")
            return False
        missing = any(marker in (state.stderr or "").lower() for marker in ("no such object", "no such container"))
        if state.returncode == 255:
            self.append_log(f"SSH 不可达，未清理远端旧日志：{(state.stderr or state.stdout).strip()}")
            return False
        if state.returncode == 0 and state.stdout.strip().lower() == "true":
            self.append_log(f"远端容器 {self.container_name} 正在运行；未清空日志，也未启动重复任务。")
            return False
        if state.returncode != 0 and not missing:
            self.append_log(f"远端 Docker inspect 失败，未清理日志：{(state.stderr or state.stdout).strip()}")
            return False
        root = remote_root_expression(self.remote_config["remote_dir"])
        script = (f"root={root}; mkdir -p \"$root/real_logs\" && "
                  'for name in hardware nav vision control bridge; do : > "$root/real_logs/$name.log"; done')
        try:
            cleared = run_remote(self.remote_config, remote_bash_command(script), timeout=7)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.append_log(f"清理远端旧日志失败，任务未启动：{exc}")
            return False
        if cleared.returncode != 0:
            self.append_log(f"清理远端旧日志失败，任务未启动：{(cleared.stderr or cleared.stdout).strip()}")
            return False
        self._clear_log_widgets()
        self.remote_logs.clear()
        self.log_offsets = {logfile: 0 for _widget, logfile in self.log_widgets.values()}
        self.log_cache.clear()
        self.readiness_text = ""
        if self.remote_status_worker:
            self.remote_status_worker.reset_log_offsets()
        return True

    def _prepare_logs_for_start(self):
        if self.is_remote:
            return self._prepare_remote_logs_for_start()
        name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        try:
            state = run_process(
                ["docker", "inspect", "--format", "{{.State.Running}}", name],
                capture_output=True, text=True, timeout=3, check=False,
            )
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.append_log(f"无法确认命名容器状态，未清空旧日志：{exc}")
            return False
        missing = any(marker in state.stderr.lower() for marker in ("no such object", "no such container"))
        if state.returncode == 0 and state.stdout.strip().lower() == "true":
            self.append_log(f"容器 {name} 正在运行；未清空日志，也未启动重复任务。")
            return False
        if state.returncode != 0 and not missing:
            self.append_log(f"无法确认命名容器状态，未清空旧日志：{state.stderr.strip()}")
            return False

        self._clear_log_widgets()
        log_dir = ROOT / "real_logs"
        try:
            for logfile in log_dir.glob("*.log"):
                if logfile.is_file():
                    with logfile.open("w", encoding="utf-8"):
                        pass
        except OSError as exc:
            self.append_log(f"清理本轮旧日志失败，任务未启动：{exc}")
            return False
        self.log_offsets = {logfile: 0 for _widget, logfile in self.log_widgets.values()}
        self.log_cache.clear()
        return True

    def _vision_settings_for_start(self, task_mode=None):
        if (task_mode or self.ui_mode) == "shoot" and hasattr(self, "tag_size_spin"):
            return self._vision_settings_from_controls()
        if self.is_remote:
            return normalize_vision_settings(self.vision_settings)
        return load_vision_settings(include_environment=True)

    @staticmethod
    def apply_vision_environment(environment, settings):
        settings = normalize_vision_settings(settings)
        mode = settings["exposure_mode"]
        values = {
            "VIDEO_DEVICE": settings["video_device"],
            "TAG_SIZE": f"{settings['tag_size']:.4f}",
            "TARGET_RATE": f"{settings['target_rate']:.1f}",
            "CAMERA_APPLY_V4L2": "1" if settings["apply_v4l2"] else "0",
            "CAMERA_EXPOSURE_AUTO": mode,
            "CAMERA_EXPOSURE_ABSOLUTE": str(settings["exposure_absolute"]) if mode == "1" else "",
        }
        for key, value in values.items():
            environment.insert(key, value)
        return values

    @staticmethod
    def _task_mode_for_action(action, fallback="race"):
        return {"start": "race", "race": "race", "slam": "slam", "shoot": "shoot",
                "imu-cal": "imu", "imu-monitor": "imu"}.get(action, fallback)

    def _start_remote_action(self, action, task_mode):
        if not self._remote_status_fresh():
            self.pending_task_mode = None
            self.append_log("车端 SSH 状态无法确认；预检未启动。")
            return
        if self.remote_status.get("docker") != "ready":
            self.pending_task_mode = None
            self.append_log("车端 Docker 不可用；预检未启动。")
            return
        if self.remote_status.get("container") == "true":
            self.pending_task_mode = None
            self.append_log("已有外部容器运行；工作台只读观察，不接管该容器。")
            return
        if task_mode in ("race", "slam", "shoot"):
            self._ensure_tunnel_started()
        self.readiness_text = ""
        self.auto_start_pending = False
        self.remote_start_cancelled = False
        self.remote_start_pending = True
        generation = self._pending_task_generation
        self.remote_start_worker = self.worker_factories["preflight"](self.remote_config, self.container_name, self)
        self.remote_start_worker.completed.connect(
            lambda ok, message, requested=action, mode=task_mode, gen=generation:
                self._on_remote_start_preflight(ok, message, requested, mode, gen))
        self.remote_start_worker.start()
        self.append_log("正在检查远端 Docker 与容器占用…")
        self.refresh_status_and_logs()

    def _on_remote_start_preflight(self, ok, message, action, task_mode=None, generation=None):
        task_mode = task_mode or self.pending_task_mode
        if (self.remote_start_cancelled or not self.remote_start_pending
                or self.pending_task_mode != task_mode
                or (generation is not None and generation != self._pending_task_generation)):
            return
        self.remote_start_pending = False
        self.pending_task_mode = None
        self.append_log(message)
        if not ok:
            if "CONTAINER_ALREADY_RUNNING" in message:
                self.remote_status["container"] = "true"
            self.refresh_status_and_logs()
            return
        self._clear_log_widgets()
        self.remote_logs.clear()
        self.log_offsets = {logfile: 0 for _widget, logfile in self.log_widgets.values()}
        self.log_cache.clear()
        self.readiness_text = ""
        if self.remote_status_worker is not None:
            self.remote_status_worker.reset_log_offsets()
        self._launch_remote_action(action, task_mode)

    def _launch_remote_action(self, action, task_mode=None):
        task_mode = task_mode or self._task_mode_for_action(action, self.current_tab)
        run_action = action if action in ("imu-cal", "imu-monitor") else {
            "race": "start", "slam": "slam", "shoot": "shoot", "imu": "imu-cal"}[task_mode]
        env = QProcessEnvironment.systemEnvironment()
        values = self.apply_vision_environment(env, self._vision_settings_for_start(task_mode))
        values["SHOOT_ZHOU_CONTAINER_NAME"] = self.container_name
        for key in ("SHOOT_PULSE_MS", "SHOOT_CONTROL_ARGS", "CAMERA_BACKEND", "ORBBEC_LAUNCH_FILE",
                    "CAMERA_PIXEL_FORMAT", "CAMERA_FPS"):
            value = os.environ.get(key, "").strip()
            if value:
                values[key] = value
        assignments = " ".join(shlex.quote(f"{key}={value}") for key, value in values.items())
        root = remote_root_expression(self.remote_config["remote_dir"])
        command = f"cd {root} && env {assignments} ./docker/run_real_car.sh {shlex.quote(run_action)}"
        args = build_ssh_args(self.remote_config, command)
        self._launch_process(args[0], args[1:], action, task_mode, env, remote=True)

    def _launch_process(self, program, arguments, action, task_mode, environment=None, remote=False):
        process = self.worker_factories["process"](self)
        self.process = process
        self._process_stdout_buffer = ""
        self.process_stop_requested = False
        self.race_ready_for_go = False
        self.pending_stop_action = None
        self.action_mode = action
        self.running_task_mode = task_mode
        self.pending_task_mode = None
        self.task_owned_by_window = True
        process.setWorkingDirectory(str(ROOT))
        if environment is not None:
            process.setProcessEnvironment(environment)
        elif not remote:
            env = QProcessEnvironment.systemEnvironment()
            env.insert("TERM", "xterm-256color")
            self.apply_vision_environment(env, self._vision_settings_for_start(task_mode))
            process.setProcessEnvironment(env)
        process.setProgram(program)
        process.setArguments(list(arguments))
        process.readyReadStandardOutput.connect(lambda p=process: self._read_process(False, p))
        process.readyReadStandardError.connect(lambda p=process: self._read_process(True, p))
        process.finished.connect(lambda code, status, p=process, mode=task_mode:
                                 self._process_finished(code, status, p, mode))
        process.errorOccurred.connect(lambda error: self.append_log(f"进程错误：{error}"))
        if task_mode == "imu":
            self.imu_panel.reset_stream()
            self.progress.setValue(0 if action == "imu-cal" else self.progress.value())
            self.imu_stage = "静止采样" if action == "imu-cal" else "已保存"
            self.imu_calibration_status = "校准中" if action == "imu-cal" else "已校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.countdown_label.setText("等待静止采样启动" if action == "imu-cal" else "实时监控 · 使用已有校准文件")
        if task_mode == "slam":
            self.slam_save_state.setText("地图保存：未请求")
        for camera in self.camera_widgets.values():
            camera.setPixmap(QPixmap())
            camera.setText("等待相机画面")
        self.last_camera_frame_at = None
        process.start()
        self.append_log(f"{'远端启动' if remote else '启动'}：{self.MODE_NAMES[task_mode]} · {action}")
        self.refresh_status_and_logs()

    def start_action(self, action):
        task_mode = self._task_mode_for_action(action, self.current_tab)
        if self._task_busy() or self.remote_start_pending:
            owner = self.running_task_mode or self.pending_task_mode or "未知任务"
            self.append_log(f"已有任务占用：{self.MODE_NAMES.get(owner, owner)}；新任务未启动。")
            return False
        if self.is_remote and self.remote_status.get("container") == "true":
            self.append_log("车端已有外部容器运行；新任务未启动，当前容器保持只读观察。")
            self.refresh_status_and_logs()
            return False
        self.pending_task_mode = task_mode
        self._pending_task_generation += 1
        self.refresh_status_and_logs()
        if self.is_remote:
            self._start_remote_action(action, task_mode)
            return self.remote_start_pending
        self.readiness_text = ""
        self.auto_start_pending = False
        self.docker_ok, self.docker_error = self.check_docker()
        if not self.docker_ok:
            self.pending_task_mode = None
            self.append_log("docker info 未通过；任务未启动。")
            self.refresh_status_and_logs()
            return False
        if not Path("/usr/bin/script").exists():
            self.pending_task_mode = None
            self.append_log("缺少 /usr/bin/script（util-linux）；任务未启动。")
            self.refresh_status_and_logs()
            return False
        if not self._prepare_logs_for_start():
            self.pending_task_mode = None
            self.refresh_status_and_logs()
            return False
        run_action = action if action in ("imu-cal", "imu-monitor") else {
            "race": "start", "slam": "slam", "shoot": "shoot", "imu": "imu-cal"}[task_mode]
        self._launch_process("/usr/bin/script", ["-qefc", f"./docker/run_real_car.sh {run_action}", "/dev/null"],
                             action, task_mode)
        return True

    def _read_process(self, is_error, process=None):
        process = process or self.process
        if process is None or process is not self.process:
            return
        data = process.readAllStandardError() if is_error else process.readAllStandardOutput()
        text = bytes(data).decode(errors="replace")
        if not text:
            return
        if is_error:
            if self._has_running_process():
                self.readiness_text += text
            self.append_log(text, self.running_task_mode)
            return
        self._process_stdout_buffer += text
        lines = self._process_stdout_buffer.split("\n")
        self._process_stdout_buffer = lines.pop()
        for line in lines:
            self._handle_process_output_line(line)

    def _handle_process_output_line(self, line):
        line = line.rstrip("\r")
        task_mode = self.running_task_mode
        if line.startswith("IMU_DATA ") and task_mode == "imu":
            parts = line.split()
            if len(parts) == 8:
                try:
                    values = [float(value) for value in parts[2:]]
                except ValueError:
                    self.append_log(f"IMU 数据行解析失败：{line}")
                else:
                    self.imu_panel.add_sample(*values)
            return
        if not line:
            return
        self.append_log(line, task_mode)
        if self._has_running_process() and self.task_owned_by_window:
            self.readiness_text += line + "\n"
            if task_mode == "imu" and self.action_mode == "imu-cal":
                if "Starting a 60-second static IMU calibration" in line or "Static IMU calibration is active" in line:
                    self.calibration_started_at = time.monotonic()
                    self.imu_stage = "静止采样"
                    self.countdown_label.setText("静止采样中 · 剩余 60s")
                if "60-second Welford calibration complete" in line:
                    self.calibration_started_at = None
                    self.progress.setValue(60)
                    self.imu_stage = "等待保存"
                    self.countdown_label.setText("60s 采样完成 · 等待保存回执")
                if "IMU calibration saved to /ws/real_maps/imu_calibration.yaml" in line:
                    self.calibration_started_at = None
                    self.progress.setValue(60)
                    self.imu_stage = "已保存"
                    self.imu_calibration_status = "已校准"
                    self.imu_panel.set_calibration_status(self.imu_calibration_status)
                    self.countdown_label.setText("校准文件已保存 · 实时监控中")
            elif task_mode == "race" and "Enter 1 in the foreground" in self.readiness_text:
                self.race_ready_for_go = True
                if self.auto_start_pending:
                    self.auto_start_pending = False
                    target_process = self.process
                    QTimer.singleShot(400, lambda p=target_process: self._send_start_signal(p))
            elif task_mode == "slam" and "Saving map to" in line:
                self.slam_save_state.setText("地图保存：等待回执")
        self._update_imu_stage()
        self._update_common_status()
        self._update_race_controls()

    def _process_finished(self, code, status, process=None, task_mode=None):
        process = process or self.process
        if process is not self.process:
            return
        task_mode = task_mode or self.running_task_mode
        completed_action = self.action_mode
        stop_action = self.pending_stop_action
        stop_requested = self.process_stop_requested
        if self._process_stdout_buffer:
            self._handle_process_output_line(self._process_stdout_buffer)
        self.process_stop_requested = False
        self.race_ready_for_go = False
        self.auto_start_pending = False
        self.readiness_text = ""
        self.calibration_started_at = None
        self.running_task_mode = None
        self.pending_task_mode = None
        self.task_owned_by_window = False
        self.action_mode = None
        self.pending_stop_action = None
        if hasattr(self, "camera_widgets"):
            for camera in self.camera_widgets.values():
                camera.setPixmap(QPixmap())
                camera.setText("任务已停止 · 等待相机画面")
            for title in self.camera_titles.values():
                title.setText("LIVE CAMERA  /  已停止")
        self.append_log(f"任务结束：退出码 {code}，状态 {'正常' if status == _enum_value(QProcess, 'ExitStatus', 'NormalExit') else '异常'}", task_mode)
        if task_mode == "imu":
            if completed_action == "imu-cal" and self.imu_stage != "已保存":
                self.imu_calibration_status = "未校准"
                self.imu_panel.set_calibration_status(self.imu_calibration_status)
                self.imu_stage = "静止采样"
                self.countdown_label.setText("校准已中止" if stop_requested or code != 0 else "校准结束但未收到保存回执")
            elif completed_action == "imu-monitor" and code != 0 and not stop_requested:
                self.imu_calibration_status = "未校准"
                self.imu_panel.set_calibration_status(self.imu_calibration_status)
                self.countdown_label.setText("监控启动失败 · 校准文件未加载")
        if task_mode == "slam" and stop_action == "save-stop":
            self.slam_save_state.setText("地图保存：成功" if code == 0 else f"地图保存：失败（退出码 {code}）")
        elif task_mode == "slam" and stop_requested:
            self.slam_save_state.setText("地图保存：未请求")
        self.refresh_status_and_logs()

    def send_input(self, data):
        if self.process and self.process.state() != _enum_value(QProcess, "ProcessState", "NotRunning"):
            self.process.write(data)
            self.process.waitForBytesWritten(100)
        else:
            self.append_log("当前没有运行中的任务。")

    def _send_start_signal(self, target_process):
        if (target_process is not None and self.process is target_process
                and target_process.state() != _enum_value(QProcess, "ProcessState", "NotRunning") and not self.process_stop_requested):
            self.send_input(b"1\n")
            self.append_log("已自动发送起跑信号 1。")

    def _stop_remote_container(self, stop_timeout):
        name = shlex.quote(self.container_name)
        inspect_command = f"docker inspect --format '{{{{.State.Running}}}}' {name}"
        try:
            state = run_remote(self.remote_config, inspect_command, timeout=3)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return f"远端容器检查失败（SSH 超时/不可达）：{exc}"
        missing = any(marker in (state.stderr or "").lower() for marker in ("no such object", "no such container"))
        if missing:
            return f"远端命名容器 {self.container_name} 未运行。"
        if state.returncode == 255:
            return f"远端容器检查失败（SSH 不可达）：{(state.stderr or state.stdout).strip()}"
        if state.returncode != 0 and not missing:
            return f"远端 Docker inspect 失败：{(state.stderr or state.stdout).strip()}"
        if state.returncode == 0 and state.stdout.strip().lower() == "true":
            try:
                stopped = run_remote(
                    self.remote_config, f"docker stop -t {int(stop_timeout)} {name}",
                    timeout=float(stop_timeout) + 4.0,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                stopped = None
                stop_error = str(exc)
            else:
                stop_error = (stopped.stderr or stopped.stdout).strip()
            if stopped is None or stopped.returncode != 0:
                try:
                    killed = run_remote(self.remote_config, f"docker kill {name}", timeout=3)
                except (OSError, subprocess.TimeoutExpired) as exc:
                    return f"docker stop 超时且 docker kill 失败：{exc}"
                if killed.returncode != 0 and not any(
                    marker in (killed.stderr or "").lower() for marker in ("no such object", "no such container")
                ):
                    return f"docker stop/kill 失败：{stop_error}; {(killed.stderr or killed.stdout).strip()}"
        try:
            removed = run_remote(self.remote_config, f"docker rm {name}", timeout=3)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return f"远端容器停止后清理失败：{exc}"
        if removed.returncode != 0 and not any(
            marker in (removed.stderr or "").lower() for marker in ("no such object", "no such container")
        ):
            return f"docker rm 失败：{(removed.stderr or removed.stdout).strip()}"
        return f"远端命名容器 {self.container_name} 已停止并清理。"

    def _global_stop_action(self):
        return "save-stop" if self.running_task_mode == "slam" else "stop"

    def action(self, key):
        if key in ("start", "slam", "shoot", "imu-cal", "imu-monitor"):
            self.start_action(key)
            return
        if key == "imu-zero":
            if self.current_tab == "imu":
                self.imu_panel.zero_yaw()
            return
        if key == "go":
            if self.running_task_mode != "race" or not self.task_owned_by_window or not self._has_running_process():
                self.append_log("当前没有本窗口全程任务；起跑信号未发送。")
            elif self.race_ready_for_go:
                self.send_input(b"1\n")
                self.append_log("已发送起跑信号 1。")
            else:
                self.auto_start_pending = True
                self.append_log("已排队：等待本窗口全程任务进入起跑阶段。")
            return
        if key == "fire":
            self.append_log("射击测试页为只读诊断页，不提供发射操作。")
            return
        if key not in ("stop", "save-stop"):
            return
        if self.remote_start_pending:
            self.remote_start_cancelled = True
            self.remote_start_pending = False
            self.pending_task_mode = None
            self._pending_task_generation += 1
            if self.remote_start_worker is not None and self.remote_start_worker.isRunning():
                self.remote_start_worker.stop()
            self.append_log("已取消尚未完成的远端预检；未停止或接管车端容器。")
            self.refresh_status_and_logs()
            return
        if not self.task_owned_by_window or self.running_task_mode is None:
            self.append_log("当前没有本窗口拥有的任务；外部容器保持运行且只读观察。")
            return
        task_mode = self.running_task_mode
        target_proc = self.process
        running = self._has_running_process()
        self.process_stop_requested = True
        self.pending_stop_action = key
        self.auto_start_pending = False
        self.race_ready_for_go = False
        self.readiness_text = ""
        if task_mode == "imu":
            self.calibration_started_at = None
            if self.action_mode == "imu-cal" and self.imu_stage != "已保存":
                self.imu_stage = "静止采样"
                self.imu_calibration_status = "未校准"
                self.imu_panel.set_calibration_status(self.imu_calibration_status)
                self.countdown_label.setText("校准已中止")
        if task_mode == "slam":
            self.slam_save_state.setText("地图保存：等待回执" if key == "save-stop" else "地图保存：未请求")
        if running:
            if task_mode == "shoot":
                self.send_input(b"q\n")
            else:
                self.send_input(b"\x03")
        timeout = 15 if key == "save-stop" else 2
        self._stop_named_container(stop_timeout=timeout)
        self.append_log("已请求停止本窗口拥有的车端任务。")
        if running and target_proc is not None:
            QTimer.singleShot((timeout + 5) * 1000,
                              lambda process=target_proc: self._force_stop_if_needed(process))
        self.refresh_status_and_logs()

    def _drain_container_stop_messages(self):
        while True:
            try:
                message = self.container_stop_messages.get_nowait()
            except queue.Empty:
                return
            self.append_log(message)

    def _stop_named_container(self, minimal_blocking=False, stop_timeout=2):
        if self.is_remote:
            if minimal_blocking:
                self.append_log(self._stop_remote_container(stop_timeout))
                return
            if self.container_stop_thread and self.container_stop_thread.is_alive():
                return
            def stop_remote_container():
                self.container_stop_messages.put(self._stop_remote_container(stop_timeout))
            self.container_stop_thread = threading.Thread(target=stop_remote_container, daemon=True)
            self.container_stop_thread.start()
            return
        name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        if minimal_blocking:
            try:
                state = run_process(
                    ["docker", "inspect", "--format", "{{.State.Running}}", name],
                    capture_output=True, text=True, timeout=0.8, check=False,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                self.append_log(f"关闭时无法检查容器 {name}：{exc}")
                return
            missing = any(marker in state.stderr.lower() for marker in ("no such object", "no such container"))
            if state.returncode != 0:
                if not missing:
                    self.append_log(f"关闭时无法检查容器 {name}：{state.stderr.strip()}")
                return
            if state.stdout.strip().lower() == "true":
                try:
                    stopped = run_process(
                        ["docker", "stop", "-t", str(stop_timeout), name],
                        capture_output=True, text=True, timeout=stop_timeout + 0.5, check=False,
                    )
                    if stopped.returncode != 0:
                        run_process(
                            ["docker", "kill", name], capture_output=True, text=True,
                            timeout=0.8, check=False,
                        )
                except (OSError, subprocess.TimeoutExpired):
                    try:
                        run_process(
                            ["docker", "kill", name], capture_output=True, text=True,
                            timeout=0.8, check=False,
                        )
                    except (OSError, subprocess.TimeoutExpired) as exc:
                        self.append_log(f"关闭时无法强制停止容器 {name}：{exc}")
            try:
                run_process(
                    ["docker", "rm", name], capture_output=True, text=True,
                    timeout=0.8, check=False,
                )
            except (OSError, subprocess.TimeoutExpired) as exc:
                self.append_log(f"关闭时无法清理容器 {name}：{exc}")
            return

        if self.container_stop_thread and self.container_stop_thread.is_alive():
            return
        messages = self.container_stop_messages

        def stop_container():
            def run(args, timeout):
                try:
                    return run_process(args, capture_output=True, text=True, timeout=timeout, check=False)
                except (OSError, subprocess.TimeoutExpired) as exc:
                    messages.put(f"容器清理命令失败：{exc}")
                    return None

            inspect_args = ["docker", "inspect", "--format", "{{.State.Running}}", name]
            state = run(inspect_args, 2.0)
            if state is None:
                return
            missing = any(marker in state.stderr.lower() for marker in ("no such object", "no such container"))
            if state.returncode != 0:
                if not missing:
                    messages.put(f"无法检查 Docker 容器 {name}：{state.stderr.strip()}")
                return
            if state.stdout.strip().lower() == "true":
                stopped = run(
                    ["docker", "stop", "-t", str(stop_timeout), name],
                    float(stop_timeout) + 1.5,
                )
                state = run(inspect_args, 2.0)
                if state is None:
                    return
                if state.returncode == 0 and state.stdout.strip().lower() == "true":
                    killed = run(["docker", "kill", name], 2.0)
                    if killed is None or killed.returncode != 0:
                        messages.put(f"docker kill 未能清理容器 {name}。")
                        return
                elif state.returncode != 0 and not any(
                    marker in state.stderr.lower() for marker in ("no such object", "no such container")
                ):
                    messages.put(f"无法复核 Docker 容器 {name}：{state.stderr.strip()}")
                    return
                if stopped is None:
                    return
            removed = run(["docker", "rm", name], 2.0)
            if removed is None:
                return
            if removed.returncode != 0 and not any(
                marker in removed.stderr.lower() for marker in ("no such object", "no such container")
            ):
                messages.put(f"docker rm 未能清理容器 {name}：{removed.stderr.strip()}")
            else:
                messages.put(f"命名容器 {name} 已停止并清理。")

        self.container_stop_thread = threading.Thread(target=stop_container, daemon=True)
        self.container_stop_thread.start()

    def _force_stop_if_needed(self, target_process=None):
        if target_process is None or self.process is not target_process or target_process.state() == _enum_value(QProcess, "ProcessState", "NotRunning"):
            return
        self.append_log("停止等待超时，开始停止命名 Docker 容器。")
        self._stop_named_container()
        if self.process is target_process and target_process.state() != _enum_value(QProcess, "ProcessState", "NotRunning"):
            target_process.terminate()
            QTimer.singleShot(
                1500,
                lambda process=target_process: process.kill()
                if self.process is process and process.state() != _enum_value(QProcess, "ProcessState", "NotRunning")
                else None,
            )

    def _cleanup_window(self, event):
        if self._cleanup_done:
            event.accept()
            return
        self._cleanup_done = True
        if hasattr(self, "teleop_timer"):
            self.teleop_timer.stop()
        if self.teleop_keys:
            self.teleop_keys.clear()
            self._post_cmd_vel(0.0, 0.0, 0.0)
        if hasattr(self, "timer"):
            self.timer.stop()
        if self.log_window is not None:
            self.log_window.close()
        if self.remote_start_pending:
            self.remote_start_cancelled = True
            self.remote_start_pending = False
            self.pending_task_mode = None
            self._pending_task_generation += 1
            if self.remote_start_worker is not None:
                self.remote_start_worker.stop()
        owns_running_task = self.task_owned_by_window and self._has_running_process()
        if owns_running_task:
            self.send_input(b"\x03")
            self.process.waitForFinished(1500)
        if self.task_owned_by_window:
            self._stop_named_container(minimal_blocking=True,
                                       stop_timeout=15 if self.running_task_mode == "slam" else 2)
        workers = (self.remote_start_worker, self.remote_status_worker, self.remote_tunnel_worker,
                   self.telemetry, self.camera_worker)
        for worker in workers:
            if worker is not None:
                worker.stop()
        for worker in workers + tuple(self._vision_workers) + tuple(self.remote_workers):
            if worker is not None and worker.isRunning():
                worker.wait(1000)
        if owns_running_task and self._has_running_process():
            self.process.terminate()
            self.process.waitForFinished(800)
            if self._has_running_process():
                self.process.kill()
                self.process.waitForFinished(800)
        event.accept()

    def _close_remote(self, event):
        self._cleanup_window(event)

    def closeEvent(self, event):
        self._cleanup_window(event)



def main():
    import argparse

    parser = argparse.ArgumentParser(description="ShootCar native desktop console")
    parser.add_argument("--mode", choices=("race", "slam", "shoot", "imu"), default="race")
    parser.add_argument("--remote", default=None, help="Windows OpenSSH target, e.g. sun@192.168.1.10")
    parser.add_argument("--remote-dir", default=None)
    parser.add_argument("--ssh-port", type=int, default=None)
    parser.add_argument("--ssh-key", default=None)
    parser.add_argument("--bridge-port", type=int, default=None)
    parser.add_argument("--remote-config", default=None)
    args, _qt_args = parser.parse_known_args()
    remote_config, remote_config_error = resolve_remote_configuration(args)
    app = QApplication([sys.argv[0]])
    app.setApplicationName("ShootCar Console")
    apply_app_font(app)
    window = MainWindow(args.mode, remote_config, remote_config_error)
    window.show()
    exec_method = getattr(app, "exec", None)
    if exec_method is None:
        exec_method = app.exec_
    return exec_method()


if __name__ == "__main__":
    raise SystemExit(main())
