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

from PyQt5.QtCore import QProcess, QProcessEnvironment, QThread, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPainterPath, QPen, QPixmap, QPolygonF
from PyQt5.QtCore import QPointF, QRectF
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox,
    QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton, QPlainTextEdit,
    QGridLayout, QProgressBar, QScrollArea, QSpinBox, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

ROOT = Path(__file__).resolve().parent
BRIDGE = "http://127.0.0.1:8766"
VISION_SETTINGS_PATH = ROOT / "real_maps" / "vision_settings.json"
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
        layout.setContentsMargins(4, 2, 4, 2)
        layout.setSpacing(6)
        cards = QGridLayout()
        cards.setSpacing(6)
        for index, title in enumerate((
            "横滚 Roll (°)", "俯仰 Pitch (°)", "航向 Yaw (°)", "采样率 (Hz)",
            "角速度 X (°/s)", "角速度 Y (°/s)", "角速度 Z (°/s)", "校准状态",
        )):
            card = QGroupBox(title)
            card_layout = QVBoxLayout(card)
            value = QLabel("--")
            value.setAlignment(Qt.AlignCenter)
            value.setStyleSheet("font-size:20px;font-weight:700;color:#eaf2fa;padding:2px")
            card_layout.addWidget(value)
            cards.addWidget(card, index // 4, index % 4)
            self.metric_values[title] = value
        layout.addLayout(cards)

        toolbar = QHBoxLayout()
        toolbar.addWidget(QLabel("波形"))
        self.plot_mode = QComboBox()
        self.plot_mode.addItems(("姿态角", "角速度"))
        toolbar.addWidget(self.plot_mode)
        toolbar.addWidget(QLabel("时间窗"))
        self.time_window = QComboBox()
        self.time_window.addItems(("5s", "10s", "30s", "60s"))
        self.time_window.setCurrentText("10s")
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
        self.pause_button.toggled.connect(self._set_paused)
        toolbar.addWidget(self.pause_button)
        clear_button = QPushButton("清空")
        clear_button.clicked.connect(self.clear_waveform)
        toolbar.addWidget(clear_button)
        toolbar.addStretch(1)
        layout.addLayout(toolbar)

        self.waveform = ImuWaveformWidget(self)
        self.waveform.setMinimumHeight(230)
        layout.addWidget(self.waveform, 1)
        stats = QHBoxLayout()
        self.stats_values = {}
        for title in ("接收帧数", "Yaw 漂移 (°/min)", "Gz 均值 (°/s)", "Gz 标准差 (°/s)"):
            label = QLabel(f"{title}：--")
            label.setStyleSheet("color:#bdcad8;padding:4px 10px")
            stats.addWidget(label)
            self.stats_values[title] = label
        stats.addStretch(1)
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
        self.setMinimumHeight(180)

    def set_samples(self, samples, window_seconds, mode, axes):
        self.samples = tuple(samples)
        self.window_seconds = window_seconds
        self.mode = mode
        self.axes = tuple(axes)
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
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
            painter.drawText(area, Qt.AlignCenter, "等待 IMU 数据…")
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
        self.setMinimumSize(500, 320)
        self.telemetry = {}
        self.zoom = 1.0
        self.center = None
        self.map_image = None
        self.map_key = None
        self.setFocusPolicy(Qt.StrongFocus)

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
                        QImage.Format_Grayscale8,
                    ).copy()
                    self.map_key = key
        self.telemetry = data
        self.update()

    def wheelEvent(self, event):
        self.zoom = max(0.4, min(8.0, self.zoom * (1.15 if event.angleDelta().y() > 0 else 1 / 1.15)))
        self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.RightButton:
            self.center = None
            self.zoom = 1.0
            self.update()

    def paintEvent(self, _event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.fillRect(self.rect(), QColor("#111821"))
        data = self.telemetry
        grid = data.get("map")
        pose = data.get("pose")
        if not grid:
            p.setPen(QColor("#94a3b8"))
            p.drawText(self.rect(), Qt.AlignCenter, "等待地图遥测…\n右键复位 · 滚轮缩放")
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
    MODE_NAMES = {"race": "一键跑全程", "slam": "一键建图", "shoot": "射击测试", "imu": "IMU 60s 校准"}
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

    def __init__(self, mode, remote_config=None, remote_config_error=""):
        super().__init__()
        self.ui_mode = mode
        self.remote_config = dict(remote_config) if remote_config and remote_config.get("remote") else None
        self.is_remote = self.remote_config is not None
        self.remote_config_error = remote_config_error
        self.bridge_port = self.remote_config["bridge_port"] if self.is_remote else 8766
        self.bridge_url = f"http://127.0.0.1:{self.bridge_port}"
        self.container_name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        self.remote_status = {}
        self.remote_logs = {}
        self.remote_video_devices = []
        self.remote_connection_state = "等待 SSH"
        self.tunnel_state = "未启用"
        self.remote_workers = []
        self.remote_status_worker = None
        self.remote_tunnel_worker = None
        self.remote_settings_ready = False
        self.remote_start_worker = None
        self.remote_start_pending = False
        self.remote_start_cancelled = False
        self.vision_settings = load_vision_settings()
        self._vision_workers = []
        suffix = f" [远程: {self.remote_config['remote']}]" if self.is_remote else ""
        self.setWindowTitle(f"ShootCar · {self.MODE_NAMES[mode]}{suffix}")
        self.resize(1420, 960)
        self.process = None
        self.action_mode = None
        self.log_offsets = {}
        self.log_cache = {}
        self.log_widgets = {}
        self.container_stop_thread = None
        self.container_stop_messages = queue.Queue()
        self.readiness_text = ""
        self.auto_start_pending = False
        self.calibration_started_at = None
        self._process_stdout_buffer = ""
        self.process_stop_requested = False
        self.race_ready_for_go = False
        self.teleop_keys = set()
        self.teleop_linear_speed = 0.25
        self.teleop_angular_speed = 0.70
        self.imu_calibration_status = "未校准"
        self.docker_ok, self.docker_error = self.check_docker()
        root = QWidget()
        layout = QVBoxLayout(root)
        layout.setContentsMargins(12, 10, 12, 10)
        layout.setSpacing(8)
        title = QLabel(f"SHOOTCAR  /  {self.MODE_NAMES[mode].upper()}")
        title.setObjectName("title")
        layout.addWidget(title)
        self.status_label = QLabel()
        self.status_label.setObjectName("status")
        layout.addWidget(self.status_label)
        self.node_status_layout = QHBoxLayout()
        self.node_badges = {}
        self.node_status_stretch_added = False
        layout.addLayout(self.node_status_layout)
        self.buttons = {}
        self.add_action_buttons(layout)

        if mode in ("race", "slam"):
            split = QSplitter(Qt.Horizontal)
            map_box = QWidget()
            map_layout = QVBoxLayout(map_box)
            map_title = QLabel("MAP / ODOM / SCAN / PLAN")
            map_title.setObjectName("section")
            self.map_canvas = MapCanvas()
            map_layout.addWidget(map_title)
            map_layout.addWidget(self.map_canvas)
            split.addWidget(map_box)
            split.addWidget(self.make_camera_panel())
            split.setStretchFactor(0, 3)
            split.setStretchFactor(1, 2)
            layout.addWidget(split, 3)
            self.telemetry = TelemetryWorker(self.bridge_url)
            self.telemetry.received.connect(self.update_telemetry)
            self.telemetry.start()
            if mode == "slam":
                layout.addWidget(self.make_slam_teleop_panel())
                self.teleop_timer = QTimer(self)
                self.teleop_timer.timeout.connect(self._send_teleop_tick)
                self.teleop_timer.start(100)
        elif mode == "shoot":
            split = QSplitter(Qt.Horizontal)
            camera_panel = self.make_camera_panel()
            self.camera.setMinimumSize(420, 320)
            split.addWidget(camera_panel)
            split.addWidget(self.make_vision_settings_panel())
            split.setStretchFactor(0, 3)
            split.setStretchFactor(1, 2)
            layout.addWidget(split, 3)
            self.telemetry = TelemetryWorker(self.bridge_url)
            self.telemetry.received.connect(self.update_telemetry)
            self.telemetry.start()
        elif mode == "imu":
            self.countdown_label = QLabel("等待校准启动")
            self.countdown_label.setObjectName("section")
            layout.addWidget(self.countdown_label)
            self.progress = QProgressBar()
            self.progress.setRange(0, 60)
            self.progress.setValue(0)
            layout.addWidget(self.progress)
            self.imu_panel = ImuMonitorPanel()
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            layout.addWidget(self.imu_panel, 1)

        if mode != "imu":
            self.camera_worker = CameraWorker(self.bridge_url)
            self.camera_worker.frame.connect(self.show_frame)
            self.camera_worker.state.connect(self.set_camera_waiting)
            self.camera_worker.start()

        self.tabs = QTabWidget()
        logsets = {
            "race": [("底盘/IMU", "hardware.log"), ("雷达/Nav2", "nav.log"), ("视觉/相机", "vision.log"), ("主控", "control.log")],
            "slam": [("底盘/IMU", "hardware.log"), ("雷达/SLAM", "nav.log"), ("视觉/相机", "vision.log")],
            "shoot": [("相机", "vision.log"), ("主控/射击", "control.log")],
            "imu": [("校准日志", "hardware.log")],
        }
        for name, logfile in logsets[mode]:
            text = QPlainTextEdit()
            text.setReadOnly(True)
            text.setMaximumBlockCount(3000)
            self.tabs.addTab(text, name)
            self.log_widgets[name] = (text, logfile)
        layout.addWidget(self.tabs, 2 if mode in ("race", "slam") else 1)
        self.setCentralWidget(root)
        self.setStyleSheet("""
            QMainWindow,QWidget { background:#151d27;color:#dce5ee;font-family:'Noto Sans CJK SC','Sans';font-size:13px; }
            QLabel#title { color:#6dd6c8;font-size:20px;font-weight:700;padding:5px;letter-spacing:1px; }
            QLabel#status { background:#202c39;border:1px solid #304253;border-radius:5px;padding:8px;color:#c7d2df; }
            QLabel#section { color:#78b9d4;font-weight:700;padding:4px; }
            QLabel.node { background:#202c39;border:1px solid #304253;border-radius:5px;padding:5px 8px; }
            QPushButton { background:#253646;border:1px solid #3b566c;border-radius:5px;padding:9px 10px;color:#e3edf5; }
            QPushButton:hover { background:#31516a; } QPushButton:disabled { color:#71808d;background:#202833; }
            QPushButton#emergency { background:#9f2635;border:2px solid #ed5969;color:white;font-size:17px;font-weight:700;padding:12px 20px; }
            QPushButton#emergency:hover { background:#c43043; }
            QPlainTextEdit,QTabWidget::pane { background:#0e141c;border:1px solid #293746;border-radius:4px; }
            QTabBar::tab { background:#202b37;padding:7px 13px;margin-right:2px; }
            QTabBar::tab:selected { background:#31516a;color:white; }
            QSplitter::handle { background:#273543;width:3px; }
            QGroupBox { border:1px solid #304253;border-radius:5px;margin-top:8px;padding:8px 7px 6px;font-weight:600;color:#78b9d4; }
            QGroupBox::title { subcontrol-origin:margin;left:8px;padding:0 4px; }
            QComboBox,QDoubleSpinBox,QSpinBox { background:#0e141c;border:1px solid #344b5d;border-radius:4px;padding:5px;color:#dce5ee; }
            QCheckBox { spacing:7px;color:#dce5ee; }
            QScrollArea { border:0; }
            QProgressBar { border:1px solid #344b5d;border-radius:4px;text-align:center;background:#0e141c;min-height:22px; }
            QProgressBar::chunk { background:#36b7a9;border-radius:3px; }
        """)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh_status_and_logs)
        self.timer.start(600)
        self.refresh_status_and_logs()
        self.append_log(f"控制台就绪：{mode}。任务通过 ./docker/run_real_car.sh 启动；窗口自检不会启动硬件。")
        if self.is_remote:
            self._start_remote_connections()
            if self.remote_config_error:
                self.append_log(self.remote_config_error)

    def check_docker(self):
        if self.is_remote:
            return False, "等待 SSH 状态流确认远端 Docker。"
        try:
            result = run_process(["docker", "info"], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                 text=True, timeout=4, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return False, str(exc)
        return result.returncode == 0, result.stderr.strip()

    def _start_remote_connections(self):
        if self.ui_mode == "imu":
            self.tunnel_state = "无需隧道"
        else:
            self.remote_tunnel_worker = RemoteTunnelWorker(self.remote_config, self.bridge_port, self)
            self.remote_tunnel_worker.connection_state.connect(self._on_tunnel_state)
            self.remote_tunnel_worker.start()

        self.remote_status_worker = RemoteStatusWorker(
            self.remote_config, self.current_video_device(), self.container_name, self
        )
        self.remote_status_worker.frame_received.connect(self._on_remote_status_frame)
        self.remote_status_worker.log_received.connect(self._on_remote_log)
        self.remote_status_worker.connection_state.connect(self._on_remote_connection_state)
        self.remote_status_worker.start()
        self._start_remote_settings_worker(fetch_settings=True)

    def _start_remote_settings_worker(self, fetch_settings=True):
        worker = RemoteSettingsWorker(self.remote_config, fetch_settings=fetch_settings, parent=self)
        worker.completed.connect(
            lambda settings, devices, error, fetch=fetch_settings:
                self._on_remote_settings_completed(settings, devices, error, fetch)
        )
        worker.finished.connect(self._prune_remote_workers)
        self.remote_workers.append(worker)
        if self.ui_mode == "shoot" and hasattr(self, "scan_video_button"):
            self.scan_video_button.setEnabled(False)
        worker.start()

    def _prune_remote_workers(self):
        self.remote_workers = [worker for worker in self.remote_workers if not worker.isFinished()]

    def _on_remote_settings_completed(self, settings, devices, error, fetch_settings):
        self.remote_video_devices = list(devices)
        if self.ui_mode == "shoot" and hasattr(self, "video_device_combo"):
            selected = self.video_device_combo.currentText().strip()
            self.video_device_combo.blockSignals(True)
            self.video_device_combo.clear()
            self.video_device_combo.addItems(self.remote_video_devices)
            if selected and selected not in self.remote_video_devices:
                self.video_device_combo.addItem(selected)
            self.video_device_combo.setCurrentText(selected or self.vision_settings["video_device"])
            self.video_device_combo.blockSignals(False)
            if hasattr(self, "scan_video_button"):
                self.scan_video_button.setEnabled(True)
        if fetch_settings:
            merged = dict(DEFAULT_VISION_SETTINGS)
            if isinstance(settings, dict):
                merged.update(settings)
            self.vision_settings = apply_vision_environment_overrides(merged)
            self.remote_settings_ready = not bool(error)
            if self.ui_mode == "shoot" and hasattr(self, "video_device_combo"):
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
        if self.remote_connection_state == "SSH 已连接":
            self.refresh_status_and_logs()

    def _on_remote_status_frame(self, status):
        self.remote_status = status
        docker_state = status.get("docker", "unknown")
        self.docker_ok = docker_state == "ready"
        self.docker_error = "" if self.docker_ok else (
            "SSH 尚未返回状态" if docker_state == "unknown" else "远端 Docker daemon 不可用"
        )
        self.refresh_status_and_logs()

    def _on_remote_log(self, logfile, content):
        if content == "\x00RESET\x00":
            self.remote_logs[logfile] = ""
            for widget, name in self.log_widgets.values():
                if name == logfile:
                    widget.clear()
            if logfile == "control.log":
                self.readiness_text = ""
            return
        previous = self.remote_logs.get(logfile, "")
        self.remote_logs[logfile] = (previous + content)[-262144:]
        for widget, name in self.log_widgets.values():
            if name == logfile:
                widget.appendPlainText(content.rstrip("\n"))
                widget.verticalScrollBar().setValue(widget.verticalScrollBar().maximum())
        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
        if not process_active:
            return
        self.readiness_text += content
        if self.ui_mode == "imu" and self.action_mode == "imu-cal" and (
            "Starting a 60-second static IMU calibration" in content
            or "Static IMU calibration is active" in content
        ):
            self.calibration_started_at = time.monotonic()
            self.imu_calibration_status = "校准中"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
        if self.ui_mode == "imu" and self.action_mode == "imu-cal" and "60-second Welford calibration complete" in self.readiness_text:
            self.progress.setValue(60)
            self.calibration_started_at = None
            self.imu_calibration_status = "已校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.countdown_label.setText("60s 校准完成并已保存 · 实时监控中")
        if self.ui_mode == "race" and "Enter 1 in the foreground" in self.readiness_text:
            self.race_ready_for_go = True
            if self.auto_start_pending:
                self.auto_start_pending = False
                target_process = self.process
                QTimer.singleShot(400, lambda process=target_process: self._send_start_signal(process))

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
            if emergency:
                button.setObjectName("emergency")
            button.clicked.connect(lambda _checked=False, action=key: self.action(action))
            row.addWidget(button)
            self.buttons[key] = button
        parent.addLayout(row)

    def make_slam_teleop_panel(self):
        box = QGroupBox("建图遥控（WASD 全向移动 · QE 旋转 · 空格急停，松手即停）")
        row = QHBoxLayout(box)
        row.setSpacing(8)
        row.addWidget(QLabel("速度档位"))
        self.teleop_speed_combo = QComboBox()
        self.teleop_speed_combo.addItem("低速（0.15 m/s · 0.45 rad/s）", (0.15, 0.45))
        self.teleop_speed_combo.addItem("中速（0.25 m/s · 0.70 rad/s）", (0.25, 0.70))
        self.teleop_speed_combo.addItem("高速（0.35 m/s · 1.00 rad/s）", (0.35, 1.00))
        self.teleop_speed_combo.setCurrentIndex(1)
        self.teleop_speed_combo.currentIndexChanged.connect(self._on_teleop_speed_changed)
        self.teleop_speed_combo.setFocusPolicy(Qt.NoFocus)
        row.addWidget(self.teleop_speed_combo)
        for label, key_name in (
            ("Q 左转", "q"), ("W 前进", "w"), ("E 右转", "e"),
            ("A 左移", "a"), ("S 后退", "s"), ("D 右移", "d"),
        ):
            btn = QPushButton(label)
            btn.setFocusPolicy(Qt.NoFocus)
            btn.pressed.connect(lambda k=key_name: self._teleop_press(k))
            btn.released.connect(lambda k=key_name: self._teleop_release(k))
            row.addWidget(btn)
        stop_btn = QPushButton("空格 急停")
        stop_btn.setFocusPolicy(Qt.NoFocus)
        stop_btn.clicked.connect(self._teleop_stop_now)
        row.addWidget(stop_btn)
        self.pid_record_active = False
        self.pid_record_button = QPushButton("录 PID/斜坡 CSV")
        self.pid_record_button.setFocusPolicy(Qt.NoFocus)
        self.pid_record_button.clicked.connect(self._toggle_pid_recording)
        row.addWidget(self.pid_record_button)
        self.teleop_status_label = QLabel("待命")
        self.teleop_status_label.setStyleSheet("color:#8fd3f4;padding:0 6px")
        row.addWidget(self.teleop_status_label)
        row.addStretch(1)
        return box

    def _on_teleop_speed_changed(self, _index):
        data = self.teleop_speed_combo.currentData()
        if data:
            self.teleop_linear_speed, self.teleop_angular_speed = data

    def _teleop_press(self, key_name):
        self.teleop_keys.add(key_name)
        self._send_teleop_tick()

    def _teleop_release(self, key_name):
        self.teleop_keys.discard(key_name)
        if not self.teleop_keys:
            self._post_cmd_vel(0.0, 0.0, 0.0)
            if hasattr(self, "teleop_status_label"):
                self.teleop_status_label.setText("已停")

    def _teleop_stop_now(self):
        self.teleop_keys.clear()
        self._post_cmd_vel(0.0, 0.0, 0.0)
        if hasattr(self, "teleop_status_label"):
            self.teleop_status_label.setText("急停 0.0")

    def _send_teleop_tick(self):
        if self.ui_mode != "slam" or not self.teleop_keys:
            return
        if not (self.process and self.process.state() != QProcess.NotRunning):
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
        if not (self.process and self.process.state() != QProcess.NotRunning):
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
        def _send():
            try:
                req = urllib.request.Request(
                    url, data=payload, headers={"Content-Type": "application/json"}, method="POST"
                )
                with urllib.request.urlopen(req, timeout=0.35):
                    pass
            except Exception:
                pass
        threading.Thread(target=_send, daemon=True).start()

    def keyPressEvent(self, event):
        if self.ui_mode == "slam" and not event.isAutoRepeat():
            mapping = {
                Qt.Key_W: "w", Qt.Key_S: "s", Qt.Key_A: "a",
                Qt.Key_D: "d", Qt.Key_Q: "q", Qt.Key_E: "e",
            }
            if event.key() == Qt.Key_Space:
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
                Qt.Key_W: "w", Qt.Key_S: "s", Qt.Key_A: "a",
                Qt.Key_D: "d", Qt.Key_Q: "q", Qt.Key_E: "e",
            }
            key_name = mapping.get(event.key())
            if key_name:
                self._teleop_release(key_name)
                event.accept()
                return
        super().keyReleaseEvent(event)

    def make_camera_panel(self):
        camera_box = QWidget()
        camera_layout = QVBoxLayout(camera_box)
        self.camera_title = QLabel("LIVE CAMERA  /  等待图像源")
        self.camera_title.setObjectName("section")
        self.camera = CrosshairCamera("等待相机画面")
        self.camera.setAlignment(Qt.AlignCenter)
        self.camera.setMinimumSize(420, 320)
        self.camera.set_crosshair(
            self.vision_settings["show_crosshair"],
            self.vision_settings["crosshair_offset_x"],
            self.vision_settings["crosshair_offset_y"],
        )
        self.camera.setStyleSheet("background:#0b1016;border:1px solid #293746;color:#94a3b8")
        camera_layout.addWidget(self.camera_title)
        camera_layout.addWidget(self.camera)
        return camera_box

    def make_vision_settings_panel(self):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(8, 4, 8, 4)
        layout.setSpacing(7)

        title = QLabel("VISION SETTINGS / 视觉设置")
        title.setObjectName("section")
        layout.addWidget(title)

        device_group = QGroupBox("设备与检测（下次连接驱动/启动系统生效）")
        device_form = QFormLayout(device_group)
        device_row = QHBoxLayout()
        self.video_device_combo = QComboBox()
        self.video_device_combo.setEditable(True)
        self.video_device_combo.setMinimumContentsLength(14)
        self.video_device_combo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.video_device_combo.setInsertPolicy(QComboBox.NoInsert)
        device_row.addWidget(self.video_device_combo, 1)
        self.scan_video_button = QPushButton("扫描")
        self.scan_video_button.clicked.connect(lambda _checked=False: self.scan_video_devices(log_result=True))
        device_row.addWidget(self.scan_video_button)
        device_form.addRow("VIDEO_DEVICE", device_row)

        self.tag_size_spin = QDoubleSpinBox()
        self.tag_size_spin.setRange(0.0200, 0.2000)
        self.tag_size_spin.setDecimals(4)
        self.tag_size_spin.setSingleStep(0.005)
        self.tag_size_spin.setSuffix(" m")
        self.tag_size_spin.setToolTip("实测 ArUco 黑框外缘边长，不含白边")
        device_form.addRow("TAG_SIZE (m)", self.tag_size_spin)
        self.target_rate_spin = QDoubleSpinBox()
        self.target_rate_spin.setRange(5.0, 60.0)
        self.target_rate_spin.setDecimals(1)
        self.target_rate_spin.setSingleStep(1.0)
        self.target_rate_spin.setSuffix(" Hz")
        device_form.addRow("TARGET_RATE (Hz)", self.target_rate_spin)
        layout.addWidget(device_group)

        camera_group = QGroupBox("V4L2 格式与曝光")
        camera_form = QFormLayout(camera_group)
        self.apply_v4l2_checkbox = QCheckBox("启动时配置 V4L2 640×480 MJPG")
        camera_form.addRow(self.apply_v4l2_checkbox)
        self.exposure_mode_combo = QComboBox()
        self.exposure_mode_combo.addItem("保持默认", "")
        self.exposure_mode_combo.addItem("手动曝光 (1)", "1")
        self.exposure_mode_combo.addItem("自动曝光 (3)", "3")
        camera_form.addRow("曝光模式", self.exposure_mode_combo)
        self.exposure_absolute_spin = QSpinBox()
        self.exposure_absolute_spin.setRange(1, 5000)
        camera_form.addRow("手动曝光值", self.exposure_absolute_spin)
        self.exposure_mode_combo.currentIndexChanged.connect(
            lambda _index: self.exposure_absolute_spin.setEnabled(self.exposure_mode_combo.currentData() == "1")
        )
        exposure_row = QHBoxLayout()
        self.apply_exposure_button = QPushButton("实时应用曝光")
        self.apply_exposure_button.clicked.connect(self.apply_live_exposure)
        exposure_row.addWidget(self.apply_exposure_button)
        camera_form.addRow(exposure_row)
        layout.addWidget(camera_group)

        crosshair_group = QGroupBox("准星与视觉自检（实时生效）")
        crosshair_form = QFormLayout(crosshair_group)
        self.show_crosshair_checkbox = QCheckBox("显示准星")
        self.show_crosshair_checkbox.toggled.connect(self.update_crosshair)
        crosshair_form.addRow(self.show_crosshair_checkbox)
        offset_row = QHBoxLayout()
        offset_row.addWidget(QLabel("X"))
        self.crosshair_offset_x_spin = QSpinBox()
        self.crosshair_offset_x_spin.setRange(-200, 200)
        offset_row.addWidget(self.crosshair_offset_x_spin)
        offset_row.addWidget(QLabel("Y"))
        self.crosshair_offset_y_spin = QSpinBox()
        self.crosshair_offset_y_spin.setRange(-200, 200)
        offset_row.addWidget(self.crosshair_offset_y_spin)
        self.reset_crosshair_button = QPushButton("归零")
        self.reset_crosshair_button.clicked.connect(self.reset_crosshair_offsets)
        offset_row.addWidget(self.reset_crosshair_button)
        crosshair_form.addRow("准星偏移 (px)", offset_row)
        self.crosshair_offset_x_spin.valueChanged.connect(self.update_crosshair)
        self.crosshair_offset_y_spin.valueChanged.connect(self.update_crosshair)
        self.test_clue_button = QPushButton("测试线索识别")
        self.test_clue_button.clicked.connect(self.test_clue_detection)
        crosshair_form.addRow(self.test_clue_button)
        self.clue_test_result = QLabel("尚未测试")
        self.clue_test_result.setWordWrap(True)
        self.clue_test_result.setStyleSheet("color:#9eabb9")
        crosshair_form.addRow("识别结果", self.clue_test_result)
        layout.addWidget(crosshair_group)

        self.save_vision_button = QPushButton("保存为实车默认")
        self.save_vision_button.clicked.connect(self.save_vision_defaults)
        layout.addWidget(self.save_vision_button)
        self.vision_settings_status = QLabel("")
        self.vision_settings_status.setWordWrap(True)
        layout.addWidget(self.vision_settings_status)
        layout.addStretch(1)
        if not self.is_remote:
            self.scan_video_devices(log_result=False)
        self._populate_vision_controls(self.vision_settings)
        if self.is_remote:
            self.video_device_combo.currentTextChanged.connect(self._selected_video_device_changed)
        scroll.setWidget(panel)
        return scroll

    def _populate_vision_controls(self, settings):
        settings = normalize_vision_settings(settings)
        current_device = settings["video_device"]
        index = self.video_device_combo.findText(current_device)
        if index < 0:
            self.video_device_combo.addItem(current_device)
            index = self.video_device_combo.findText(current_device)
        self.video_device_combo.setCurrentIndex(index)
        self.tag_size_spin.setValue(settings["tag_size"])
        self.target_rate_spin.setValue(settings["target_rate"])
        self.apply_v4l2_checkbox.setChecked(settings["apply_v4l2"])
        mode_index = self.exposure_mode_combo.findData(settings["exposure_mode"])
        self.exposure_mode_combo.setCurrentIndex(max(0, mode_index))
        self.exposure_absolute_spin.setValue(settings["exposure_absolute"])
        self.exposure_absolute_spin.setEnabled(settings["exposure_mode"] == "1")
        self.show_crosshair_checkbox.setChecked(settings["show_crosshair"])
        self.crosshair_offset_x_spin.setValue(settings["crosshair_offset_x"])
        self.crosshair_offset_y_spin.setValue(settings["crosshair_offset_y"])
        self.update_crosshair()

    def scan_video_devices(self, log_result=True):
        if self.is_remote:
            self._start_remote_settings_worker(fetch_settings=False)
            return list(self.remote_video_devices)
        current = self.video_device_combo.currentText().strip()
        devices = sorted(str(item) for item in Path("/dev").glob("video*"))
        self.video_device_combo.clear()
        self.video_device_combo.addItems(devices)
        if current and current not in devices:
            self.video_device_combo.addItem(current)
        if current:
            self.video_device_combo.setCurrentText(current)
        if log_result:
            self.append_log("相机设备扫描：" + (", ".join(devices) if devices else "未发现 /dev/video*"))
        return devices

    def update_crosshair(self, *_args):
        if not hasattr(self, "camera"):
            return
        self.camera.set_crosshair(
            self.show_crosshair_checkbox.isChecked(),
            self.crosshair_offset_x_spin.value(),
            self.crosshair_offset_y_spin.value(),
        )

    def reset_crosshair_offsets(self):
        self.crosshair_offset_x_spin.setValue(0)
        self.crosshair_offset_y_spin.setValue(0)
        self.update_crosshair()

    def _vision_settings_from_controls(self):
        return normalize_vision_settings({
            "video_device": self.video_device_combo.currentText(),
            "tag_size": self.tag_size_spin.value(),
            "target_rate": self.target_rate_spin.value(),
            "apply_v4l2": self.apply_v4l2_checkbox.isChecked(),
            "exposure_mode": self.exposure_mode_combo.currentData(),
            "exposure_absolute": self.exposure_absolute_spin.value(),
            "show_crosshair": self.show_crosshair_checkbox.isChecked(),
            "crosshair_offset_x": self.crosshair_offset_x_spin.value(),
            "crosshair_offset_y": self.crosshair_offset_y_spin.value(),
        })

    def current_video_device(self):
        if self.ui_mode == "shoot" and hasattr(self, "video_device_combo"):
            selected = self.video_device_combo.currentText().strip()
            if selected:
                return selected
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
            self.append_log("正在通过 SSH 原子保存远端视觉设置…")
            worker.start()
            return
        try:
            save_vision_settings(settings)
        except OSError as exc:
            self.vision_settings_status.setText(f"保存失败：{exc}")
            self.append_log(f"保存视觉设置失败：{exc}")
            return
        self.vision_settings = settings
        self.vision_settings_status.setText(f"已保存：{VISION_SETTINGS_PATH}")
        self.append_log(f"视觉设置已保存为实车默认：{VISION_SETTINGS_PATH}")

    def apply_live_exposure(self):
        device = self.video_device_combo.currentText().strip()
        if not device:
            self.append_log("实时应用曝光失败：请先选择相机设备。")
            return
        worker = V4L2ExposureWorker(
            device, self.exposure_mode_combo.currentData(), self.exposure_absolute_spin.value(),
            self.remote_config, self
        )
        self.apply_exposure_button.setEnabled(False)
        self._start_vision_worker(worker, "正在后台查询并应用相机曝光…")

    def test_clue_detection(self):
        name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        worker = ClueDetectionWorker(name, self.remote_config, self)
        self.test_clue_button.setEnabled(False)
        self.clue_test_result.setText("正在调用 /clue_detection …")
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
        if kind == "exposure":
            self.apply_exposure_button.setEnabled(True)
        elif kind == "clue":
            self.test_clue_button.setEnabled(True)
            self.clue_test_result.setText(message or ("识别服务调用成功" if ok else "识别服务调用失败"))

    def update_telemetry(self, data):
        if hasattr(self, "map_canvas"):
            self.map_canvas.set_telemetry(data)
        if not self.process or self.process.state() == QProcess.NotRunning:
            return
        source = data.get("image_source")
        source_label = {"detection": "/target/detection_image · 视觉框选", "raw": "/camera/image_raw · 原图"}.get(
            source, "等待图像源"
        )
        self.camera_title.setText("LIVE CAMERA  /  " + source_label)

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
        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
        if self.ui_mode == "imu" and self.action_mode != "imu-cal":
            calibration_file = self.remote_status.get("imu_calibration")
            if calibration_file == "1":
                self.imu_calibration_status = "已校准"
            elif calibration_file == "0" and self.imu_calibration_status != "已校准":
                self.imu_calibration_status = "未校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
        docker_value = self.remote_status.get("docker", "unknown")
        docker_badge = self.badge("远端 Docker", "ready" if docker_value == "ready" else "offline" if docker_value == "offline" else "unknown")
        hardware = self.log_text("hardware.log")
        nav = self.log_text("nav.log")
        vision = self.log_text("vision.log")
        control = self.log_text("control.log")
        if "video_devices" in self.remote_status:
            video_selected = self.current_video_device() in self.remote_status["video_devices"]
        else:
            video_selected = self._remote_device_exists("video_selected")
        if self.ui_mode == "race":
            modules = [
                ("底盘", self._remote_device_exists("dev_abot"), process_active and "abot_base_driver" in hardware, hardware),
                ("IMU 已校准", self._remote_map_exists("imu_calibration"), process_active and "abot_imu_filter" in hardware, hardware),
                ("A1 雷达", self._remote_device_exists("dev_rplidar"), process_active and ("rplidar_node" in nav or "sllidar_node" in nav), nav),
                ("相机", video_selected, process_active and ("v4l2_camera" in vision or "orbbec_camera" in vision), vision),
                ("Nav2", process_active, process_active and ("bt_navigator is active" in nav or "bt_navigator is active" in self.readiness_text), nav + self.readiness_text),
                ("视觉", process_active, process_active and ("shoot_target_detector" in vision or "shoot_clue_detection" in vision), vision),
                ("主控", process_active, process_active and "shoot_control" in control, control),
                ("地图 field_map", self._remote_map_exists("field_map"), self._remote_map_exists("field_map"), ""),
            ]
        elif self.ui_mode == "slam":
            modules = [
                ("底盘", self._remote_device_exists("dev_abot"), process_active and "abot_base_driver" in hardware, hardware),
                ("IMU", self._remote_map_exists("imu_calibration"), process_active and "abot_imu_filter" in hardware, hardware),
                ("A1 雷达", self._remote_device_exists("dev_rplidar"), process_active and ("rplidar_node" in nav or "sllidar_node" in nav), nav),
                ("SLAM", process_active, process_active and ("slam_toolbox is active" in nav or "slam_toolbox is active" in self.readiness_text), nav + self.readiness_text),
            ]
        elif self.ui_mode == "shoot":
            modules = [
                ("射击串口", self._remote_device_exists("dev_shoot"), process_active and ("abot_shoot_driver" in control or "Shooter ready" in self.readiness_text), control + self.readiness_text),
                ("相机", video_selected, process_active and ("v4l2_camera" in vision or "orbbec_camera" in vision), vision),
            ]
        else:
            modules = [
                ("底盘串口", self._remote_device_exists("dev_abot"), process_active and "abot_base_driver" in hardware, hardware),
                ("校准文件", self._remote_map_exists("imu_calibration"), self._remote_map_exists("imu_calibration"), ""),
            ]
        container_value = self.remote_status.get("container", "unknown")
        container_state = "ready" if container_value == "true" else "offline" if container_value in ("false", "stopped") else "unknown"
        labels = [("Docker", docker_badge), ("命名容器", self.badge("命名容器", container_state))]
        for name, present, ready, log_content in modules:
            failed = self.log_has_failure(log_content, name)
            known = present is not None
            state = ("offline" if failed else "ready" if ready else "running" if process_active and present
                     else "offline" if known and not present else "unknown")
            labels.append((name, self.badge(name, state)))
        for name, text in labels:
            label = self.node_badges.get(name)
            if label is None:
                label = QLabel()
                label.setProperty("class", "node")
                self.node_badges[name] = label
                self.node_status_layout.addWidget(label)
            if label.text() != text:
                label.setText(text)
        if not self.node_status_stretch_added:
            self.node_status_layout.addStretch(1)
            self.node_status_stretch_added = True

        missing_calibration = (
            self.ui_mode in ("race", "slam")
            and "imu_calibration" in self.remote_status
            and not self._remote_map_exists("imu_calibration")
        )
        status_parts = [f"[远程: {self.remote_config['remote']}]", self.remote_connection_state,
                        f"隧道：{self.tunnel_state}"]
        status_parts.append("远端 Docker 正常" if docker_value == "ready" else f"远端 Docker 不可用：{self.docker_error}" if docker_value == "offline" else "等待远端 Docker 状态")
        if missing_calibration:
            status_parts.append("⚠ 未找到 real_maps/imu_calibration.yaml；IMU 可能启动 60 秒静止校准")
        self.status_label.setText("　｜　".join(status_parts))
        if docker_value == "offline":
            self.status_label.setStyleSheet("background:#4b2028;border:1px solid #d94a5c;padding:8px;color:#ffdce0")
        elif missing_calibration:
            self.status_label.setStyleSheet("background:#5a3d12;border:1px solid #d99b2b;padding:8px;color:#ffe4a3")
        else:
            self.status_label.setStyleSheet("background:#153528;border:1px solid #2c8b65;padding:8px;color:#86edb6")
        if self.ui_mode == "imu" and process_active and self.action_mode == "imu-cal" and self.calibration_started_at is not None:
            elapsed = min(60, int(time.monotonic() - self.calibration_started_at))
            self.progress.setValue(elapsed)
            self.countdown_label.setText("60s 静止采样已满 · 等待保存确认" if elapsed >= 60
                                         else f"60s 静止校准中 · 剩余 {60 - elapsed}s")

    def _sync_bridge_workers(self):
        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
        bridge_active = process_active or (self.is_remote and self.remote_status.get("container") == "true")
        if hasattr(self, "telemetry"):
            self.telemetry.set_active(bridge_active)
        if hasattr(self, "camera_worker"):
            self.camera_worker.set_active(bridge_active)

    def refresh_status_and_logs(self):
        self._drain_container_stop_messages()
        self._sync_bridge_workers()
        if self.is_remote:
            self._refresh_remote_status()
            return
        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
        if self.ui_mode == "imu" and self.action_mode != "imu-cal":
            self.imu_calibration_status = "已校准" if (ROOT / "real_maps/imu_calibration.yaml").is_file() else "未校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
        docker_state = self.badge("Docker", "ready" if self.docker_ok else "offline")
        if self.ui_mode == "race":
            hardware = self.log_text("hardware.log")
            nav = self.log_text("nav.log")
            vision = self.log_text("vision.log")
            control = self.log_text("control.log")
            modules = [
                ("底盘", process_active and Path("/dev/abot").exists(),
                 process_active and "abot_base_driver" in hardware, hardware),
                ("IMU 已校准", (ROOT / "real_maps/imu_calibration.yaml").is_file(),
                 process_active and "abot_imu_filter" in hardware, hardware),
                ("A1 雷达", process_active and Path("/dev/rplidar").exists(),
                 process_active and ("rplidar_node" in nav or "sllidar_node" in nav), nav),
                ("相机", process_active and Path(self.current_video_device()).exists(),
                 process_active and ("v4l2_camera" in vision or "orbbec_camera" in vision), vision),
                ("Nav2", process_active, process_active and "bt_navigator is active" in self.readiness_text,
                 nav + self.readiness_text),
                ("视觉", process_active,
                 process_active and ("shoot_target_detector" in vision or "shoot_clue_detection" in vision), vision),
                ("主控", process_active, process_active and "shoot_control" in control, control),
                ("地图 field_map", (ROOT / "real_maps/field_map.yaml").is_file(),
                 (ROOT / "real_maps/field_map.yaml").is_file(), ""),
            ]
        elif self.ui_mode == "slam":
            hardware, nav = self.log_text("hardware.log"), self.log_text("nav.log")
            modules = [
                ("底盘", process_active and Path("/dev/abot").exists(),
                 process_active and "abot_base_driver" in hardware, hardware),
                ("IMU", (ROOT / "real_maps/imu_calibration.yaml").is_file(),
                 process_active and "abot_imu_filter" in hardware, hardware),
                ("A1 雷达", process_active and Path("/dev/rplidar").exists(),
                 process_active and ("rplidar_node" in nav or "sllidar_node" in nav), nav),
                ("SLAM", process_active, process_active and "slam_toolbox is active" in self.readiness_text,
                 nav + self.readiness_text),
            ]
        elif self.ui_mode == "shoot":
            shooter = self.log_text("control.log")
            vision = self.log_text("vision.log")
            modules = [
                ("射击串口", process_active and Path("/dev/shoot").exists(),
                 process_active and ("abot_shoot_driver" in shooter or "Shooter ready" in self.readiness_text),
                 shooter + self.readiness_text),
                ("相机", process_active and Path(self.current_video_device()).exists(),
                 process_active and ("v4l2_camera" in vision or "orbbec_camera" in vision), vision),
            ]
        else:
            hardware = self.log_text("hardware.log")
            modules = [
                ("底盘串口", process_active and Path("/dev/abot").exists(),
                 process_active and "abot_base_driver" in hardware, hardware),
                ("校准文件", (ROOT / "real_maps/imu_calibration.yaml").is_file(),
                 (ROOT / "real_maps/imu_calibration.yaml").is_file(), ""),
            ]
        labels = [("Docker", docker_state)]
        for name, present, ready, log_content in modules:
            failed = self.log_has_failure(log_content, name)
            state = "offline" if failed else "ready" if ready else "running" if process_active and present else "offline" if not present else "unknown"
            labels.append((name, self.badge(name, state)))
        for name, text in labels:
            label = self.node_badges.get(name)
            if label is None:
                label = QLabel()
                label.setProperty("class", "node")
                self.node_badges[name] = label
                self.node_status_layout.addWidget(label)
            if label.text() != text:
                label.setText(text)
        if not self.node_status_stretch_added:
            self.node_status_layout.addStretch(1)
            self.node_status_stretch_added = True

        missing_calibration = (
            self.ui_mode in ("race", "slam")
            and not (ROOT / "real_maps/imu_calibration.yaml").is_file()
        )
        status_parts = [
            "Docker 权限正常" if self.docker_ok
            else f"Docker 权限/服务不可用：{self.docker_error or 'docker info 失败'}"
        ]
        if missing_calibration:
            status_parts.append(
                "⚠ 未找到 real_maps/imu_calibration.yaml；IMU 可能启动 60 秒静止校准并造成数据断流"
            )
        self.status_label.setText("　｜　".join(status_parts))
        if not self.docker_ok:
            self.status_label.setStyleSheet("background:#4b2028;border:1px solid #d94a5c;padding:8px;color:#ffdce0")
        elif missing_calibration:
            self.status_label.setStyleSheet("background:#5a3d12;border:1px solid #d99b2b;padding:8px;color:#ffe4a3")
        else:
            self.status_label.setStyleSheet("background:#153528;border:1px solid #2c8b65;padding:8px;color:#86edb6")

        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
        if self.ui_mode == "imu" and process_active and self.action_mode == "imu-cal" and self.calibration_started_at is not None:
            elapsed = min(60, int(time.monotonic() - self.calibration_started_at))
            self.progress.setValue(elapsed)
            self.countdown_label.setText("60s 静止采样已满 · 等待保存确认" if elapsed >= 60
                                         else f"60s 静止校准中 · 剩余 {60 - elapsed}s")
        for _name, (widget, logfile) in self.log_widgets.items():
            size_path = ROOT / "real_logs" / logfile
            try:
                size = size_path.stat().st_size
                offset = self.log_offsets.get(logfile, 0)
                if size < offset:
                    offset = 0
                if size > offset:
                    with size_path.open("r", encoding="utf-8", errors="replace") as f:
                        f.seek(offset)
                        chunk = f.read()
                        self.log_offsets[logfile] = f.tell()
                    if chunk:
                        widget.appendPlainText(chunk.rstrip("\n"))
                        widget.verticalScrollBar().setValue(widget.verticalScrollBar().maximum())
                        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
                        if process_active and self.ui_mode == "imu" and self.action_mode == "imu-cal" and (
                            "Starting a 60-second static IMU calibration" in chunk
                            or "Static IMU calibration is active" in chunk
                        ):
                            self.calibration_started_at = time.monotonic()
                            self.imu_calibration_status = "校准中"
                            self.imu_panel.set_calibration_status(self.imu_calibration_status)
                        if process_active and self.ui_mode == "imu" and self.action_mode == "imu-cal" and "60-second Welford calibration complete" in chunk:
                            self.progress.setValue(60)
                            self.calibration_started_at = None
                            self.imu_calibration_status = "已校准"
                            self.imu_panel.set_calibration_status(self.imu_calibration_status)
                            self.countdown_label.setText("60s 校准完成并已保存 · 实时监控中")
            except FileNotFoundError:
                pass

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

    def append_log(self, text):
        name = {"race": "主控", "slam": "雷达/SLAM", "shoot": "主控/射击", "imu": "校准日志"}[self.ui_mode]
        widget = self.log_widgets[name][0]
        widget.appendPlainText(text.rstrip("\n"))
        widget.verticalScrollBar().setValue(widget.verticalScrollBar().maximum())

    def set_camera_waiting(self, text):
        if self.camera.pixmap() is None:
            self.camera.setText(text)

    def show_frame(self, jpeg):
        if not self.process or self.process.state() == QProcess.NotRunning:
            return
        image = QImage.fromData(jpeg, "JPEG")
        if not image.isNull():
            self.camera.setPixmap(QPixmap.fromImage(image).scaled(self.camera.size(), Qt.KeepAspectRatio, Qt.FastTransformation))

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
        for widget, _logfile in self.log_widgets.values():
            widget.clear()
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

        for widget, _logfile in self.log_widgets.values():
            widget.clear()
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

    def _vision_settings_for_start(self):
        if self.ui_mode == "shoot":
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

    def _start_remote_action(self, action):
        self.readiness_text = ""
        self.auto_start_pending = False
        if self.remote_status.get("docker") != "ready":
            state = self.remote_status.get("docker", "unknown")
            message = "远端 Docker 尚未确认；等待 SSH 状态或稍后重试。" if state == "unknown" else "远端 Docker 不可用；任务未启动。"
            self.append_log(message)
            return
        if self.remote_start_pending:
            self.append_log("远端启动预检仍在运行，请稍候。")
            return
        self.remote_start_cancelled = False
        self.remote_start_pending = True
        self.remote_start_worker = RemoteStartPreflightWorker(
            self.remote_config, self.container_name, self
        )
        self.remote_start_worker.completed.connect(
            lambda ok, message, requested=action: self._on_remote_start_preflight(ok, message, requested)
        )
        self.remote_start_worker.start()
        self.append_log("正在后台检查远端 Docker/容器并清理本轮旧日志…")

    def _on_remote_start_preflight(self, ok, message, action):
        if self.remote_start_cancelled or not self.remote_start_pending:
            return
        self.remote_start_pending = False
        self.append_log(message)
        if ok:
            for widget, _logfile in self.log_widgets.values():
                widget.clear()
            self.remote_logs.clear()
            self.log_offsets = {logfile: 0 for _widget, logfile in self.log_widgets.values()}
            self.log_cache.clear()
            self.readiness_text = ""
            if self.remote_status_worker:
                self.remote_status_worker.reset_log_offsets()
            self._launch_remote_action(action)

    def _launch_remote_action(self, action):
        run_action = action if action in ("imu-cal", "imu-monitor") else {
            "race": "start", "slam": "slam", "shoot": "shoot", "imu": "imu-cal"
        }[self.ui_mode]
        env = QProcessEnvironment.systemEnvironment()
        values = self.apply_vision_environment(env, self._vision_settings_for_start())
        values["SHOOT_ZHOU_CONTAINER_NAME"] = self.container_name
        for passthrough_key in ("SHOOT_PULSE_MS", "SHOOT_CONTROL_ARGS", "CAMERA_BACKEND", "ORBBEC_LAUNCH_FILE", "CAMERA_PIXEL_FORMAT", "CAMERA_FPS"):
            passthrough_value = os.environ.get(passthrough_key, "").strip()
            if passthrough_value:
                values[passthrough_key] = passthrough_value
        assignments = " ".join(
            shlex.quote(f"{key}={value}") for key, value in values.items()
        )
        root = remote_root_expression(self.remote_config["remote_dir"])
        command = f"cd {root} && env {assignments} ./docker/run_real_car.sh {shlex.quote(run_action)}"
        args = build_ssh_args(self.remote_config, command)
        self.process = QProcess(self)
        self._process_stdout_buffer = ""
        self.process_stop_requested = False
        self.race_ready_for_go = False
        self.process.setProcessEnvironment(env)
        self.process.setWorkingDirectory(str(ROOT))
        self.process.setProgram(args[0])
        self.process.setArguments(args[1:])
        self.process.readyReadStandardOutput.connect(lambda: self._read_process(False))
        self.process.readyReadStandardError.connect(lambda: self._read_process(True))
        self.process.finished.connect(self._process_finished)
        self.process.errorOccurred.connect(lambda error: self.append_log(f"SSH 进程错误：{error}"))
        self.action_mode = action
        if self.ui_mode == "imu":
            self.imu_panel.reset_stream()
        self.process.start()
        if self.ui_mode == "imu" and action == "imu-cal":
            self.calibration_started_at = None
            self.imu_calibration_status = "校准中"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.progress.setValue(0)
            self.countdown_label.setText("等待校准启动")
        elif self.ui_mode == "imu" and action == "imu-monitor":
            self.imu_calibration_status = "已校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.countdown_label.setText("实时监控中 · 已加载校准文件")
        self.append_log(f"远端启动：{self.remote_config['remote']} · {run_action}")
        self.refresh_status_and_logs()

    def start_action(self, action):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.append_log("已有任务运行，请先急停。")
            return
        if self.is_remote:
            self._start_remote_action(action)
            return
        self.readiness_text = ""
        self.auto_start_pending = False
        self.docker_ok, self.docker_error = self.check_docker()
        if not self.docker_ok:
            self.append_log("docker info 未通过；请先在终端配置 Docker daemon 权限，再启动任务。")
            return
        program = "/usr/bin/script"
        if not Path(program).exists():
            self.append_log("缺少 /usr/bin/script（util-linux），无法连接交互式 Docker 输入。")
            return
        if not self._prepare_logs_for_start():
            return
        run_action = action if action in ("imu-cal", "imu-monitor") else {
            "race": "start", "slam": "slam", "shoot": "shoot", "imu": "imu-cal"
        }[self.ui_mode]
        command = f"./docker/run_real_car.sh {run_action}"
        self.process = QProcess(self)
        self._process_stdout_buffer = ""
        self.process_stop_requested = False
        self.race_ready_for_go = False
        self.process.setWorkingDirectory(str(ROOT))
        env = self.process.processEnvironment()
        env.insert("TERM", "xterm-256color")
        self.apply_vision_environment(env, self._vision_settings_for_start())
        self.process.setProcessEnvironment(env)
        self.process.setProgram(program)
        self.process.setArguments(["-qefc", command, "/dev/null"])
        self.process.readyReadStandardOutput.connect(lambda: self._read_process(False))
        self.process.readyReadStandardError.connect(lambda: self._read_process(True))
        self.process.finished.connect(self._process_finished)
        self.process.errorOccurred.connect(lambda error: self.append_log(f"进程错误：{error}"))
        self.action_mode = action
        if self.ui_mode == "imu":
            self.imu_panel.reset_stream()
        self.process.start()
        if self.ui_mode == "imu" and action == "imu-cal":
            self.calibration_started_at = None
            self.imu_calibration_status = "校准中"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.progress.setValue(0)
            self.countdown_label.setText("等待校准启动")
        elif self.ui_mode == "imu" and action == "imu-monitor":
            self.imu_calibration_status = "已校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.countdown_label.setText("实时监控中 · 已加载校准文件")
        self.append_log(f"启动：{command}")
        self.refresh_status_and_logs()

    def _read_process(self, is_error):
        if not self.process:
            return
        data = self.process.readAllStandardError() if is_error else self.process.readAllStandardOutput()
        text = bytes(data).decode(errors="replace")
        if not text:
            return
        if is_error:
            self.append_log(text)
            if self.process.state() != QProcess.NotRunning:
                self.readiness_text += text
        else:
            self._process_stdout_buffer += text
            lines = self._process_stdout_buffer.split("\n")
            self._process_stdout_buffer = lines.pop()
            for line in lines:
                self._handle_process_output_line(line)

    def _handle_process_output_line(self, line):
        line = line.rstrip("\r")
        if line.startswith("IMU_DATA ") and self.ui_mode == "imu":
            parts = line.split()
            if len(parts) == 8:
                try:
                    values = [float(value) for value in parts[2:]]
                except ValueError:
                    self.append_log(f"IMU 数据行解析失败：{line}")
                else:
                    self.imu_panel.add_sample(*values)
            return
        if line:
            self.append_log(line)
            if self.process and self.process.state() != QProcess.NotRunning:
                self.readiness_text += line + "\n"
                if self.ui_mode == "imu" and self.action_mode == "imu-cal" and (
                    "IMU calibration saved to /ws/real_maps/imu_calibration.yaml" in line
                ):
                    self.progress.setValue(60)
                    self.calibration_started_at = None
                    self.imu_calibration_status = "已校准"
                    self.imu_panel.set_calibration_status(self.imu_calibration_status)
                    self.countdown_label.setText("60s 校准完成并已保存 · 实时监控中")
                if self.ui_mode == "race" and "Enter 1 in the foreground" in self.readiness_text:
                    self.race_ready_for_go = True
                    if self.auto_start_pending:
                        self.auto_start_pending = False
                        target_process = self.process
                        QTimer.singleShot(400, lambda process=target_process: self._send_start_signal(process))

    def _process_finished(self, code, status):
        completed_action = self.action_mode
        stop_requested = self.process_stop_requested
        self.process_stop_requested = False
        self.race_ready_for_go = False
        self.auto_start_pending = False
        self.readiness_text = ""
        if self.ui_mode == "imu":
            self.calibration_started_at = None
        if hasattr(self, "camera") and hasattr(self, "camera_title"):
            self.camera.setPixmap(QPixmap())
            self.camera.setText("任务已停止 · 等待相机画面")
            self.camera_title.setText("LIVE CAMERA  /  已停止")
        self.append_log(f"任务结束：退出码 {code}，状态 {'正常' if status == QProcess.NormalExit else '异常'}")
        self.action_mode = None
        if (self.ui_mode == "imu" and completed_action == "imu-cal" and code != 0
                and self.imu_calibration_status != "已校准"):
            self.imu_calibration_status = "未校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.countdown_label.setText("校准已中止")
        elif (self.ui_mode == "imu" and completed_action == "imu-monitor" and code != 0
              and not stop_requested):
            self.imu_calibration_status = "未校准"
            self.imu_panel.set_calibration_status(self.imu_calibration_status)
            self.countdown_label.setText("监控启动失败 · 校准文件未加载")
        self._process_stdout_buffer = ""
        self.refresh_status_and_logs()

    def send_input(self, data):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.process.write(data)
            self.process.waitForBytesWritten(100)
        else:
            self.append_log("当前没有运行中的任务。")

    def _send_start_signal(self, target_process):
        if (target_process is not None and self.process is target_process
                and target_process.state() != QProcess.NotRunning and not self.process_stop_requested):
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

    def action(self, key):
        if key in ("start", "slam", "shoot", "imu-cal", "imu-monitor"):
            self.start_action(key)
        elif key == "imu-zero":
            self.imu_panel.zero_yaw()
        elif key == "go":
            if not self.process or self.process.state() == QProcess.NotRunning:
                self.append_log("请先启动系统，再一键起跑。")
            elif self.race_ready_for_go or "Enter 1 in the foreground" in self.readiness_text:
                self.send_input(b"1\n")
                self.append_log("已发送起跑信号 1。")
            else:
                self.auto_start_pending = True
                self.append_log("已排队：Nav2 就绪并进入起跑等待后自动发送 1。")
        elif key == "fire":
            if not self.process or self.process.state() == QProcess.NotRunning:
                self.append_log("请先点“连接驱动”，再单发射击。")
                return
            self.send_input(b"\n")
            self.append_log("已发送单发射击输入。")
        elif key in ("save-stop", "stop"):
            target_proc = self.process
            self.process_stop_requested = True
            self.auto_start_pending = False
            self.race_ready_for_go = False
            self.readiness_text = ""
            if self.ui_mode == "imu":
                self.calibration_started_at = None
                if self.action_mode == "imu-cal" and self.imu_calibration_status != "已校准":
                    self.imu_calibration_status = "未校准"
                    self.imu_panel.set_calibration_status(self.imu_calibration_status)
                    self.countdown_label.setText("校准已中止")
            if self.is_remote:
                if self.remote_start_pending:
                    self.remote_start_cancelled = True
                    self.remote_start_pending = False
                    if self.remote_start_worker is not None and self.remote_start_worker.isRunning():
                        self.remote_start_worker.stop()
                    self.append_log("已取消尚未完成的远端启动预检。")
                running = target_proc and target_proc.state() != QProcess.NotRunning
                if running and self.ui_mode == "shoot" and key == "stop":
                    self.send_input(b"q\n")
                timeout = 15 if key == "save-stop" else 2
                self._stop_named_container(stop_timeout=timeout)
                self.append_log("已通过 SSH 请求停止并清理远端命名容器。")
                if running:
                    QTimer.singleShot((timeout + 5) * 1000,
                                      lambda process=target_proc: self._force_stop_if_needed(process))
                return
            if target_proc and target_proc.state() != QProcess.NotRunning:
                self.send_input(b"\x03")
                if key == "save-stop":
                    self.append_log("已请求停止建图并保存 field_map.yaml。")
                else:
                    self.append_log("已发送急停/清理信号。")
                timeout_ms = 15000 if key == "save-stop" else 3000
                QTimer.singleShot(
                    timeout_ms,
                    lambda process=target_proc: self._force_stop_if_needed(process),
                )
            else:
                self._stop_named_container(stop_timeout=15 if key == "save-stop" else 2)
                self.append_log("当前没有前台任务；已检查命名容器。")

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
        if target_process is None or self.process is not target_process or target_process.state() == QProcess.NotRunning:
            return
        self.append_log("停止等待超时，开始停止命名 Docker 容器。")
        self._stop_named_container()
        if self.process is target_process and target_process.state() != QProcess.NotRunning:
            target_process.terminate()
            QTimer.singleShot(
                1500,
                lambda process=target_process: process.kill()
                if self.process is process and process.state() != QProcess.NotRunning
                else None,
            )

    def _close_remote(self, event):
        if hasattr(self, "teleop_timer"):
            self.teleop_timer.stop()
            self.teleop_keys.clear()
        if hasattr(self, "timer"):
            self.timer.stop()
        self.remote_start_cancelled = True
        self.remote_start_pending = False
        process_running = self.process is not None and self.process.state() != QProcess.NotRunning
        container_running = self.remote_status.get("container") == "true"
        stoppable = [
            worker for worker in (
                self.remote_start_worker,
                self.remote_status_worker,
                self.remote_tunnel_worker,
                getattr(self, "telemetry", None),
                getattr(self, "camera_worker", None),
            )
            if worker is not None
        ]
        for worker in stoppable:
            worker.stop()
        for worker in stoppable:
            if worker.isRunning():
                worker.wait(600)
        for worker in self._vision_workers:
            if worker.isRunning():
                worker.wait(1500)
        for worker in list(self.remote_workers):
            if worker.isRunning():
                worker.wait(1000)
        if process_running or container_running:
            timeout = 15 if self.ui_mode == "slam" and process_running else 2
            self._stop_named_container(minimal_blocking=True, stop_timeout=timeout)
        if self.process and self.process.state() != QProcess.NotRunning:
            self.process.waitForFinished(400)
            if self.process.state() != QProcess.NotRunning:
                self.process.terminate()
                self.process.waitForFinished(600)
            if self.process.state() != QProcess.NotRunning:
                self.process.kill()
                self.process.waitForFinished(500)
        event.accept()

    def closeEvent(self, event):
        if self.is_remote:
            self._close_remote(event)
            return
        if hasattr(self, "teleop_timer"):
            self.teleop_timer.stop()
            self.teleop_keys.clear()
        if hasattr(self, "timer"):
            self.timer.stop()
        process_running = self.process is not None and self.process.state() != QProcess.NotRunning
        for worker in (getattr(self, "telemetry", None), getattr(self, "camera_worker", None)):
            if worker is not None:
                worker.stop()
        for worker in (getattr(self, "telemetry", None), getattr(self, "camera_worker", None)):
            if worker is not None and worker.isRunning():
                worker.wait(600)
        for worker in self._vision_workers:
            if worker.isRunning():
                worker.wait(1500)
        if process_running:
            self.send_input(b"\x03")
            self.process.waitForFinished(2500)
            self._stop_named_container(minimal_blocking=True)
        if self.process and self.process.state() != QProcess.NotRunning:
            self.process.waitForFinished(1500)
            if self.process.state() != QProcess.NotRunning:
                self.process.terminate()
                self.process.waitForFinished(1000)
            if self.process.state() != QProcess.NotRunning:
                self.process.kill()
                self.process.waitForFinished(1000)
        event.accept()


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
    window = MainWindow(args.mode, remote_config, remote_config_error)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
