#!/usr/bin/env python3
"""Native Qt console for the ShootCar real-car Docker workflow."""
import json
import math
import os
import queue
import re
import threading
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

import numpy as np

from PyQt5.QtCore import QProcess, QThread, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtCore import QPointF, QRectF
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFormLayout, QGroupBox,
    QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton, QPlainTextEdit,
    QProgressBar, QScrollArea, QSpinBox, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

ROOT = Path(__file__).resolve().parent
BRIDGE = "http://127.0.0.1:8766"
VISION_SETTINGS_PATH = ROOT / "real_maps" / "vision_settings.json"
DEFAULT_VISION_SETTINGS = {
    "video_device": "/dev/video0", "tag_size": 0.07, "target_rate": 15.0,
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
        "target_rate": _bounded_float(values.get("target_rate"), 15.0, 5.0, 30.0),
        "apply_v4l2": False if apply_v4l2 is None else apply_v4l2,
        "exposure_mode": mode,
        "exposure_absolute": _bounded_int(values.get("exposure_absolute"), 156, 1, 5000),
        "show_crosshair": True if show_crosshair is None else show_crosshair,
        "crosshair_offset_x": _bounded_int(values.get("crosshair_offset_x"), 0, -200, 200),
        "crosshair_offset_y": _bounded_int(values.get("crosshair_offset_y"), 0, -200, 200),
    }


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

    def run(self):
        map_version = None
        cached_map = None
        while not self.isInterruptionRequested():
            try:
                url = BRIDGE + "/api/telemetry"
                if map_version is not None:
                    url += "?map_version={}".format(map_version)
                with urllib.request.urlopen(url, timeout=1.2) as response:
                    data = json.loads(response.read())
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
            self.msleep(500)


class CameraWorker(QThread):
    frame = pyqtSignal(bytes)
    state = pyqtSignal(str)

    def run(self):
        while not self.isInterruptionRequested():
            try:
                self.state.emit("正在连接遥测桥相机流…")
                with urllib.request.urlopen(BRIDGE + "/stream/camera.mjpg", timeout=5) as response:
                    buf = bytearray()
                    while not self.isInterruptionRequested():
                        chunk = response.read(4096)
                        if not chunk:
                            break
                        buf.extend(chunk)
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
                            self.frame.emit(bytes(buf[start:end + 2]))
                            del buf[:end + 2]
            except Exception:
                self.state.emit("等待相机/遥测桥（127.0.0.1:8766）")
                self.msleep(1500)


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


class V4L2ExposureWorker(QThread):
    completed = pyqtSignal(str, bool, str)

    def __init__(self, device, mode, absolute_value, parent=None):
        super().__init__(parent)
        self.device = device
        self.mode = mode
        self.absolute_value = absolute_value

    def run(self):
        try:
            listed = subprocess.run(
                ["v4l2-ctl", "-d", self.device, "--list-ctrls"],
                capture_output=True, text=True, timeout=5, check=False,
            )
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
            message = "；".join(warnings) or "曝光模式为保持默认，未修改控件"
            self.completed.emit("exposure", not warnings, message)
            return
        try:
            applied = subprocess.run(
                ["v4l2-ctl", "-d", self.device, f"--set-ctrl={','.join(controls)}"],
                capture_output=True, text=True, timeout=5, check=False,
            )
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

    def __init__(self, container_name, parent=None):
        super().__init__(parent)
        self.container_name = container_name

    def run(self):
        try:
            state = subprocess.run(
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
        command = (
            "source /opt/ros/jazzy/setup.bash && "
            "source /ws/ros2_ws/install/setup.bash && "
            "ros2 service call /clue_detection std_srvs/srv/Trigger '{}'"
        )
        try:
            result = subprocess.run(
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

    def __init__(self, mode):
        super().__init__()
        self.ui_mode = mode
        self.vision_settings = load_vision_settings()
        self._vision_workers = []
        self.setWindowTitle(f"ShootCar · {self.MODE_NAMES[mode]}")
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
            self.telemetry = TelemetryWorker()
            self.telemetry.received.connect(self.update_telemetry)
            self.telemetry.start()
        elif mode == "shoot":
            split = QSplitter(Qt.Horizontal)
            camera_panel = self.make_camera_panel()
            self.camera.setMinimumSize(420, 320)
            split.addWidget(camera_panel)
            split.addWidget(self.make_vision_settings_panel())
            split.setStretchFactor(0, 3)
            split.setStretchFactor(1, 2)
            layout.addWidget(split, 3)
            self.telemetry = TelemetryWorker()
            self.telemetry.received.connect(self.update_telemetry)
            self.telemetry.start()
        else:
            self.countdown_label = QLabel("等待校准启动")
            self.countdown_label.setObjectName("section")
            layout.addWidget(self.countdown_label)
            self.progress = QProgressBar()
            self.progress.setRange(0, 60)
            self.progress.setValue(0)
            layout.addWidget(self.progress)

        if mode != "imu":
            self.camera_worker = CameraWorker()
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

    @staticmethod
    def check_docker():
        try:
            result = subprocess.run(["docker", "info"], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
                                    text=True, timeout=4, check=False)
        except (OSError, subprocess.TimeoutExpired) as exc:
            return False, str(exc)
        return result.returncode == 0, result.stderr.strip()

    def add_action_buttons(self, parent):
        row = QHBoxLayout()
        if self.ui_mode == "race":
            actions = [("启动系统", "start", False), ("一键起跑", "go", False), ("急停", "stop", True)]
        elif self.ui_mode == "slam":
            actions = [("开始建图", "slam", False), ("保存地图并停止", "save-stop", False), ("急停", "stop", True)]
        elif self.ui_mode == "shoot":
            actions = [("连接驱动", "shoot", False), ("单发射击", "fire", False), ("急停", "stop", True)]
        else:
            actions = [("开始 60s 校准", "imu-cal", False), ("中止", "stop", True)]
        for label, key, emergency in actions:
            button = QPushButton(label)
            if emergency:
                button.setObjectName("emergency")
            button.clicked.connect(lambda _checked=False, action=key: self.action(action))
            row.addWidget(button)
            self.buttons[key] = button
        parent.addLayout(row)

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
        self.target_rate_spin.setRange(5.0, 30.0)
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
        self.scan_video_devices(log_result=False)
        self._populate_vision_controls(self.vision_settings)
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
            device, self.exposure_mode_combo.currentData(), self.exposure_absolute_spin.value(), self
        )
        self.apply_exposure_button.setEnabled(False)
        self._start_vision_worker(worker, "正在后台查询并应用相机曝光…")

    def test_clue_detection(self):
        name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        worker = ClueDetectionWorker(name, self)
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

    def refresh_status_and_logs(self):
        self._drain_container_stop_messages()
        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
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
                 process_active and "v4l2_camera" in vision, vision),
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
                 process_active and "v4l2_camera" in vision, vision),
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

        if self.ui_mode == "imu" and self.calibration_started_at is not None:
            elapsed = min(60, int(time.monotonic() - self.calibration_started_at))
            self.progress.setValue(elapsed)
            self.countdown_label.setText("校准完成" if elapsed >= 60 else f"60s 静止校准中 · 剩余 {60 - elapsed}s")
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
                        if self.ui_mode == "imu" and (
                            "Starting a 60-second static IMU calibration" in chunk
                            or "Static IMU calibration is active" in chunk
                        ):
                            self.calibration_started_at = time.monotonic()
                        if self.ui_mode == "imu" and "60-second Welford calibration complete" in chunk:
                            self.progress.setValue(60)
                            self.countdown_label.setText("60s 校准完成并已保存")
            except FileNotFoundError:
                pass

    def log_text(self, logfile):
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
        image = QImage.fromData(jpeg, "JPEG")
        if not image.isNull():
            self.camera.setPixmap(QPixmap.fromImage(image).scaled(self.camera.size(), Qt.KeepAspectRatio, Qt.FastTransformation))

    def _prepare_logs_for_start(self):
        name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        try:
            state = subprocess.run(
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

    def start_action(self, action):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.append_log("已有任务运行，请先急停。")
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
        run_action = {"race": "start", "slam": "slam", "shoot": "shoot", "imu": "imu-cal"}[self.ui_mode]
        command = f"./docker/run_real_car.sh {run_action}"
        self.process = QProcess(self)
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
        self.process.start()
        if self.ui_mode == "imu":
            self.calibration_started_at = None
            self.progress.setValue(0)
            self.countdown_label.setText("等待校准启动")
        self.append_log(f"启动：{command}")
        self.refresh_status_and_logs()

    def _read_process(self, is_error):
        if not self.process:
            return
        data = self.process.readAllStandardError() if is_error else self.process.readAllStandardOutput()
        text = bytes(data).decode(errors="replace")
        if text:
            self.append_log(text)
            self.readiness_text += text
            if self.ui_mode == "race" and "Enter 1 in the foreground" in self.readiness_text:
                if self.auto_start_pending:
                    self.auto_start_pending = False
                    QTimer.singleShot(1200, self._send_start_signal)

    def _process_finished(self, code, status):
        self.append_log(f"任务结束：退出码 {code}，状态 {'正常' if status == QProcess.NormalExit else '异常'}")
        self.action_mode = None
        if self.ui_mode == "imu" and code == 0:
            self.progress.setValue(60)
            self.countdown_label.setText("60s 校准完成并已保存")
        self.refresh_status_and_logs()

    def send_input(self, data):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.process.write(data)
            self.process.waitForBytesWritten(100)
        else:
            self.append_log("当前没有运行中的任务。")

    def _send_start_signal(self):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.send_input(b"1\n")
            self.append_log("已自动发送起跑信号 1。")

    def action(self, key):
        if key in ("start", "slam", "shoot", "imu-cal"):
            self.start_action(key)
        elif key == "go":
            if not self.process or self.process.state() == QProcess.NotRunning:
                self.append_log("请先启动系统，再一键起跑。")
            elif "Enter 1 in the foreground" in self.readiness_text:
                self.send_input(b"1\n")
                self.append_log("已发送起跑信号 1。")
            else:
                self.auto_start_pending = True
                self.append_log("已排队：Nav2 就绪并进入起跑等待后自动发送 1。")
        elif key == "fire":
            self.send_input(b"\n")
            self.append_log("已发送单发射击输入。")
        elif key in ("save-stop", "stop"):
            if self.process and self.process.state() != QProcess.NotRunning:
                self.send_input(b"\x03")
                if key == "save-stop":
                    self.append_log("已请求停止建图并保存 field_map.yaml。")
                else:
                    self.append_log("已发送急停/清理信号。")
                timeout_ms = 15000 if key == "save-stop" else 3000
                QTimer.singleShot(
                    timeout_ms,
                    self._force_stop_if_needed,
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
        name = os.environ.get("SHOOT_ZHOU_CONTAINER_NAME", "shoot_zhou_real_active")
        if minimal_blocking:
            try:
                state = subprocess.run(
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
                    stopped = subprocess.run(
                        ["docker", "stop", "-t", str(stop_timeout), name],
                        capture_output=True, text=True, timeout=stop_timeout + 0.5, check=False,
                    )
                    if stopped.returncode != 0:
                        subprocess.run(
                            ["docker", "kill", name], capture_output=True, text=True,
                            timeout=0.8, check=False,
                        )
                except (OSError, subprocess.TimeoutExpired):
                    try:
                        subprocess.run(
                            ["docker", "kill", name], capture_output=True, text=True,
                            timeout=0.8, check=False,
                        )
                    except (OSError, subprocess.TimeoutExpired) as exc:
                        self.append_log(f"关闭时无法强制停止容器 {name}：{exc}")
            try:
                subprocess.run(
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
                    return subprocess.run(args, capture_output=True, text=True, timeout=timeout, check=False)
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

    def _force_stop_if_needed(self):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.append_log("停止等待超时，开始停止命名 Docker 容器。")
        self._stop_named_container()
        if self.process and self.process.state() != QProcess.NotRunning:
            self.process.terminate()
            QTimer.singleShot(
                1500,
                lambda: self.process.kill()
                if self.process and self.process.state() != QProcess.NotRunning
                else None,
            )

    def closeEvent(self, event):
        if hasattr(self, "telemetry"):
            self.telemetry.requestInterruption()
            self.telemetry.wait(1500)
        if hasattr(self, "camera_worker"):
            self.camera_worker.requestInterruption()
            self.camera_worker.wait(5500)
        for worker in self._vision_workers:
            worker.wait(11000)
        if self.process and self.process.state() != QProcess.NotRunning:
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
    args, _qt_args = parser.parse_known_args()
    app = QApplication([sys.argv[0]])
    app.setApplicationName("ShootCar Console")
    window = MainWindow(args.mode)
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())
