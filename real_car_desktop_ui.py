#!/usr/bin/env python3
"""Native Qt console for the ShootCar real-car Docker workflow."""
import json
import math
import os
import subprocess
import sys
import time
import urllib.request
from pathlib import Path

from PyQt5.QtCore import QProcess, QThread, QTimer, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtCore import QPointF, QRectF
from PyQt5.QtWidgets import (
    QApplication, QHBoxLayout, QLabel, QMainWindow, QMessageBox, QPushButton,
    QPlainTextEdit, QProgressBar, QSplitter, QTabWidget, QVBoxLayout, QWidget,
)

ROOT = Path(__file__).resolve().parent
BRIDGE = "http://127.0.0.1:8766"


class TelemetryWorker(QThread):
    received = pyqtSignal(dict)

    def run(self):
        while not self.isInterruptionRequested():
            try:
                with urllib.request.urlopen(BRIDGE + "/api/telemetry", timeout=1.2) as response:
                    self.received.emit(json.loads(response.read()))
            except Exception:
                self.received.emit({})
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
        self.setFocusPolicy(Qt.StrongFocus)

    def set_telemetry(self, data):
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
        cells = grid.get("data", [])
        if not w or not h or len(cells) < w * h or res <= 0:
            return
        image = QImage(w, h, QImage.Format_RGB32)
        for row in range(h):
            for col in range(w):
                value = cells[row * w + col]
                shade = 28 if value < 0 else int(245 - min(100, max(0, value)) * 1.8)
                image.setPixelColor(col, h - 1 - row, QColor(shade, shade, shade))
        image = image.scaled(w, h, Qt.IgnoreAspectRatio, Qt.FastTransformation)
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
    def paintEvent(self, event):
        super().paintEvent(event)
        if self.pixmap() is None:
            return
        painter = QPainter(self)
        painter.setPen(QPen(QColor(255, 72, 72, 210), 2))
        cx, cy = self.width() // 2, self.height() // 2
        painter.drawLine(cx - 18, cy, cx + 18, cy)
        painter.drawLine(cx, cy - 18, cx, cy + 18)


class MainWindow(QMainWindow):
    MODE_NAMES = {"race": "一键跑全程", "slam": "一键建图", "shoot": "射击测试", "imu": "IMU 60s 校准"}

    def __init__(self, mode):
        super().__init__()
        self.ui_mode = mode
        self.setWindowTitle(f"ShootCar · {self.MODE_NAMES[mode]}")
        self.resize(1420, 960)
        self.process = None
        self.action_mode = None
        self.log_offsets = {}
        self.log_widgets = {}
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
            camera_panel = self.make_camera_panel()
            self.camera.setMinimumSize(720, 430)
            layout.addWidget(camera_panel, 1)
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
        self.camera.setStyleSheet("background:#0b1016;border:1px solid #293746;color:#94a3b8")
        camera_layout.addWidget(self.camera_title)
        camera_layout.addWidget(self.camera)
        return camera_box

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

    def refresh_status_and_logs(self):
        process_active = self.process is not None and self.process.state() != QProcess.NotRunning
        docker_state = self.badge("Docker", "ready" if self.docker_ok else "offline")
        if self.ui_mode == "race":
            hardware = self.log_text("hardware.log")
            nav = self.log_text("nav.log")
            vision = self.log_text("vision.log")
            modules = [
                ("底盘", process_active and Path("/dev/abot").exists(), process_active and "abot_base_driver" in hardware),
                ("IMU 已校准", (ROOT / "real_maps/imu_calibration.yaml").is_file(), process_active and "abot_imu_filter" in hardware),
                ("A1 雷达", process_active and Path("/dev/rplidar").exists(), process_active and "rplidar_node" in nav),
                ("相机", process_active and Path("/dev/video0").exists(), process_active and "v4l2_camera" in vision),
                ("Nav2", process_active, process_active and "bt_navigator is active" in self.readiness_text),
                ("视觉", process_active, process_active and ("shoot_target_detector" in vision or "shoot_clue_detection" in vision)),
                ("地图 field_map", (ROOT / "real_maps/field_map.yaml").is_file(), (ROOT / "real_maps/field_map.yaml").is_file()),
            ]
        elif self.ui_mode == "slam":
            hardware, nav = self.log_text("hardware.log"), self.log_text("nav.log")
            modules = [("底盘", process_active and Path("/dev/abot").exists(), process_active and "abot_base_driver" in hardware),
                       ("IMU", (ROOT / "real_maps/imu_calibration.yaml").is_file(), process_active and "abot_imu_filter" in hardware),
                       ("A1 雷达", process_active and Path("/dev/rplidar").exists(), process_active and "rplidar_node" in nav),
                       ("SLAM", process_active, process_active and "slam_toolbox is active" in self.readiness_text)]
        elif self.ui_mode == "shoot":
            shooter = self.log_text("control.log")
            vision = self.log_text("vision.log")
            modules = [("射击串口", process_active and Path("/dev/shoot").exists(), process_active and ("abot_shoot_driver" in shooter or "Shooter ready" in self.readiness_text)),
                       ("相机", process_active and Path("/dev/video0").exists(), process_active and "v4l2_camera" in vision)]
        else:
            modules = [("底盘串口", process_active and Path("/dev/abot").exists(), process_active and "abot_base_driver" in self.log_text("hardware.log")),
                       ("校准文件", (ROOT / "real_maps/imu_calibration.yaml").is_file(), (ROOT / "real_maps/imu_calibration.yaml").is_file())]
        while self.node_status_layout.count():
            item = self.node_status_layout.takeAt(0)
            widget = item.widget()
            if widget:
                widget.deleteLater()
        labels = [docker_state]
        for name, present, ready in modules:
            state = "ready" if ready else "running" if process_active and present else "offline" if not present else "unknown"
            labels.append(self.badge(name, state))
        for text in labels:
            label = QLabel(text)
            label.setProperty("class", "node")
            self.node_status_layout.addWidget(label)
        self.node_status_layout.addStretch(1)
        self.status_label.setText("Docker 权限正常" if self.docker_ok else f"Docker 权限/服务不可用：{self.docker_error or 'docker info 失败'}")
        self.status_label.setStyleSheet("background:#153528;border:1px solid #2c8b65;padding:8px;color:#86edb6" if self.docker_ok else "background:#4b2028;border:1px solid #d94a5c;padding:8px;color:#ffdce0")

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
                        if self.ui_mode == "imu" and "Starting a 60-second static IMU calibration" in chunk:
                            self.calibration_started_at = time.monotonic()
                        if self.ui_mode == "imu" and "60-second Welford calibration complete" in chunk:
                            self.progress.setValue(60)
                            self.countdown_label.setText("60s 校准完成并已保存")
            except FileNotFoundError:
                pass

    def log_text(self, logfile):
        try:
            return (ROOT / "real_logs" / logfile).read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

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
            self.camera.setPixmap(QPixmap.fromImage(image).scaled(self.camera.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

    def start_action(self, action):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.append_log("已有任务运行，请先急停。")
            return
        if not self.docker_ok:
            self.append_log("docker info 未通过；请先在终端配置 Docker daemon 权限，再启动任务。")
            return
        program = "/usr/bin/script"
        if not Path(program).exists():
            self.append_log("缺少 /usr/bin/script（util-linux），无法连接交互式 Docker 输入。")
            return
        run_action = {"race": "start", "slam": "slam", "shoot": "shoot", "imu": "imu-cal"}[self.ui_mode]
        command = f"./docker/run_real_car.sh {run_action}"
        self.process = QProcess(self)
        self.process.setWorkingDirectory(str(ROOT))
        env = self.process.processEnvironment()
        env.insert("TERM", "xterm-256color")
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
                QTimer.singleShot(2500, self._force_stop_if_needed)
            else:
                self.append_log("当前没有运行中的任务。")

    def _force_stop_if_needed(self):
        if self.process and self.process.state() != QProcess.NotRunning:
            self.append_log("等待清理超时，向任务进程发送终止信号。")
            self.process.terminate()
            QTimer.singleShot(1500, lambda: self.process.kill() if self.process and self.process.state() != QProcess.NotRunning else None)

    def closeEvent(self, event):
        if hasattr(self, "telemetry"):
            self.telemetry.requestInterruption()
            self.telemetry.wait(1500)
        if hasattr(self, "camera_worker"):
            self.camera_worker.requestInterruption()
            self.camera_worker.wait(5500)
        if self.process and self.process.state() != QProcess.NotRunning:
            self.send_input(b"\x03")
            self.process.waitForFinished(2500)
            if self.process.state() != QProcess.NotRunning:
                self.process.terminate()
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
