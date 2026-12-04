import os
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    from PyQt6.QtCore import QByteArray, QBuffer, QIODevice, QProcess, QProcessEnvironment
    from PyQt6.QtGui import QFont, QFontDatabase, QImage
    from PyQt6.QtWidgets import QApplication
except ImportError:
    from PyQt5.QtCore import QByteArray, QBuffer, QIODevice, QProcess, QProcessEnvironment
    from PyQt5.QtGui import QFont, QFontDatabase, QImage
    from PyQt5.QtWidgets import QApplication

import real_car_desktop_ui as ui


def prepare_offscreen_fonts(app):
    """The Windows offscreen Qt plugin does not expose system fonts by default."""
    for font_path in (r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\segoeui.ttf"):
        if Path(font_path).exists():
            QFontDatabase.addApplicationFont(font_path)
    app.setFont(QFont("Microsoft YaHei UI", 9))


class Signal:
    def __init__(self):
        self.callbacks = []

    def connect(self, callback):
        self.callbacks.append(callback)

    def emit(self, *args):
        for callback in list(self.callbacks):
            callback(*args)


class FakeWorker:
    def __init__(self, *_args):
        self.frame_received = Signal()
        self.log_received = Signal()
        self.connection_state = Signal()
        self.completed = Signal()
        self.received = Signal()
        self.frame = Signal()
        self.state = Signal()
        self.running = False
        self.starts = 0
        self.stops = 0
        self.reset_calls = 0
        self.active_values = []

    def start(self):
        self.running = True
        self.starts += 1

    def stop(self):
        self.running = False
        self.stops += 1

    def isRunning(self):
        return self.running

    def isFinished(self):
        return not self.running

    def wait(self, _timeout=0):
        self.running = False
        return True

    def reset_log_offsets(self):
        self.reset_calls += 1

    def set_active(self, active):
        self.active_values.append(bool(active))


class FakeProcess:
    def __init__(self, *_args):
        self.readyReadStandardOutput = Signal()
        self.readyReadStandardError = Signal()
        self.finished = Signal()
        self.errorOccurred = Signal()
        self._state = ui._enum_value(QProcess, "ProcessState", "NotRunning")
        self._stdout = QByteArray()
        self._stderr = QByteArray()
        self.program = ""
        self.arguments = []
        self.start_count = 0
        self.writes = []

    def setWorkingDirectory(self, _value): pass
    def setProcessEnvironment(self, _value): pass
    def setProgram(self, value): self.program = value
    def setArguments(self, value): self.arguments = list(value)
    def processEnvironment(self): return QProcessEnvironment.systemEnvironment()

    def start(self):
        self._state = ui._enum_value(QProcess, "ProcessState", "Running")
        self.start_count += 1

    def state(self): return self._state
    def write(self, data):
        self.writes.append(bytes(data))
        return len(data)
    def waitForBytesWritten(self, _timeout): return True
    def waitForFinished(self, _timeout):
        self._state = ui._enum_value(QProcess, "ProcessState", "NotRunning")
        return True
    def terminate(self): self._state = ui._enum_value(QProcess, "ProcessState", "NotRunning")
    def kill(self): self._state = ui._enum_value(QProcess, "ProcessState", "NotRunning")
    def readAllStandardOutput(self):
        data, self._stdout = self._stdout, QByteArray()
        return data
    def readAllStandardError(self):
        data, self._stderr = self._stderr, QByteArray()
        return data


class CloseEvent:
    def __init__(self): self.accepted = 0
    def accept(self): self.accepted += 1


class UnifiedWorkbenchOfflineTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])
        prepare_offscreen_fonts(cls.app)

    def make_window(self, mode="race"):
        created = {key: [] for key in ("status", "tunnel", "preflight", "settings", "telemetry", "camera", "process")}
        def worker_factory(key):
            def make(*args):
                worker = FakeProcess(*args) if key == "process" else FakeWorker(*args)
                created[key].append(worker)
                return worker
            return make
        factories = {key: worker_factory(key) for key in created}
        remote = {"remote": "abot", "remote_dir": "~/shoot_zhou_ws_ros2", "ssh_port": 22, "bridge_port": 8766}
        window = ui.MainWindow(mode, remote, worker_factories=factories)
        window.remote_connection_state = "SSH 已连接"
        window._last_status_at = time.monotonic()
        window.remote_status = {
            "docker": "ready", "container": "false", "field_map": "1", "imu_calibration": "1",
            "dev_abot": "1", "dev_shoot": "1", "dev_rplidar": "1",
        }
        window.refresh_status_and_logs()
        return window, created

    def test_tabs_keep_one_status_worker_and_reuse_tunnel(self):
        for initial in ("race", "slam", "imu", "shoot"):
            window, created = self.make_window(initial)
            self.assertEqual(window.TAB_ORDER, ("race", "slam", "imu", "shoot"))
            self.assertEqual(window.current_tab, initial)
            self.assertEqual(window.page_stack.currentIndex(), window.TAB_ORDER.index(initial))
            self.assertEqual(len(created["status"]), 1)
            self.assertEqual(created["status"][0].starts, 1)
            initial_tunnels = len(created["tunnel"])
            for _ in range(3):
                for index in range(4):
                    window.tab_bar.setCurrentIndex(index)
                    self.app.processEvents()
            self.assertEqual(len(created["status"]), 1)
            self.assertEqual(len(created["tunnel"]), max(1, initial_tunnels))
            self.assertEqual(len(created["preflight"]), 0)
            self.assertEqual(len(created["process"]), 0)
            self.assertEqual(sum(worker.stops for worker in created["tunnel"]), 0)
            event = CloseEvent()
            window.closeEvent(event)
            self.assertEqual(event.accepted, 1)

    def test_slam_task_ownership_survives_tab_change_and_blocks_new_start(self):
        window, created = self.make_window("slam")
        self.assertTrue(window.start_action("slam"))
        self.assertEqual(window.pending_task_mode, "slam")
        self.assertEqual(len(created["preflight"]), 1)
        created["preflight"][0].completed.emit(True, "PREFLIGHT_OK")
        self.app.processEvents()
        self.assertEqual(window.running_task_mode, "slam")
        self.assertTrue(window.task_owned_by_window)
        self.assertEqual(created["process"][0].start_count, 1)
        sent = []
        window._post_cmd_vel = lambda vx, vy, wz: sent.append((vx, vy, wz))
        window.teleop_keys.add("w")
        window.tab_bar.setCurrentIndex(window.TAB_ORDER.index("imu"))
        self.app.processEvents()
        self.assertEqual(sent, [(0.0, 0.0, 0.0)])
        self.assertEqual(window.running_task_mode, "slam")
        self.assertEqual(window.current_tab, "imu")
        self.assertEqual(window.stop_button.text(), "保存地图并停止")
        window.start_action("imu-cal")
        self.assertEqual(len(created["preflight"]), 1)
        self.assertIn("已有任务占用", window.log_widgets["雷达/Nav2/SLAM"][0].toPlainText())
        event = CloseEvent()
        window.closeEvent(event)

    def test_read_only_reasons_and_camera_stall_are_distinct(self):
        window, _created = self.make_window("race")
        window.remote_status["field_map"] = "0"
        self.assertIn("field_map.yaml", window._race_block_reason())
        window.remote_status["field_map"] = "1"
        window.remote_connection_state = "等待 SSH"
        self.assertIn("SSH 断连", window._race_block_reason())
        window.remote_connection_state = "SSH 已连接"
        window.tunnel_state = "SSH 隧道断开，重连中"
        self.assertIn("隧道断开", window._race_block_reason())
        window.tunnel_state = "已就绪"
        window.remote_status["docker"] = "offline"
        self.assertIn("Docker", window._race_block_reason())
        window.remote_status["docker"] = "ready"
        window.remote_status["container"] = "true"
        self.assertIn("外部容器", window._race_block_reason())
        window.remote_status["container"] = "stopped"
        window.running_task_mode = "slam"
        self.assertIn("任务占用", window._race_block_reason())
        window.running_task_mode = None
        window.tab_bar.setCurrentIndex(window.TAB_ORDER.index("shoot"))
        window.last_camera_frame_at = time.monotonic() - 4
        window._refresh_shoot_diagnostics()
        self.assertIn("停帧", window.device_state_labels["camera"].text())
        self.assertIn("#f07178", window.device_state_labels["camera"].styleSheet())
        self.assertIn("已停止", window.status_labels["container"].text())
        event = CloseEvent()
        window.closeEvent(event)

    def test_imu_waits_for_save_receipt_after_sixty_seconds(self):
        window, _created = self.make_window("imu")
        process = FakeProcess()
        process.start()
        window.process = process
        window.running_task_mode = "imu"
        window.action_mode = "imu-cal"
        window.task_owned_by_window = True
        window.calibration_started_at = time.monotonic() - 61
        window.refresh_status_and_logs()
        self.assertEqual(window.imu_stage, "等待保存")
        self.assertIn("等待保存", window.imu_stage_label.text())
        self.assertIn("等待保存回执", window.countdown_label.text())
        window._handle_process_output_line("60-second Welford calibration complete")
        self.assertEqual(window.imu_stage, "等待保存")
        self.assertNotEqual(window.imu_calibration_status, "已校准")
        window._handle_process_output_line("IMU calibration saved to /ws/real_maps/imu_calibration.yaml")
        self.assertEqual(window.imu_stage, "已保存")
        self.assertEqual(window.imu_calibration_status, "已校准")
        self.assertIn("已保存", window.imu_stage_label.text())
        event = CloseEvent()
        window.closeEvent(event)

    def test_close_cleanup_is_idempotent_and_never_stops_external_container(self):
        window, created = self.make_window("race")
        window.remote_status["container"] = "true"
        stop_container = Mock()
        window._stop_named_container = stop_container
        first, second = CloseEvent(), CloseEvent()
        window.closeEvent(first)
        window.closeEvent(second)
        self.assertEqual(stop_container.call_count, 0)
        self.assertEqual(created["status"][0].stops, 1)
        self.assertEqual(first.accepted, 1)
        self.assertEqual(second.accepted, 1)

        owned, _ = self.make_window("slam")
        process = FakeProcess()
        process.start()
        owned.process = process
        owned.running_task_mode = "slam"
        owned.task_owned_by_window = True
        owned._stop_named_container = Mock()
        owned_event_1, owned_event_2 = CloseEvent(), CloseEvent()
        owned.closeEvent(owned_event_1)
        owned.closeEvent(owned_event_2)
        self.assertEqual(owned._stop_named_container.call_count, 1)

    def test_scale_screenshots(self):
        for scale in ("1.0", "1.25", "1.5"):
            env = dict(os.environ)
            env["QT_QPA_PLATFORM"] = "offscreen"
            env["QT_SCALE_FACTOR"] = scale
            result = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), "--scale-smoke", scale],
                cwd=str(Path(__file__).resolve().parents[1]), env=env,
                capture_output=True, text=True, timeout=90,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("SCREENSHOTS=", result.stdout)


def run_scale_smoke(scale):
    app = QApplication.instance() or QApplication([])
    prepare_offscreen_fonts(app)
    output = Path(tempfile.gettempdir()) / "shoot_zhou_unified_workbench_screenshots" / scale.replace(".", "_")
    output.mkdir(parents=True, exist_ok=True)
    paths = []
    for mode in ui.MainWindow.TAB_ORDER:
        test = UnifiedWorkbenchOfflineTests()
        window, _created = test.make_window(mode)
        window.status_label.setText("无法确认：" + "远端状态暂不可用；" * 16)
        window.status_label.setWordWrap(True)
        window.recent_error_label.setText("最近异常：" + "simulated long diagnostic line; " * 14)
        window.race_reason_label.setText("起跑不可用原因：" + "SSH 断连、Docker 服务不可用、容器外部占用；" * 8)
        window.race_reason_label.setWordWrap(True)
        window.resize(1180, 760)
        window._toggle_log_drawer(True)
        window.update_telemetry({"map_version": 1, "map": {
            "width": 4, "height": 3, "resolution": 0.05, "origin": {"x": -0.1, "y": -0.1},
            "data": [0, 0, 100, 100, 0, -1, 50, 100, 0, 0, 0, 100],
        }, "pose": {"x": 0.01, "y": 0.02, "yaw": 0.1}, "image_source": "raw"})
        image = QImage(32, 24, ui._enum_value(QImage, "Format", "Format_RGB32"))
        image.fill(0xff336699)
        buffer = QBuffer()
        buffer.open(QIODevice.OpenModeFlag.WriteOnly if hasattr(QIODevice, "OpenModeFlag") else QIODevice.WriteOnly)
        image.save(buffer, "JPEG")
        window.show_frame(bytes(buffer.data()))
        window.show()
        app.processEvents()
        if not window.stop_button.isVisible():
            raise AssertionError(f"global stop button hidden at scale {scale} for {mode}")
        stop_rect = window.stop_button.geometry()
        if stop_rect.bottom() > window.height():
            raise AssertionError(f"global stop button clipped at scale {scale} for {mode}: {stop_rect}")
        if window.shoot_log_excerpt.lineWrapMode() != ui._enum_value(ui.QPlainTextEdit, "LineWrapMode", "WidgetWidth"):
            raise AssertionError("shoot diagnostics do not wrap by widget width")
        if window.log_tabs.widget(0).lineWrapMode() != ui._enum_value(ui.QPlainTextEdit, "LineWrapMode", "WidgetWidth"):
            raise AssertionError("log drawer does not wrap by widget width")
        for index, tab in enumerate(ui.MainWindow.TAB_ORDER):
            window.tab_bar.setCurrentIndex(index)
            app.processEvents()
            path = output / f"{tab}.png"
            if not window.grab().save(str(path)):
                raise AssertionError(f"failed saving screenshot: {path}")
            paths.append(str(path))
        event = CloseEvent()
        window.closeEvent(event)
    print("SCREENSHOTS=" + ";".join(paths))


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "--scale-smoke":
        run_scale_smoke(sys.argv[2])
    else:
        unittest.main()
