import os
import json
import subprocess
import sys
import tempfile
import threading
import time
import unittest
import unittest.mock
from pathlib import Path
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

try:
    from PyQt6.QtCore import QByteArray, QBuffer, QIODevice, QPoint, QProcess, QProcessEnvironment
    from PyQt6.QtGui import QFont, QFontDatabase, QImage
    from PyQt6.QtWidgets import QApplication, QPushButton
except ImportError:
    from PyQt5.QtCore import QByteArray, QBuffer, QIODevice, QPoint, QProcess, QProcessEnvironment
    from PyQt5.QtGui import QFont, QFontDatabase, QImage
    from PyQt5.QtWidgets import QApplication, QPushButton

import real_car_desktop_ui as ui
import remote_car_control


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
        self.environment = None
        self.program = ""
        self.arguments = []
        self.start_count = 0
        self.writes = []

    def setWorkingDirectory(self, _value): pass
    def setProcessEnvironment(self, value): self.environment = value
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


class FakeMouseEvent:
    def accept(self): pass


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

    def test_main_font_family_is_defined_and_applied(self):
        """pythonw hides tracebacks, so main()'s font setup must be exercised."""
        self.assertTrue(ui.UI_FONT_FAMILY)
        self.assertIn(ui.UI_FONT_FAMILY, ui.UI_FONT_STACK)
        ui.apply_app_font(self.app)
        self.assertEqual(self.app.font().family(), ui.UI_FONT_FAMILY)
        self.assertEqual(self.app.font().pointSize(), 9)

    def test_shoot_vision_panel_keeps_only_orbbec_controls(self):
        window, _created = self.make_window("shoot")
        window.show()
        self.app.processEvents()
        self.assertTrue(window.tag_size_spin.isVisible())
        for name in ("video_device_combo", "apply_v4l2_checkbox", "exposure_mode_combo",
                     "exposure_absolute_spin", "scan_video_button", "apply_exposure_button",
                     "shoot_log_excerpt"):
            self.assertFalse(hasattr(window, name), name)
        window.tag_size_spin.setValue(0.09)
        window.target_rate_spin.setValue(30.0)
        window.crosshair_offset_x_spin.setValue(40)
        window.crosshair_offset_y_spin.setValue(-15)
        settings = window._vision_settings_from_controls()
        self.assertAlmostEqual(settings["tag_size"], 0.09)
        self.assertAlmostEqual(settings["target_rate"], 30.0)
        self.assertEqual(settings["crosshair_offset_x"], 40)
        self.assertEqual(settings["video_device"], window.vision_settings["video_device"])
        self.assertEqual(settings["exposure_mode"], window.vision_settings["exposure_mode"])
        camera = window.camera_widgets["shoot"]
        self.assertEqual((camera.offset_x, camera.offset_y), (40, -15))
        window.show_crosshair_checkbox.setChecked(False)
        self.assertFalse(camera.show_crosshair)
        window.show_crosshair_checkbox.setChecked(True)
        self.assertTrue(camera.show_crosshair)
        window.closeEvent(CloseEvent())

    def test_log_drawer_height_and_manual_detached_window(self):
        window, _created = self.make_window("race")
        window.show()
        self.app.processEvents()
        self.assertIsNone(window.log_window)
        window._toggle_log_drawer(True)
        self.app.processEvents()
        self.assertTrue(150 <= window.log_drawer.height() <= 170, window.log_drawer.height())
        window._open_log_window()
        self.app.processEvents()
        self.assertIsNotNone(window.log_window)
        self.assertTrue(window.log_window.isVisible())
        self.assertEqual(window.log_window.tabs.count(), len(window.LOG_TABS))
        window._append_log_text("视觉/相机", "detached-mirror-line")
        self.assertIn("detached-mirror-line", window.log_window.edits["视觉/相机"].toPlainText())
        window.log_window.close()
        window.closeEvent(CloseEvent())

    def test_remote_log_reset_clears_only_matching_tab(self):
        """A RESET frame must not touch the drawer toggle or unrelated tabs."""
        window, _created = self.make_window("race")
        window._append_log_text("主控", "before-reset")
        window._append_log_text("视觉/相机", "vision-kept")
        window._toggle_log_drawer(True)
        window._on_remote_log("control.log", "\x00RESET\x00")
        self.assertEqual(window.log_widgets["主控"][0].toPlainText(), "")
        self.assertEqual(window.log_widgets["视觉/相机"][0].toPlainText(), "vision-kept")
        self.assertEqual(window.log_toggle_button.text(), "折叠日志")
        window.closeEvent(CloseEvent())

    def test_error_summary_elides_then_expands(self):
        window, _created = self.make_window("race")
        window.resize(900, 620)
        window.show()
        self.app.processEvents()
        window.recent_error_label.setText("最近异常：" + "long diagnostic segment; " * 30)
        self.app.processEvents()
        self.assertFalse(window.recent_error_label.wordWrap())
        self.assertFalse(window.recent_error_label.isExpanded())
        self.assertLessEqual(window.recent_error_label.height(), 30)
        window.recent_error_label.mousePressEvent(FakeMouseEvent())
        self.app.processEvents()
        self.assertTrue(window.recent_error_label.isExpanded())
        self.assertTrue(window.recent_error_label.wordWrap())
        self.assertGreater(window.recent_error_label.height(), 24)
        window.recent_error_label.mousePressEvent(FakeMouseEvent())
        self.assertFalse(window.recent_error_label.isExpanded())
        window.closeEvent(CloseEvent())

    def test_camera_title_and_imu_stats_keep_fixed_bands(self):
        window, _created = self.make_window("shoot")
        window.resize(900, 620)
        window.show()
        self.app.processEvents()
        title = window.camera_titles["shoot"]
        camera = window.camera_widgets["shoot"]
        self.assertLessEqual(title.height(), 22)
        self.assertGreaterEqual(camera.height(), 110)
        self.assertLessEqual(title.geometry().bottom(), camera.geometry().top())
        window.closeEvent(CloseEvent())

        window, _created = self.make_window("imu")
        window.resize(900, 620)
        window.show()
        self.app.processEvents()
        waveform = window.imu_panel.waveform
        self.assertGreaterEqual(waveform.height(), 110)
        for label in window.imu_panel.stats_values.values():
            self.assertGreaterEqual(label.geometry().top(), waveform.geometry().bottom())
            self.assertEqual(label.height(), 22)
        window.closeEvent(CloseEvent())

    def test_scale_screenshots(self):
        for scale in ("1.0", "1.25", "1.5"):
            env = dict(os.environ)
            env["QT_QPA_PLATFORM"] = "offscreen"
            env["QT_SCALE_FACTOR"] = scale
            result = subprocess.run(
                [sys.executable, str(Path(__file__).resolve()), "--scale-smoke", scale],
                cwd=str(Path(__file__).resolve().parents[1]), env=env,
                capture_output=True, text=True, timeout=180,
            )
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertIn("SCREENSHOTS=", result.stdout)


    def test_subprocess_kwargs_normalized_for_python36(self):
        normalized = remote_car_control._normalize_subprocess_kwargs(
            {"capture_output": True, "text": True, "timeout": 3, "check": False}
        )
        self.assertNotIn("capture_output", normalized)
        self.assertNotIn("text", normalized)
        self.assertEqual(normalized["stdout"], remote_car_control.subprocess.PIPE)
        self.assertEqual(normalized["stderr"], remote_car_control.subprocess.PIPE)
        self.assertTrue(normalized["universal_newlines"])

    def test_local_process_inherits_system_environment(self):
        window, created = self.make_window("race")
        environment = QProcessEnvironment()
        for key, value in (
            ("PATH", "/opt/test/bin"), ("HOME", "/home/abot"),
            ("CAMERA_BACKEND", "orbbec"), ("CAMERA_FPS", "60"),
            ("SHOOT_CONTROL_ARGS", "--pulse-ms 90"),
        ):
            environment.insert(key, value)

        with unittest.mock.patch.object(
            ui.QProcessEnvironment, "systemEnvironment", return_value=environment
        ) as system_environment:
            window._launch_process("/bin/true", [], "start", "race", remote=False)

        system_environment.assert_called_once_with()
        process = created["process"][0]
        self.assertIs(process.environment, environment)
        for key in ("PATH", "HOME", "CAMERA_BACKEND", "CAMERA_FPS", "SHOOT_CONTROL_ARGS"):
            self.assertEqual(process.environment.value(key), environment.value(key))
        window._stop_named_container = Mock()
        window.closeEvent(CloseEvent())

    def test_no_pyqt6_only_sizepolicy_enums(self):
        source = (Path(__file__).resolve().parents[1] / "real_car_desktop_ui.py").read_text(encoding="utf-8")
        self.assertNotIn("QSizePolicy.Policy.", source)

    def test_teleop_cmd_vel_posts_stop_after_motion(self):
        window, _created = self.make_window("slam")
        sent = []
        gate = threading.Event()

        class _DummyResp:
            def __enter__(self): return self
            def __exit__(self, *args): return False

        def fake_urlopen(req, timeout=0.35):
            payload = json.loads(req.data.decode("utf-8"))
            sent.append(payload)
            if len(sent) == 1:
                gate.wait(1.0)
            return _DummyResp()

        with unittest.mock.patch.object(ui.urllib.request, "urlopen", side_effect=fake_urlopen):
            window._post_cmd_vel(0.25, 0.0, 0.0)
            time.sleep(0.03)
            window._post_cmd_vel(0.25, 0.0, 0.0)
            window._post_cmd_vel(0.0, 0.0, 0.0)
            gate.set()
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline and (window._teleop_post_active or len(sent) < 2):
                time.sleep(0.01)
        self.assertEqual(sent[-1], {"vx": 0.0, "vy": 0.0, "wz": 0.0})


def run_scale_smoke(scale):
    app = QApplication.instance() or QApplication([])
    prepare_offscreen_fonts(app)
    base_output = Path(tempfile.gettempdir()) / "shoot_zhou_unified_workbench_screenshots" / scale.replace(".", "_")
    paths = []
    for width, height in ((1180, 760), (900, 620)):
        output = base_output / f"{width}x{height}"
        output.mkdir(parents=True, exist_ok=True)
        for mode in ui.MainWindow.TAB_ORDER:
            test = UnifiedWorkbenchOfflineTests()
            window, _created = test.make_window(mode)
            window.status_label.setText("无法确认：" + "远端状态暂不可用；" * 16)
            window.recent_error_label.setText("最近异常：" + "simulated long diagnostic line; " * 14)
            window.race_reason_label.setText("起跑不可用原因：" + "SSH 断连、Docker 服务不可用、容器外部占用；" * 8)
            window.resize(width, height)
            window.show()
            app.processEvents()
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
            window._toggle_log_drawer(True)
            app.processEvents()

            def fail(message):
                raise AssertionError(f"[scale {scale} {width}x{height} {mode}] {message}")

            if (window.width(), window.height()) != (width, height):
                fail(f"window clamped to {window.width()}x{window.height()}")
            if not 150 <= window.log_drawer.height() <= 170:
                fail(f"log drawer height {window.log_drawer.height()}")
            if not window.stop_button.isVisible():
                fail("global stop button hidden")
            if window.stop_button.height() < 30:
                fail("global stop button compressed")
            if window.stop_button.width() + 1 < window.stop_button.minimumSizeHint().width():
                fail("global stop button narrower than its text")
            page = window.page_widgets[mode]
            for button in page.findChildren(QPushButton):
                if not button.isVisible():
                    continue
                if button.height() < 30:
                    fail(f"button {button.text()!r} compressed to {button.height()}px")
                if button.width() + 1 < button.minimumSizeHint().width():
                    fail(f"button {button.text()!r} narrower than {button.minimumSizeHint().width()}px")
            drawer_bottom = window.log_drawer.mapTo(window, QPoint(0, 0)).y() + window.log_drawer.height()
            if drawer_bottom > window.height():
                fail(f"log drawer overflows window: {drawer_bottom}")
            if window.tab_bar.currentIndex() != window.page_stack.currentIndex():
                fail("tab bar and page stack disagree")
            if window.recent_error_label.wordWrap():
                fail("error summary is not a single line")
            if mode == "imu":
                if window.imu_panel.waveform.height() < 110:
                    fail("IMU waveform compressed")
                for label in window.imu_panel.stats_values.values():
                    if label.geometry().top() < window.imu_panel.waveform.geometry().bottom():
                        fail("IMU stats overlap the waveform")
            if mode in ("race", "slam"):
                if window.map_canvases[mode].height() < 110:
                    fail("map canvas compressed")
            if mode in ("race", "slam", "shoot"):
                title = window.camera_titles[mode]
                camera = window.camera_widgets[mode]
                if title.height() > 22:
                    fail(f"camera title height {title.height()}")
                if camera.height() < 110:
                    fail("camera image compressed")
                if title.geometry().bottom() > camera.geometry().top():
                    fail("camera title overlaps camera image")
            if mode == "shoot":
                if not window.tag_size_spin.isVisible() or window.tag_size_spin.visibleRegion().isEmpty():
                    fail("TAG_SIZE control is not visible")
                if window.tag_size_spin.height() < 24:
                    fail("TAG_SIZE control compressed")
                for name in ("video_device_combo", "apply_v4l2_checkbox", "exposure_mode_combo",
                             "exposure_absolute_spin", "shoot_log_excerpt"):
                    if hasattr(window, name):
                        fail(f"legacy V4L2/diagnostic widget {name} still present")
                if window.log_window is not None:
                    fail("detached log window opened without user action")
            if mode == "shoot" and width == 1180:
                window._open_log_window()
                app.processEvents()
                if not window.log_window.isVisible():
                    fail("detached log window did not open")
                if window.log_window.tabs.count() != len(window.LOG_TABS):
                    fail("detached log window lost tabs")
                window._append_log_text("视觉/相机", "detached-scale-smoke")
                if "detached-scale-smoke" not in window.log_window.edits["视觉/相机"].toPlainText():
                    fail("detached log window did not mirror appended text")
                window.log_window.close()
            if mode == "race":
                window.recent_error_label.mousePressEvent(FakeMouseEvent())
                app.processEvents()
                if not window.recent_error_label.isExpanded():
                    fail("error summary did not expand on click")
                window.recent_error_label.mousePressEvent(FakeMouseEvent())
                app.processEvents()

            for index, tab in enumerate(ui.MainWindow.TAB_ORDER):
                window.tab_bar.setCurrentIndex(index)
                app.processEvents()
                path = output / f"{tab}.png"
                if not window.grab().save(str(path)):
                    fail(f"failed saving screenshot: {path}")
                paths.append(str(path))
            window.closeEvent(CloseEvent())
    print("SCREENSHOTS=" + ";".join(paths))


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "--scale-smoke":
        run_scale_smoke(sys.argv[2])
    else:
        unittest.main()
