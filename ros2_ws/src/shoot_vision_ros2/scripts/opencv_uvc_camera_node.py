#!/usr/bin/env python3
"""UVC camera defaults: rotate 180° and flip principal point; sharpness 3/contrast 32; Soft AE luma 110, exposure capped at 140."""

from pathlib import Path
import glob
import math
import os
import re
import subprocess
import threading
import time

import cv2
try:
    opencv_threads = int(os.environ.get("OPENCV_NUM_THREADS", "2") or "2")
except ValueError:
    opencv_threads = 2
cv2.setNumThreads(opencv_threads if opencv_threads > 0 else 2)
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import UInt8

DEFAULT_CALIBRATION = {
    "image_width": 640,
    "image_height": 480,
    "distortion_model": "plumb_bob",
    "k": [671.38664, 0.0, 332.71825, 0.0, 668.23485, 274.53603, 0.0, 0.0, 1.0],
    "d": [-0.496545, 0.234349, -0.012381, -0.004793, 0.0],
    "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    "p": [586.48724, 0.0, 332.97878, 0.0, 0.0, 622.78094, 275.6531, 0.0, 0.0, 0.0, 1.0, 0.0],
}


def decode_fourcc(value):
    code = int(value)
    return "".join(chr((code >> (8 * shift)) & 0xFF) for shift in range(4))


def load_calibration(camera_info_file, width, height, logger):
    candidates = []
    if camera_info_file:
        candidates.append(Path(camera_info_file))
    try:
        share_yaml = Path(get_package_share_directory("shoot_vision_ros2")) / "config" / "camera_calibration.yaml"
        if not candidates or share_yaml != candidates[0]:
            candidates.append(share_yaml)
    except Exception:
        pass

    for path in candidates:
        if not path.is_file():
            continue
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
            k = [float(x) for x in data["camera_matrix"]["data"]]
            d = [float(x) for x in data["distortion_coefficients"]["data"]]
            r = [float(x) for x in data["rectification_matrix"]["data"]]
            p = [float(x) for x in data["projection_matrix"]["data"]]
            if len(k) != 9 or len(r) != 9 or len(p) != 12 or len(d) < 4:
                raise ValueError("invalid calibration matrix dimensions")
            model = str(data.get("distortion_model") or data.get("camera_model") or "plumb_bob")
            cal_w = int(data.get("image_width", width))
            cal_h = int(data.get("image_height", height))
            if (cal_w, cal_h) != (width, height):
                logger.warning(
                    "Calibration {} size {}x{} differs from stream {}x{}; publishing YAML intrinsics".format(
                        path, cal_w, cal_h, width, height
                    )
                )
            logger.info("Loaded camera calibration from {}".format(path))
            return {
                "distortion_model": model,
                "k": k,
                "d": d,
                "r": r,
                "p": p,
            }
        except Exception as error:
            logger.warning("Failed to load camera calibration {}: {}; trying fallback".format(path, error))

    logger.warning("Camera calibration YAML missing or invalid; using default intrinsics")
    return dict(DEFAULT_CALIBRATION)


class OpenCVUVCCameraNode(Node):
    def __init__(self):
        super().__init__("opencv_uvc_camera")
        self.declare_parameter("video_device", "/dev/video0")
        self.declare_parameter("pixel_format", "MJPG")
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 60)
        self.declare_parameter("buffer_size", 2)
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("camera_info_file", "")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        rotate_180_env = os.environ.get("CAMERA_ROTATE_180", "1").strip().lower()
        self.declare_parameter("rotate_180", rotate_180_env in ("1", "true", "yes", "on"))
        soft_ae_env = os.environ.get("CAMERA_SOFT_AE", "1").strip().lower()
        self.declare_parameter("soft_ae_enabled", soft_ae_env in ("1", "true", "yes", "on"))
        self.declare_parameter("soft_ae_interval_sec", 0.5)
        self.declare_parameter("soft_ae_target_luma", 110.0)
        self.declare_parameter("soft_ae_min_exposure", 10)
        self.declare_parameter("soft_ae_max_exposure", 140)
        self.declare_parameter("soft_ae_min_gain", 0)
        soft_ae_max_gain_env = int(os.environ.get("CAMERA_SOFT_AE_MAX_GAIN", "75") or 75)
        self.declare_parameter("soft_ae_max_gain", soft_ae_max_gain_env)
        preferred_exposure_env = int(
            os.environ.get("CAMERA_SOFT_AE_PREFERRED_MAX_EXPOSURE", "70") or 70
        )
        self.declare_parameter("soft_ae_preferred_max_exposure", preferred_exposure_env)

        requested_video_device = str(self.get_parameter("video_device").value).strip()
        self.video_device = requested_video_device
        self.pixel_format = str(self.get_parameter("pixel_format").value).strip().upper()
        if len(self.pixel_format) != 4:
            raise ValueError("pixel_format must be a 4-character V4L2 FourCC (e.g. MJPG or YUYV)")
        self.width = int(self.get_parameter("width").value)
        self.height = int(self.get_parameter("height").value)
        self.fps = int(self.get_parameter("fps").value)
        self.buffer_size = int(self.get_parameter("buffer_size").value)
        if self.width <= 0 or self.height <= 0 or self.fps <= 0 or self.buffer_size <= 0:
            raise ValueError("width, height, fps, and buffer_size must be positive")
        self.frame_id = str(self.get_parameter("frame_id").value).strip() or "camera_optical_frame"
        self.rotate_180 = bool(self.get_parameter("rotate_180").value)
        self.soft_ae_enabled = bool(self.get_parameter("soft_ae_enabled").value)
        self.soft_ae_interval_sec = float(self.get_parameter("soft_ae_interval_sec").value)
        self.soft_ae_target_luma = float(self.get_parameter("soft_ae_target_luma").value)
        self.soft_ae_min_exposure = max(1, int(self.get_parameter("soft_ae_min_exposure").value))
        self.soft_ae_max_exposure = min(140, int(self.get_parameter("soft_ae_max_exposure").value))
        self.soft_ae_min_gain = max(0, int(self.get_parameter("soft_ae_min_gain").value))
        self.soft_ae_max_gain = min(100, max(0, int(self.get_parameter("soft_ae_max_gain").value)))
        self.soft_ae_preferred_max_exposure = min(
            self.soft_ae_max_exposure,
            max(self.soft_ae_min_exposure, int(self.get_parameter("soft_ae_preferred_max_exposure").value)),
        )
        if self.soft_ae_interval_sec <= 0 or self.soft_ae_min_exposure > self.soft_ae_max_exposure or self.soft_ae_min_gain > self.soft_ae_max_gain:
            raise ValueError("invalid bounded soft AE interval or limits")
        camera_info_file = str(self.get_parameter("camera_info_file").value).strip()
        image_topic = str(self.get_parameter("image_topic").value).strip() or "/camera/image_raw"
        camera_info_topic = str(self.get_parameter("camera_info_topic").value).strip() or "/camera/camera_info"

        requested_realpath = (
            requested_video_device
            if requested_video_device.isdigit()
            else os.path.realpath(requested_video_device)
        )
        camera_candidates = []
        if requested_video_device.isdigit() or os.path.exists(requested_realpath):
            camera_candidates.append(requested_realpath)

        by_id_paths = glob.glob("/dev/v4l/by-id/*video-index0")
        by_id_paths.sort(
            key=lambda path: (
                not any(key in os.path.basename(path).lower() for key in ("orbbec", "gemini", "astra")),
                path,
            )
        )
        camera_candidates.extend(by_id_paths)
        camera_candidates.extend(sorted(glob.glob("/dev/video[0-9]*")))

        attempted_devices = []
        resolved_candidates = []
        for candidate in camera_candidates:
            resolved = candidate if candidate.isdigit() else os.path.realpath(candidate)
            if resolved not in resolved_candidates and os.path.exists(resolved):
                resolved_candidates.append(resolved)

        self.cap = None
        self._initial_frame = None
        for device in resolved_candidates:
            attempted_devices.append(device)
            capture_target = int(device) if device.isdigit() else device
            cap = None
            try:
                cap = cv2.VideoCapture(capture_target, cv2.CAP_V4L2)
                if not cap.isOpened():
                    cap.release()
                    continue

                # Apply FOURCC before size/FPS so V4L2 does not revert frame rate or format.
                cap.set(cv2.CAP_PROP_FOURCC, float(cv2.VideoWriter_fourcc(*self.pixel_format)))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
                cap.set(cv2.CAP_PROP_FPS, float(self.fps))
                cap.set(cv2.CAP_PROP_BUFFERSIZE, float(self.buffer_size))
                ok, first_frame = cap.read()
                if not ok or first_frame is None or first_frame.size == 0:
                    cap.release()
                    continue
            except cv2.error as error:
                if cap is not None:
                    cap.release()
                attempted_devices[-1] = "{} ({})".format(device, error)
                continue

            self.video_device = device
            self.cap = cap
            self._initial_frame = first_frame
            break

        if self.cap is None:
            raise RuntimeError(
                "Failed to open and read a frame from V4L2 camera devices: {}".format(
                    ", ".join(attempted_devices) or requested_video_device
                )
            )
        if self.video_device != requested_realpath:
            self.get_logger().warning(
                "Configured camera {} unavailable or unreadable; using {}".format(
                    requested_video_device, self.video_device
                )
            )

        actual_fourcc = decode_fourcc(self.cap.get(cv2.CAP_PROP_FOURCC))
        actual_width = int(round(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))) or self.width
        actual_height = int(round(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))) or self.height
        actual_fps = float(self.cap.get(cv2.CAP_PROP_FPS))
        self.get_logger().info(
            "Opened {} via CAP_V4L2: requested={} {}x{}@{}Hz negotiated={} {}x{}@{:.1f}Hz".format(
                self.video_device,
                self.pixel_format,
                self.width,
                self.height,
                self.fps,
                actual_fourcc,
                actual_width,
                actual_height,
                actual_fps,
            )
        )
        self._apply_hardware_image_controls()

        self.calibration = load_calibration(
            camera_info_file, actual_width, actual_height, self.get_logger()
        )
        self.camera_info_template = CameraInfo()
        self.camera_info_template.header.frame_id = self.frame_id
        self.camera_info_template.height = actual_height
        self.camera_info_template.width = actual_width
        self.camera_info_template.distortion_model = self.calibration["distortion_model"]
        self.camera_info_template.d = list(self.calibration["d"])
        self.camera_info_template.k = list(self.calibration["k"])
        self.camera_info_template.r = list(self.calibration["r"])
        self.camera_info_template.p = list(self.calibration["p"])
        if self.rotate_180:
            self.camera_info_template.k[2] = actual_width - 1 - self.camera_info_template.k[2]
            self.camera_info_template.k[5] = actual_height - 1 - self.camera_info_template.k[5]
            self.camera_info_template.p[2] = actual_width - 1 - self.camera_info_template.p[2]
            self.camera_info_template.p[6] = actual_height - 1 - self.camera_info_template.p[6]
        self.bridge = CvBridge()
        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        debug_image_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.image_pub = self.create_publisher(Image, image_topic, image_qos)
        self.camera_info_pub = self.create_publisher(CameraInfo, camera_info_topic, 10)
        self.debug_image_pub = self.create_publisher(
            Image, "/camera/debug_preview", debug_image_qos
        )
        try:
            debug_fps = float(os.environ.get("CAMERA_DEBUG_PREVIEW_FPS", "10.0") or "10.0")
        except ValueError:
            debug_fps = 10.0
        if not math.isfinite(debug_fps) or debug_fps <= 0.0:
            debug_fps = 10.0
        self._debug_preview_period = 1.0 / debug_fps
        self._last_debug_preview_wall = 0.0

        self._stop_event = threading.Event()
        self.transit_sleep = False
        self._last_transit_retrieve = 0.0
        self._latest_frame = None
        self._last_soft_ae_warning = 0.0
        self._last_soft_ae_status = 0.0
        self.create_subscription(
            UInt8, "/shoot_sim/target_id", self._target_id_callback, 10
        )
        if self.soft_ae_enabled:
            self._soft_ae_exposure, self._soft_ae_gain = self._initialize_soft_ae()
            self._soft_ae_thread = threading.Thread(
                target=self._soft_ae_loop, name="opencv_uvc_soft_ae", daemon=True
            )
            self._soft_ae_thread.start()
        else:
            self._soft_ae_thread = None
        self._capture_thread = threading.Thread(
            target=self._capture_loop, name="opencv_uvc_capture", daemon=True
        )
        self._capture_thread.start()

    def _apply_hardware_image_controls(self):
        try:
            result = subprocess.run(
                ["v4l2-ctl", "-d", self.video_device, "--list-ctrls"],
                check=True, capture_output=True, text=True, timeout=0.3,
            )
        except (OSError, subprocess.SubprocessError) as error:
            self.get_logger().warning("Could not list V4L2 controls: {}".format(error))
            return

        settings = (
            ("sharpness", "CAMERA_SHARPNESS", 3, 0, 6),
            ("contrast", "CAMERA_CONTRAST", 32, 0, 64),
        )
        for control, env_name, default, minimum, maximum in settings:
            if re.search(r"^\s+{}\b".format(re.escape(control)), result.stdout, re.MULTILINE) is None:
                continue
            try:
                value = int(os.environ.get(env_name, str(default)) or default)
                value = max(minimum, min(maximum, value))
                subprocess.run(
                    ["v4l2-ctl", "-d", self.video_device, "--set-ctrl={}={}".format(control, value)],
                    check=True, capture_output=True, text=True, timeout=0.3,
                )
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                self.get_logger().warning(
                    "Could not set V4L2 {} from {}: {}".format(control, env_name, error)
                )

    def _initialize_soft_ae(self):
        defaults = (120, 10)
        self._soft_ae_auto_control = "exposure_auto"
        self._soft_ae_exposure_control = "exposure_absolute"
        try:
            controls = subprocess.run(
                ["v4l2-ctl", "-d", self.video_device, "--list-ctrls"],
                check=True, capture_output=True, text=True, timeout=0.3,
            ).stdout
            control_names = set(re.findall(r"^\s+([A-Za-z0-9_]+)\b", controls, re.MULTILINE))
            auto_control = next(
                (name for name in ("exposure_auto", "auto_exposure") if name in control_names),
                None,
            )
            exposure_control = next(
                (name for name in ("exposure_absolute", "exposure_time_absolute") if name in control_names),
                None,
            )
            if auto_control is None or exposure_control is None or "gain" not in control_names:
                raise ValueError("V4L2 exposure/gain controls are unavailable")
            self._soft_ae_auto_control = auto_control
            self._soft_ae_exposure_control = exposure_control
            subprocess.run(
                [
                    "v4l2-ctl", "-d", self.video_device,
                    "--set-ctrl={}=".format(self._soft_ae_auto_control) + "1",
                ],
                check=True, capture_output=True, text=True, timeout=0.3,
            )
            result = subprocess.run(
                [
                    "v4l2-ctl", "-d", self.video_device,
                    "--get-ctrl={},gain".format(self._soft_ae_exposure_control),
                ],
                check=True, capture_output=True, text=True, timeout=0.3,
            )
            exposure = re.search(
                r"{}:\s*(\d+)".format(re.escape(self._soft_ae_exposure_control)),
                result.stdout,
            )
            gain = re.search(r"(?:^|\n)gain:\s*(\d+)", result.stdout)
            if exposure is None or gain is None:
                raise ValueError("v4l2-ctl did not return exposure_absolute and gain")
            current = (int(exposure.group(1)), int(gain.group(1)))
            bounded = (
                min(self.soft_ae_max_exposure, max(self.soft_ae_min_exposure, current[0])),
                min(self.soft_ae_max_gain, max(self.soft_ae_min_gain, current[1])),
            )
            if bounded != current:
                self._set_soft_ae_controls(*bounded)
            self.get_logger().info("Soft AE initialized: exposure={}, gain={}".format(*bounded))
            return bounded
        except Exception as error:
            self.get_logger().warning(
                "Soft AE initialization failed ({}); using exposure=120, gain=10".format(error)
            )
            return defaults

    def _set_soft_ae_controls(self, exposure, gain):
        subprocess.run(
            [
                "v4l2-ctl", "-d", self.video_device,
                "--set-ctrl={}={},gain={}".format(
                    self._soft_ae_exposure_control, exposure, gain
                ),
            ],
            check=True, capture_output=True, text=True, timeout=0.3,
        )

    def _soft_ae_loop(self):
        while not self._stop_event.wait(self.soft_ae_interval_sec):
            frame = self._latest_frame
            if frame is None:
                continue
            try:
                height, width = frame.shape[:2]
                sample = frame[height // 4:3 * height // 4:4, width // 4:3 * width // 4:4]
                gray = cv2.cvtColor(sample, cv2.COLOR_BGR2GRAY)
                mean_luma = float(gray.mean())
                p98 = float(np.percentile(gray, 98))
                exposure, gain = self._soft_ae_exposure, self._soft_ae_gain
                new_exposure, new_gain = exposure, gain
                deviation = mean_luma - self.soft_ae_target_luma

                if p98 >= 248.0 or deviation > 17.0:
                    step = min(25, max(5, int(abs(deviation) * 0.5)))
                    if exposure > self.soft_ae_preferred_max_exposure:
                        new_exposure = max(self.soft_ae_preferred_max_exposure, exposure - step)
                    elif gain > self.soft_ae_min_gain:
                        new_gain = max(self.soft_ae_min_gain, gain - 4)
                    else:
                        new_exposure = max(self.soft_ae_min_exposure, exposure - step)
                elif deviation < -17.0:
                    step = min(20, max(5, int(abs(deviation) * 0.35)))
                    if exposure < self.soft_ae_preferred_max_exposure:
                        new_exposure = min(self.soft_ae_preferred_max_exposure, exposure + step)
                    elif gain < self.soft_ae_max_gain:
                        new_gain = min(self.soft_ae_max_gain, gain + 4)
                    elif exposure < self.soft_ae_max_exposure:
                        new_exposure = min(self.soft_ae_max_exposure, exposure + step)

                if (new_exposure, new_gain) != (exposure, gain):
                    self._set_soft_ae_controls(new_exposure, new_gain)
                    self._soft_ae_exposure, self._soft_ae_gain = new_exposure, new_gain
                    self.get_logger().info(
                        "Soft AE mean_luma={:.1f} p98={:.1f} exposure={} gain={}".format(
                            mean_luma, p98, new_exposure, new_gain
                        )
                    )
                elif time.monotonic() - self._last_soft_ae_status >= 2.0:
                    self._last_soft_ae_status = time.monotonic()
                    self.get_logger().info(
                        "Soft AE stable: mean_luma={:.1f} p98={:.1f} exposure={} gain={}".format(
                            mean_luma, p98, exposure, gain
                        )
                    )
            except Exception as error:
                now = time.monotonic()
                if now - self._last_soft_ae_warning >= 5.0:
                    self.get_logger().warning("Soft AE update failed: {}".format(error))
                    self._last_soft_ae_warning = now

    def _target_id_callback(self, message):
        self.transit_sleep = int(message.data) == 255
        if not self.transit_sleep:
            self._last_transit_retrieve = 0.0

    def _capture_loop(self):
        last_warn_wall = 0.0
        first_frame = self._initial_frame
        self._initial_frame = None
        while not self._stop_event.is_set() and rclpy.ok():
            if self.transit_sleep:
                first_frame = None
                if not self.cap.grab():
                    ok, frame = False, None
                else:
                    now_wall = time.monotonic()
                    if now_wall - self._last_transit_retrieve < 0.10:
                        continue
                    self._last_transit_retrieve = now_wall
                    ok, frame = self.cap.retrieve()
            else:
                self._last_transit_retrieve = 0.0
                if first_frame is None:
                    ok, frame = self.cap.read()
                else:
                    ok, frame = True, first_frame
                    first_frame = None
            if not ok or frame is None:
                now_wall = time.monotonic()
                if now_wall - last_warn_wall >= 2.0:
                    self.get_logger().warning("Camera read failed on {}; retrying".format(self.video_device))
                    last_warn_wall = now_wall
                time.sleep(0.005)
                continue

            stamp = self.get_clock().now().to_msg()
            if self._stop_event.is_set() or not rclpy.ok():
                break

            if self.rotate_180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)

            if self.soft_ae_enabled:
                self._latest_frame = frame

            img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = self.frame_id

            info_msg = self.camera_info_template
            info_msg.header.stamp = stamp

            try:
                self.image_pub.publish(img_msg)
                self.camera_info_pub.publish(info_msg)
                if (
                    self.debug_image_pub.get_subscription_count() > 0
                    and time.monotonic() - self._last_debug_preview_wall
                    >= self._debug_preview_period
                ):
                    debug_frame = cv2.resize(
                        frame,
                        (max(1, frame.shape[1] // 2), max(1, frame.shape[0] // 2)),
                        interpolation=cv2.INTER_NEAREST,
                    )
                    debug_msg = self.bridge.cv2_to_imgmsg(debug_frame, encoding="bgr8")
                    debug_msg.header.stamp = stamp
                    debug_msg.header.frame_id = self.frame_id
                    self.debug_image_pub.publish(debug_msg)
                    self._last_debug_preview_wall = time.monotonic()
            except Exception as error:
                if not self._stop_event.is_set() and rclpy.ok():
                    self.get_logger().warning("Publish interrupted: {}".format(error))
                break

    def close(self):
        self._stop_event.set()
        if self._soft_ae_thread is not None and self._soft_ae_thread.is_alive():
            self._soft_ae_thread.join(timeout=1.0)
        if self._capture_thread.is_alive():
            self._capture_thread.join(timeout=2.0)
        if self.cap is not None and self.cap.isOpened():
            self.cap.release()


def main(args=None):
    rclpy.init(args=args)
    node = OpenCVUVCCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
