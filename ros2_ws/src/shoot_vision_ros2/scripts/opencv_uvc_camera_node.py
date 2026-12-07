#!/usr/bin/env python3
"""Lightweight OpenCV V4L2/UVC camera node publishing raw frames and CameraInfo."""

from pathlib import Path
import threading
import time

import cv2
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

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
        self.declare_parameter("buffer_size", 4)
        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("camera_info_file", "")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")

        self.video_device = str(self.get_parameter("video_device").value).strip()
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
        camera_info_file = str(self.get_parameter("camera_info_file").value).strip()
        image_topic = str(self.get_parameter("image_topic").value).strip() or "/camera/image_raw"
        camera_info_topic = str(self.get_parameter("camera_info_topic").value).strip() or "/camera/camera_info"

        capture_target = int(self.video_device) if self.video_device.isdigit() else self.video_device
        self.cap = cv2.VideoCapture(capture_target, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError("Failed to open V4L2 camera device: {}".format(self.video_device))

        # Apply FOURCC before size/FPS so V4L2 does not revert frame rate or format.
        self.cap.set(cv2.CAP_PROP_FOURCC, float(cv2.VideoWriter_fourcc(*self.pixel_format)))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(self.width))
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(self.height))
        self.cap.set(cv2.CAP_PROP_FPS, float(self.fps))
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, float(self.buffer_size))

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

        self.calibration = load_calibration(
            camera_info_file, actual_width, actual_height, self.get_logger()
        )
        self.bridge = CvBridge()
        self.image_pub = self.create_publisher(Image, image_topic, qos_profile_sensor_data)
        self.camera_info_pub = self.create_publisher(CameraInfo, camera_info_topic, 10)

        self._stop_event = threading.Event()
        self._capture_thread = threading.Thread(
            target=self._capture_loop, name="opencv_uvc_capture", daemon=True
        )
        self._capture_thread.start()

    def _capture_loop(self):
        last_warn_wall = 0.0
        while not self._stop_event.is_set() and rclpy.ok():
            ok, frame = self.cap.read()
            if not ok or frame is None:
                now_wall = time.monotonic()
                if now_wall - last_warn_wall >= 2.0:
                    self.get_logger().warning("Camera read failed on {}; retrying".format(self.video_device))
                    last_warn_wall = now_wall
                time.sleep(0.005)
                continue

            if self._stop_event.is_set() or not rclpy.ok():
                break

            stamp = self.get_clock().now().to_msg()
            img_msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = self.frame_id

            info_msg = CameraInfo()
            info_msg.header.stamp = stamp
            info_msg.header.frame_id = self.frame_id
            info_msg.height = int(frame.shape[0])
            info_msg.width = int(frame.shape[1])
            info_msg.distortion_model = self.calibration["distortion_model"]
            info_msg.d = self.calibration["d"]
            info_msg.k = self.calibration["k"]
            info_msg.r = self.calibration["r"]
            info_msg.p = self.calibration["p"]

            try:
                self.image_pub.publish(img_msg)
                self.camera_info_pub.publish(info_msg)
            except Exception as error:
                if not self._stop_event.is_set() and rclpy.ok():
                    self.get_logger().warning("Publish interrupted: {}".format(error))
                break

    def close(self):
        self._stop_event.set()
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
