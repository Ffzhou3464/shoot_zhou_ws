#!/usr/bin/env python3
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import Buffer, TransformListener


class WebTelemetryBridge(Node):
    def __init__(self):
        super().__init__("web_telemetry_bridge")
        self.lock = threading.Lock()
        self.bridge = CvBridge()
        self.map_data = None
        self.map_version = 0
        self.scan_points = []
        self.path_points = []
        self.pose = None
        self.jpeg = None
        self.jpeg_source = ""
        self.jpeg_stamp = 0.0
        self.detection_jpeg = None
        self.detection_stamp = 0.0
        self.camera_jpeg = None
        self.camera_stamp = 0.0
        self.last_jpeg_encode_wall = 0.0
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, "/plan", self.on_path, 10)
        detection_image_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(Image, "/target/detection_image", self.on_detection_image, detection_image_qos)
        self.create_subscription(Image, "/camera/image_raw", self.on_camera_image, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.2, self.update_pose)

    def on_map(self, msg):
        info = msg.info
        with self.lock:
            self.map_data = {
                "width": info.width,
                "height": info.height,
                "resolution": info.resolution,
                "origin": {"x": info.origin.position.x, "y": info.origin.position.y},
                "data": list(msg.data),
            }
            self.map_version += 1

    def on_scan(self, msg):
        points = []
        step = max(1, len(msg.ranges) // 720)
        for index in range(0, len(msg.ranges), step):
            distance = msg.ranges[index]
            if not math.isfinite(distance) or distance < msg.range_min or distance > msg.range_max:
                continue
            angle = msg.angle_min + index * msg.angle_increment
            points.append([distance * math.cos(angle), distance * math.sin(angle)])
        with self.lock:
            self.scan_points = points

    def on_path(self, msg):
        with self.lock:
            self.path_points = [[pose.pose.position.x, pose.pose.position.y] for pose in msg.poses]

    def _on_image(self, msg, detection):
        stamp = time.monotonic()
        with self.lock:
            detection_is_fresh = (
                self.detection_jpeg is not None and stamp - self.detection_stamp <= 2.0
            )
            if not detection and detection_is_fresh:
                return
            if stamp - self.last_jpeg_encode_wall < 0.066:
                return
            self.last_jpeg_encode_wall = stamp
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        ok, encoded = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
        if not ok:
            return
        jpeg = encoded.tobytes()
        with self.lock:
            if detection:
                self.detection_jpeg = jpeg
                self.detection_stamp = stamp
            else:
                self.camera_jpeg = jpeg
                self.camera_stamp = stamp
            self._select_image_locked(stamp)

    def on_detection_image(self, msg):
        self._on_image(msg, True)

    def on_camera_image(self, msg):
        self._on_image(msg, False)

    def _select_image_locked(self, now):
        if self.detection_jpeg is not None and now - self.detection_stamp <= 2.0:
            self.jpeg = self.detection_jpeg
            self.jpeg_stamp = self.detection_stamp
            self.jpeg_source = "/target/detection_image"
        else:
            self.jpeg = self.camera_jpeg
            self.jpeg_stamp = self.camera_stamp
            self.jpeg_source = "/camera/image_raw" if self.camera_jpeg else ""

    def update_pose(self):
        for frame in ("map", "odom"):
            try:
                transform = self.tf_buffer.lookup_transform(frame, "base_footprint", rclpy.time.Time())
                t = transform.transform.translation
                q = transform.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                with self.lock:
                    self.pose = {"frame": frame, "x": t.x, "y": t.y, "yaw": yaw}
                return
            except Exception:
                continue

    def snapshot(self, known_map_version=None):
        with self.lock:
            self._select_image_locked(time.monotonic())
            map_data = None if known_map_version == self.map_version else self.map_data
            return {
                "map_version": self.map_version,
                "map": map_data,
                "pose": self.pose,
                "scan": self.scan_points,
                "path": self.path_points,
                "camera_source": self.jpeg_source,
                "image_source": (
                    "detection" if self.jpeg_source == "/target/detection_image"
                    else "raw" if self.jpeg_source == "/camera/image_raw"
                    else None
                ),
                "camera_age_s": None if not self.jpeg_stamp else round(time.monotonic() - self.jpeg_stamp, 2),
            }

    def image_snapshot(self):
        with self.lock:
            self._select_image_locked(time.monotonic())
            return self.jpeg


bridge_node = None


class TelemetryHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        parsed = urlsplit(self.path)
        if parsed.path in ("/api/telemetry", "/api/map"):
            values = parse_qs(parsed.query).get("map_version", [])
            try:
                known_map_version = int(values[0]) if values else None
            except ValueError:
                known_map_version = None
            snapshot = bridge_node.snapshot(known_map_version)
            if parsed.path == "/api/map":
                snapshot = {
                    "map_version": snapshot["map_version"],
                    "map": snapshot["map"],
                }
            body = json.dumps(snapshot, separators=(",", ":")).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if self.path == "/stream/camera.mjpg":
            self.send_response(200)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            last_frame = None
            try:
                while True:
                    frame = bridge_node.image_snapshot()
                    if frame is not None and frame is not last_frame:
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n"
                        )
                        last_frame = frame
                    time.sleep(0.04)
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
        self.send_error(404)

    def log_message(self, fmt, *args):
        bridge_node.get_logger().info(fmt % args)


def main():
    global bridge_node
    rclpy.init()
    bridge_node = WebTelemetryBridge()
    executor = MultiThreadedExecutor()
    executor.add_node(bridge_node)
    ros_thread = threading.Thread(target=executor.spin, daemon=True)
    ros_thread.start()
    server = ThreadingHTTPServer(("0.0.0.0", 8766), TelemetryHandler)
    server.daemon_threads = True
    bridge_node.get_logger().info("Telemetry and camera bridge listening on 0.0.0.0:8766")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        executor.shutdown()
        bridge_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
