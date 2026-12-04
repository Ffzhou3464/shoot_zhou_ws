#!/usr/bin/env python3
import csv
import json
import math
import os
import threading
import time
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import cv2
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan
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
        self.create_subscription(NavPath, "/plan", self.on_path, 10)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 20)
        self.create_subscription(Odometry, "/wheel_odom", self.on_wheel_odom, 50)
        self.create_subscription(Imu, "/imu/data", self.on_imu, qos_profile_sensor_data)
        detection_image_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(Image, "/target/detection_image", self.on_detection_image, detection_image_qos)
        self.create_subscription(Image, "/camera/image_raw", self.on_camera_image, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.teleop_active = False
        self.last_teleop_wall = 0.0
        self.latest_cmd = (0.0, 0.0, 0.0)
        self.latest_imu_wz = 0.0
        self.pid_recording = False
        self.pid_record_start = 0.0
        self.pid_csv_file = None
        self.pid_csv_writer = None
        self.pid_csv_path = ""
        self.pid_rows = 0
        self.create_timer(0.2, self.update_pose)
        self.create_timer(0.1, self.teleop_watchdog)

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

    def on_cmd_vel(self, msg):
        with self.lock:
            self.latest_cmd = (
                float(msg.linear.x),
                float(msg.linear.y),
                float(msg.angular.z),
            )

    def on_imu(self, msg):
        with self.lock:
            self.latest_imu_wz = float(msg.angular_velocity.z)

    def on_wheel_odom(self, msg):
        with self.lock:
            if not self.pid_recording or self.pid_csv_writer is None:
                return
            t = time.monotonic() - self.pid_record_start
            cmd_vx, cmd_vy, cmd_wz = self.latest_cmd
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.pid_csv_writer.writerow([
                f"{t:.4f}",
                f"{cmd_vx:.4f}", f"{cmd_vy:.4f}", f"{cmd_wz:.4f}",
                f"{msg.twist.twist.linear.x:.4f}",
                f"{msg.twist.twist.linear.y:.4f}",
                f"{msg.twist.twist.angular.z:.4f}",
                f"{msg.pose.pose.position.x:.4f}",
                f"{msg.pose.pose.position.y:.4f}",
                f"{yaw:.4f}",
                f"{self.latest_imu_wz:.4f}",
            ])
            self.pid_rows += 1
            if self.pid_rows % 50 == 0 and self.pid_csv_file is not None:
                self.pid_csv_file.flush()

    def start_pid_recording(self):
        with self.lock:
            if self.pid_csv_file is not None:
                try:
                    self.pid_csv_file.flush()
                    self.pid_csv_file.close()
                except Exception:
                    pass
                self.pid_csv_file = None
                self.pid_csv_writer = None
            out_dir = Path("/ws/real_logs") if Path("/ws/real_logs").is_dir() else Path("/tmp")
            stamp = time.strftime("%Y%m%d_%H%M%S")
            out_path = out_dir / f"pid_test_{stamp}.csv"
            f = open(out_path, "w", newline="", encoding="utf-8")
            writer = csv.writer(f)
            writer.writerow([
                "t", "cmd_vx", "cmd_vy", "cmd_wz",
                "odom_vx", "odom_vy", "odom_wz",
                "odom_x", "odom_y", "odom_yaw", "imu_wz",
            ])
            f.flush()
            self.pid_csv_file = f
            self.pid_csv_writer = writer
            self.pid_csv_path = str(out_path)
            self.pid_record_start = time.monotonic()
            self.pid_rows = 0
            self.pid_recording = True
            return {"ok": True, "recording": True, "file": out_path.name, "rows": 0}

    def stop_pid_recording(self):
        with self.lock:
            self.pid_recording = False
            if self.pid_csv_file is not None:
                try:
                    self.pid_csv_file.flush()
                    self.pid_csv_file.close()
                except Exception:
                    pass
                self.pid_csv_file = None
                self.pid_csv_writer = None
            name = Path(self.pid_csv_path).name if self.pid_csv_path else ""
            return {"ok": True, "recording": False, "file": name, "rows": self.pid_rows}

    def latest_pid_csv_bytes(self):
        with self.lock:
            path = self.pid_csv_path
        if not path or not os.path.isfile(path):
            return "", b""
        return Path(path).name, Path(path).read_bytes()

    def publish_teleop(self, vx, vy, wz):
        vx = max(-0.5, min(0.5, float(vx)))
        vy = max(-0.5, min(0.5, float(vy)))
        wz = max(-1.5, min(1.5, float(wz)))
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)):
            vx = vy = wz = 0.0
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        with self.lock:
            self.last_teleop_wall = time.monotonic()
            self.teleop_active = abs(vx) > 1e-4 or abs(vy) > 1e-4 or abs(wz) > 1e-4
        self.cmd_vel_pub.publish(msg)

    def teleop_watchdog(self):
        should_stop = False
        with self.lock:
            if self.teleop_active and time.monotonic() - self.last_teleop_wall > 0.4:
                self.teleop_active = False
                should_stop = True
        if should_stop:
            self.cmd_vel_pub.publish(Twist())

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
        if parsed.path == "/api/pid_csv":
            filename, content = bridge_node.latest_pid_csv_bytes()
            if not filename:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(content)))
            self.end_headers()
            self.wfile.write(content)
            return
        self.send_error(404)

    def do_POST(self):
        parsed = urlsplit(self.path)
        if parsed.path not in ("/api/cmd_vel", "/api/record_pid"):
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(max(0, min(length, 4096)))
            payload = json.loads(raw.decode("utf-8")) if raw else {}
            if parsed.path == "/api/cmd_vel":
                bridge_node.publish_teleop(
                    payload.get("vx", 0.0),
                    payload.get("vy", 0.0),
                    payload.get("wz", 0.0),
                )
                result = {"ok": True}
            else:
                action = str(payload.get("action", "")).strip().lower()
                if action == "start":
                    result = bridge_node.start_pid_recording()
                elif action == "stop":
                    result = bridge_node.stop_pid_recording()
                else:
                    self.send_error(400)
                    return
            body = json.dumps(result).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        except Exception:
            self.send_error(400)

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
