#!/usr/bin/env python3
"""Two modes: --mode node runs the container ROS 2 node; --mode host-ui runs the host GTK 3 console."""

import argparse
import base64
import math
import os
import queue
import shlex
import signal
import socket
import subprocess
import threading
import time
from collections import deque
from pathlib import Path
from statistics import median


UI_PORT = 18765
ROTATING_TAG_LAYOUT = {
    1: (-0.150000, 0.000000),
    2: (-0.046353, -0.142658),
    3: (0.121353, -0.088168),
    4: (0.121353, 0.088168),
    5: (-0.046353, 0.142658),
}


def rotating_intersection_dx(fit, side=None):
    hub_x = fit["hub_x"] if "hub_x" in fit else fit["hub"][0]
    hub_y = fit["hub_y"] if "hub_y" in fit else fit["hub"][1]
    radius = 0.15 * fit["scale"]
    if side == 0:
        return hub_x, hub_y - math.copysign(radius, hub_y)
    if abs(hub_y) < radius:
        offset_x = math.sqrt(radius * radius - hub_y * hub_y)
        if side in (-1, 1):
            return hub_x + side * offset_x, 0.0
        intersections = (hub_x + offset_x, hub_x - offset_x)
        return min(intersections, key=abs), 0.0
    return hub_x, hub_y - math.copysign(radius, hub_y)


def choose_rotating_intersection_side(
    fit, target_id, omega, lead_sec=0.10, max_shift=0.25
):
    hub_x = fit["hub_x"] if "hub_x" in fit else fit["hub"][0]
    hub_y = fit["hub_y"] if "hub_y" in fit else fit["hub"][1]
    radius = 0.15 * fit.get("scale", 1.0)
    if abs(hub_y) >= radius:
        return 0

    offset_x = math.sqrt(radius * radius - hub_y * hub_y)
    x_left = hub_x - offset_x
    x_right = hub_x + offset_x
    left_ok = abs(x_left) <= max_shift
    right_ok = abs(x_right) <= max_shift
    if left_ok and not right_ok:
        return -1
    if right_ok and not left_ok:
        return 1
    if not left_ok and not right_ok:
        return -1 if abs(x_left) <= abs(x_right) else 1
    if abs(omega) <= 0.15:
        return -1 if abs(x_left) <= abs(x_right) else 1

    target_pose = fit.get("target_poses", {}).get(target_id)
    if target_pose is None:
        target_pose = fit.get("pose")
    if target_pose is None:
        target_x, target_y = fit["x"], fit["y"]
    else:
        target_x, target_y = target_pose[0], target_pose[1]
    cur_phi = math.atan2(target_y - hub_y, target_x - hub_x)
    lead = max(0.0, lead_sec)

    def arrival_time(side, x_side):
        target_phi = math.atan2(-hub_y, side * offset_x)
        delta_phi = (
            (target_phi - cur_phi) % (2.0 * math.pi)
            if omega > 0.0
            else (cur_phi - target_phi) % (2.0 * math.pi)
        )
        t_tag = delta_phi / abs(omega)
        t_car = abs(x_side) / 0.05 + 0.25
        t_ready = t_car + lead + 0.40
        if t_tag < t_ready:
            t_tag += 2.0 * math.pi / abs(omega)
        return t_tag

    left_time = arrival_time(-1, x_left)
    right_time = arrival_time(1, x_right)
    return -1 if left_time <= right_time else 1


def run_ros_node(port):
    import cv2
    import rclpy
    from cv_bridge import CvBridge
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rcl_interfaces.srv import SetParameters
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import String, UInt8
    from visualization_msgs.msg import MarkerArray

    class AimShootTuner(Node):
        def __init__(self, port):
            super().__init__("aim_shoot_tuner")
            self.port = int(port)
            self.bridge = CvBridge()
            self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.shoot_pub = self.create_publisher(String, "/shoot", 10)
            self.target_id_pub = self.create_publisher(UInt8, "/shoot_sim/target_id", 10)
            self.create_subscription(Odometry, "/odom", self._odom_cb, 10)
            self.create_subscription(MarkerArray, "/target/detections", self._detections_cb, 10)
            self.create_subscription(
                Image, "/camera/image_raw", self._camera_cb, qos_profile_sensor_data
            )
            self.create_subscription(Image, "/target/detection_image", self._preview_cb, 1)
            self.create_subscription(CameraInfo, "/camera/camera_info", self._camera_info_cb, 10)
            self.detector_params = self.create_client(
                SetParameters, "/shoot_target_detector/set_parameters"
            )
            self.commands = queue.Queue()
            self.client_lock = threading.Lock()
            self.ui_clients = []
            self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server.bind(("127.0.0.1", self.port))
            self.server.listen(2)
            self.server.setblocking(False)
            self.server_thread = threading.Thread(target=self._serve_ui, daemon=True)
            self.server_thread.start()

            self.markers = {}
            self.detections_wall = 0.0
            self.detections_stamp_ns = 0
            self.dirty = False
            self.prev_pred_x = None
            self.prev_pred_y = None
            self.last_pred_y = 0.0
            self.last_rotating_fit = None
            self.marker_velocities = {}
            self.marker_history = {}
            self.rotating_angle_history = deque(maxlen=40)
            self.rotating_angle_raw = None
            self.rotating_angle_unwrapped = None
            self.rotating_angle_stamp = 0.0
            self.rotating_status = None
            self.rotating_omega = 0.0
            self.rotating_fit_smooth = None
            self.locked_rotating_side = None
            self.odom_pose = None
            self.odom_wall = 0.0
            self.camera_wall_times = deque(maxlen=120)
            self.camera_wall = 0.0
            self.mean_luma = 0.0
            self.preview_b64 = ""
            self.preview_seq = 0
            self.sent_preview_seq = 0
            self.last_preview_sent_wall = 0.0
            self.last_state_sent_wall = 0.0
            self.fx, self.fy = 671.38664, 668.23485
            self.cx, self.cy = 332.71825, 274.53603
            self.distance = float(os.environ.get("FIXED_TARGET_DISTANCE", "1.35") or 1.35)
            self.kind, self.target_id = "ring", 0
            fallback_x = (os.environ.get("AIM_PIXEL_X", "") or "").strip()
            fallback_y = (os.environ.get("AIM_PIXEL_Y", "") or "").strip()
            self.aim_centers = {}
            for kind in ("ring", "rotating", "moving"):
                kind_name = kind.upper()
                raw_x = (os.environ.get("{}_AIM_PIXEL_X".format(kind_name), "") or "").strip()
                raw_y = (os.environ.get("{}_AIM_PIXEL_Y".format(kind_name), "") or "").strip()
                self.aim_centers[kind] = [
                    float(raw_x or fallback_x or 0.0),
                    float(raw_y or fallback_y or 0.0),
                ]
            self.aim_x, self.aim_y = self.aim_centers[self.kind]
            self.rotating_lead = 0.0
            self.moving_lead = 0.0
            self.rotating_y_low = -0.04
            self.rotating_y_high = 0.04
            self.lateral_tolerance = 0.010
            self.pulse_ms = int(os.environ.get("SHOOT_PULSE_MS", "180") or 180)
            self.projectile_speed = 15.0
            self.camera_to_muzzle_offset = 0.21
            self.auto_mode = ""
            self.auto_phase = ""
            self.auto_settled_since = None
            self.auto_ready_count = 0
            self.jog_direction = ""
            self.auto_start_pose = None
            self.auto_started = 0.0
            self.last_fire = 0.0
            self.odom_speed = math.inf
            self.odom_wz = math.inf
            self.last_shot_text = "--"
            self.status_text = "Waiting for ROS topics"
            self._load_control_args()
            self.shooter = None
            self._start_shooter()
            self.ui_timer = self.create_timer(1.0 / 60.0, self._tick)
            self.target_id_pub.publish(UInt8(data=self.target_id))

        def _load_control_args(self):
            tokens = shlex.split(os.environ.get("SHOOT_CONTROL_ARGS", ""))
            for token in tokens:
                if ":=" not in token:
                    continue
                name, value = token.split(":=", 1)
                try:
                    if name == "rotating_fire_lead":
                        self.rotating_lead = max(-150.0, min(500.0, float(value) * 1000.0))
                    elif name == "moving_fire_lead":
                        self.moving_lead = max(-150.0, min(500.0, float(value) * 1000.0))
                    elif name == "rotating_y_low":
                        self.rotating_y_low = float(value)
                    elif name == "rotating_y_high":
                        self.rotating_y_high = float(value)
                    elif name == "vision_lateral_tolerance":
                        self.lateral_tolerance = float(value)
                except ValueError:
                    self.get_logger().warning("Ignoring invalid SHOOT_CONTROL_ARGS value for {}".format(name))

        def _start_shooter(self):
            port_name = os.environ.get("SHOOT_PORT", "/dev/shoot") or "/dev/shoot"
            baud = os.environ.get("SHOOT_BAUD", "9600") or "9600"
            self.shooter = subprocess.Popen(
                [
                    "ros2", "run", "abot_driver_ros2", "abot_shoot_driver",
                    "--ros-args", "-p", "use_sim_time:=false", "-p",
                    "serial_port:={}".format(port_name), "-p", "baud_rate:={}".format(baud),
                    "-p", "fire_pulse_ms:={}".format(self.pulse_ms),
                ],
                stdout=None,
                stderr=None,
            )

        def _stop_shooter(self):
            if self.shooter is None or self.shooter.poll() is not None:
                self.shooter = None
                return
            self.shooter.terminate()
            try:
                self.shooter.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                self.shooter.kill()
                self.shooter.wait()
            self.shooter = None

        def _restart_shooter(self):
            self._stop_shooter()
            self._start_shooter()

        def _odom_cb(self, message):
            self.odom_pose = (
                float(message.pose.pose.position.x),
                float(message.pose.pose.position.y),
            )
            twist = message.twist.twist
            self.odom_speed = math.hypot(twist.linear.x, twist.linear.y)
            self.odom_wz = abs(twist.angular.z)
            self.odom_wall = time.monotonic()

        def _camera_info_cb(self, message):
            if len(message.k) >= 9:
                self.cx, self.cy = float(message.k[2]), float(message.k[5])
            if len(message.k) >= 5 and message.k[0] > 0.0 and message.k[4] > 0.0:
                self.fx, self.fy = float(message.k[0]), float(message.k[4])

        def _camera_cb(self, message):
            try:
                frame = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
                self.mean_luma = float(cv2.cvtColor(frame[::4, ::4], cv2.COLOR_BGR2GRAY).mean())
                now = time.monotonic()
                self.camera_wall = now
                self.camera_wall_times.append(now)
            except (ValueError, RuntimeError) as exc:
                self.get_logger().warning("Camera status decode failed: {}".format(exc))

        def _preview_cb(self, message):
            try:
                frame = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
                metrics = self._current_metrics() if self.kind == "rotating" else None
                fit = self.rotating_status if metrics is not None else None
                if fit is not None and fit["hub"][2] <= 0.1:
                    fit = None
                if fit is not None:
                    hub_x, hub_y, z = fit["hub"]
                    aim_u, aim_v = self._active_aim_center()
                    center = (
                        int(round(aim_u + self.fx * hub_x / z)),
                        int(round(aim_v + self.fy * hub_y / z)),
                    )
                    radius = int(round(
                        0.5 * (self.fx + self.fy) * 0.15 * fit["scale"] / z
                    ))
                    cyan = (255, 255, 0)
                    cv2.circle(frame, center, radius, cyan, 1, cv2.LINE_AA)
                    cv2.drawMarker(
                        frame, center, cyan, cv2.MARKER_CROSS, 18, 2, cv2.LINE_AA
                    )
                    align_dx, target_y = rotating_intersection_dx(
                        fit, self.locked_rotating_side
                    )
                    intersection = (
                        int(round(aim_u + self.fx * align_dx / z)),
                        int(round(aim_v + self.fy * target_y / z)),
                    )
                    cv2.drawMarker(
                        frame, intersection, (255, 255, 255),
                        cv2.MARKER_DIAMOND, 16, 2, cv2.LINE_AA,
                    )
                    cv2.putText(
                        frame,
                        "HUB  omega={:+.3f}  R x {:.3f}".format(
                            fit["omega"], fit["scale"]
                        ),
                        (8, frame.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, cyan, 1, cv2.LINE_AA,
                    )
                    predicted = fit.get("predicted_pose")
                    if predicted is not None and predicted[2] > 0.1:
                        point = (
                            int(round(aim_u + self.fx * predicted[0] / predicted[2])),
                            int(round(aim_v + self.fy * predicted[1] / predicted[2])),
                        )
                        color = (0, 255, 0) if fit.get("ready") else (0, 165, 255)
                        cv2.circle(frame, point, 7, color, 2, cv2.LINE_AA)
                        cv2.putText(
                            frame, "P{}".format(self.target_id),
                            (point[0] + 8, point[1] - 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2, cv2.LINE_AA,
                        )
                ok, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
                if ok:
                    self.preview_b64 = base64.b64encode(encoded.tobytes()).decode("ascii")
                    self.preview_seq += 1
            except (ValueError, RuntimeError) as exc:
                self.get_logger().warning("Preview decode failed: {}".format(exc))

        def _detections_cb(self, message):
            now = time.monotonic()
            self.detections_stamp_ns = max(
                (int(marker.header.stamp.sec) * 1_000_000_000
                 + int(marker.header.stamp.nanosec) for marker in message.markers),
                default=0,
            )
            current = {}
            velocities = {}
            for marker in message.markers:
                target_id = int(marker.id)
                if target_id not in range(0, 9):
                    continue
                position = marker.pose.position
                pose = (float(position.x), float(position.y), float(position.z))
                current[target_id] = pose
                history = self.marker_history.get(target_id)
                if history is None:
                    history = deque(maxlen=20)
                    self.marker_history[target_id] = history
                history.append((now, pose[0], pose[1], pose[2]))
                pref_x, pref_y = [], []
                fall_x, fall_y = [], []
                samples = list(history)[-12:]
                for index, first in enumerate(samples):
                    for second in samples[index + 1:]:
                        dt = second[0] - first[0]
                        if dt > 1e-6:
                            sx = (second[1] - first[1]) / dt
                            sy = (second[2] - first[2]) / dt
                            fall_x.append(sx)
                            fall_y.append(sy)
                            if 0.08 <= dt <= 0.80:
                                pref_x.append(sx)
                                pref_y.append(sy)
                slopes_x = pref_x if pref_x else fall_x
                slopes_y = pref_y if pref_y else fall_y
                velocities[target_id] = (
                    median(slopes_x) if slopes_x else 0.0,
                    median(slopes_y) if slopes_y else 0.0,
                )
            self.markers = current
            self.marker_velocities = velocities
            self.detections_wall = now
            if self.kind == "rotating" and sum(
                target_id in current for target_id in ROTATING_TAG_LAYOUT
            ) < 2:
                self._reset_rotating_fit()

        def _serve_ui(self):
            buffers = {}
            connections = []
            while rclpy.ok():
                closed = [connection for connection in connections if connection.fileno() < 0]
                for connection in closed:
                    connections.remove(connection)
                    buffers.pop(connection, None)
                    with self.client_lock:
                        if connection in self.ui_clients:
                            self.ui_clients.remove(connection)
                try:
                    readable, _, _ = __import__("select").select(
                        [self.server] + connections, [], [], 0.1
                    )
                except ValueError:
                    closed = [connection for connection in connections if connection.fileno() < 0]
                    for connection in closed:
                        connections.remove(connection)
                        buffers.pop(connection, None)
                        with self.client_lock:
                            if connection in self.ui_clients:
                                self.ui_clients.remove(connection)
                    time.sleep(0.1)
                    continue
                except OSError:
                    break
                for ready in readable:
                    if ready is self.server:
                        try:
                            connection, _ = self.server.accept()
                            connection.setblocking(False)
                            connections.append(connection)
                            buffers[connection] = b""
                            with self.client_lock:
                                self.ui_clients.append(connection)
                        except OSError:
                            continue
                        continue
                    try:
                        chunk = ready.recv(16384)
                        if not chunk:
                            raise OSError("client disconnected")
                        buffers[ready] += chunk
                        while b"\n" in buffers[ready]:
                            raw, buffers[ready] = buffers[ready].split(b"\n", 1)
                            self.commands.put(raw.decode("utf-8", "replace"))
                    except OSError:
                        if ready in connections:
                            connections.remove(ready)
                        buffers.pop(ready, None)
                        with self.client_lock:
                            if ready in self.ui_clients:
                                self.ui_clients.remove(ready)
                        try:
                            ready.close()
                        except OSError:
                            pass

        def _send(self, message):
            payload = (message + "\n").encode("utf-8")
            failed = []
            with self.client_lock:
                for client in self.ui_clients:
                    try:
                        client.sendall(payload)
                    except BlockingIOError:
                        continue
                    except OSError:
                        failed.append(client)
                for client in failed:
                    self.ui_clients.remove(client)
                    try:
                        client.close()
                    except OSError:
                        pass

        def _set_detector_parameters(self, **values):
            if not self.detector_params.service_is_ready():
                self.status_text = "Target detector parameter service offline"
                return False
            request = SetParameters.Request()
            request.parameters = [
                Parameter(name=name, value=float(value)).to_parameter_msg()
                for name, value in values.items()
            ]
            future = self.detector_params.call_async(request)

            def completed(result):
                try:
                    response = result.result()
                    rejected = [item.reason for item in response.results if not item.successful]
                    if rejected:
                        self.status_text = "Parameter rejected: {}".format("; ".join(rejected))
                    else:
                        self.status_text = "Detector parameters updated"
                except Exception as exc:
                    self.status_text = "Parameter update failed: {}".format(exc)

            future.add_done_callback(completed)
            return True

        def _active_aim_center(self):
            center = self.aim_centers[self.kind]
            return (
                center[0] if center[0] > 0.0 else self.cx,
                center[1] if center[1] > 0.0 else self.cy,
            )

        def _set_active_aim(self, aim_x, aim_y):
            center = self.aim_centers[self.kind]
            center[0], center[1] = float(aim_x), float(aim_y)
            self.aim_x, self.aim_y = center
            return self._set_detector_parameters(
                **{
                    "{}_aim_pixel_x".format(self.kind): center[0],
                    "{}_aim_pixel_y".format(self.kind): center[1],
                }
            )

        def _selected_pose(self):
            if self.kind == "rotating":
                observation = self._infer_rotating_target(self.target_id)
                if observation is None:
                    return None
                if observation["source"] == "fit":
                    align_dx, _target_y = rotating_intersection_dx(
                        observation, self.locked_rotating_side
                    )
                    return (
                        align_dx, observation["hub_y"], observation["z"], "hub"
                    )
                return (*observation["pose"], observation["source"])
            if self.kind == "moving":
                visible = [target_id for target_id in range(6, 9) if target_id in self.markers]
                if visible:
                    return (
                        median(self.markers[target_id][0] for target_id in visible),
                        median(self.markers[target_id][1] for target_id in visible),
                        median(self.markers[target_id][2] for target_id in visible),
                        "center",
                    )
            pose = self.markers.get(self.target_id)
            if pose is None:
                return None
            return (*pose, "direct")

        def _infer_rotating_target(self, target_id):
            if self.kind != "rotating" or target_id not in ROTATING_TAG_LAYOUT:
                return None

            target_pose = self.markers.get(target_id)
            visible = [
                (marker_id, *ROTATING_TAG_LAYOUT[marker_id], self.markers[marker_id])
                for marker_id in ROTATING_TAG_LAYOUT
                if marker_id in self.markers
            ]
            if len(visible) < 2:
                self._reset_rotating_fit()
                if target_pose is None:
                    return None
                return {
                    "pose": target_pose,
                    "velocity": self.marker_velocities.get(target_id, (0.0, 0.0)),
                    "hub": None,
                    "source": "direct",
                    "omega": 0.0,
                    "scale": 1.0,
                    "angle": None,
                    "z": target_pose[2],
                }

            count = len(visible)
            mean_local_x = sum(item[1] for item in visible) / count
            mean_local_y = sum(item[2] for item in visible) / count
            mean_observed_x = sum(item[3][0] for item in visible) / count
            mean_observed_y = sum(item[3][1] for item in visible) / count
            cosine_sum = 0.0
            sine_sum = 0.0
            local_norm2 = 0.0
            for _marker_id, local_x, local_y, observed in visible:
                centered_local_x = local_x - mean_local_x
                centered_local_y = local_y - mean_local_y
                observed_x = observed[0] - mean_observed_x
                observed_y = observed[1] - mean_observed_y
                cosine_sum += centered_local_x * observed_x + centered_local_y * observed_y
                sine_sum += centered_local_x * observed_y - centered_local_y * observed_x
                local_norm2 += centered_local_x ** 2 + centered_local_y ** 2
            if abs(cosine_sum) + abs(sine_sum) <= 1e-8 or local_norm2 <= 1e-8:
                self._reset_rotating_fit()
                if target_pose is None:
                    return None
                return {
                    "pose": target_pose,
                    "velocity": self.marker_velocities.get(target_id, (0.0, 0.0)),
                    "hub": None,
                    "source": "direct",
                    "omega": 0.0,
                    "scale": 1.0,
                    "angle": None,
                    "z": target_pose[2],
                }

            angle = math.atan2(sine_sum, cosine_sum)
            cosine = math.cos(angle)
            sine = math.sin(angle)
            scale = max(0.4, min(1.5, math.hypot(cosine_sum, sine_sum) / local_norm2))
            hub_x = mean_observed_x - cosine * (scale * mean_local_x) + sine * (scale * mean_local_y)
            hub_y = mean_observed_y - sine * (scale * mean_local_x) - cosine * (scale * mean_local_y)
            if self.rotating_fit_smooth is None:
                self.rotating_fit_smooth = (hub_x, hub_y, scale)
            else:
                alpha = 0.25
                old_x, old_y, old_scale = self.rotating_fit_smooth
                self.rotating_fit_smooth = (
                    old_x + alpha * (hub_x - old_x),
                    old_y + alpha * (hub_y - old_y),
                    old_scale + alpha * (scale - old_scale),
                )
            hub_x, hub_y, scale = self.rotating_fit_smooth
            median_z = median(item[3][2] for item in visible)
            hub = (hub_x, hub_y, median_z)
            frame_stamp = self.detections_wall
            if frame_stamp > self.rotating_angle_stamp:
                if self.rotating_angle_raw is None:
                    self.rotating_angle_unwrapped = angle
                else:
                    self.rotating_angle_unwrapped += self._wrap_angle(
                        angle - self.rotating_angle_raw
                    )
                self.rotating_angle_raw = angle
                self.rotating_angle_stamp = frame_stamp
                self.rotating_angle_history.append(
                    (frame_stamp, self.rotating_angle_unwrapped)
                )
            omega = self._robust_scalar_velocity(self.rotating_angle_history)
            self.rotating_omega = omega
            local_x, local_y = ROTATING_TAG_LAYOUT[target_id]
            pose = (
                hub_x + scale * (cosine * local_x - sine * local_y),
                hub_y + scale * (sine * local_x + cosine * local_y),
                median_z,
            )
            velocity = (
                -omega * (pose[1] - hub_y),
                omega * (pose[0] - hub_x),
            )
            self.rotating_status = {
                "hub": hub,
                "hub_x": hub_x,
                "hub_y": hub_y,
                "z": median_z,
                "scale": scale,
                "omega": omega,
                "angle": self.rotating_angle_unwrapped,
                "history_count": len(self.rotating_angle_history),
            }
            return {
                "pose": pose,
                "velocity": velocity,
                "hub": hub,
                "hub_x": hub_x,
                "hub_y": hub_y,
                "source": "fit",
                "omega": omega,
                "scale": scale,
                "angle": self.rotating_angle_unwrapped,
                "z": median_z,
            }

        def _reset_rotating_fit(self):
            self.rotating_angle_history.clear()
            self.rotating_angle_raw = None
            self.rotating_angle_unwrapped = None
            self.rotating_angle_stamp = 0.0
            self.rotating_status = None
            self.rotating_omega = 0.0
            self.rotating_fit_smooth = None

        @staticmethod
        def _wrap_angle(angle):
            return math.atan2(math.sin(angle), math.cos(angle))

        @staticmethod
        def _robust_scalar_velocity(history):
            values = list(history)
            preferred = []
            fallback = []
            for index, first in enumerate(values):
                for second in values[index + 1:]:
                    elapsed = second[0] - first[0]
                    if elapsed > 1e-6:
                        slope = (second[1] - first[1]) / elapsed
                        fallback.append(slope)
                        if 0.08 <= elapsed <= 0.80:
                            preferred.append(slope)
            slopes = preferred if preferred else fallback
            return median(slopes) if slopes else 0.0

        def _current_metrics(self):
            if self.detections_wall <= 0.0 or time.monotonic() - self.detections_wall > 0.5:
                if self.kind == "rotating":
                    self._reset_rotating_fit()
                return None
            pose = self._selected_pose()
            if pose is None:
                return None
            dx, dy, distance, source = pose
            if self.detections_stamp_ns > 0:
                age = max(0.0, min(0.50, (self.get_clock().now().nanoseconds - self.detections_stamp_ns) / 1e9))
            else:
                age = max(0.0, min(0.15, time.monotonic() - self.detections_wall))
            rotating = (
                self._infer_rotating_target(self.target_id)
                if self.kind == "rotating" else None
            )
            if rotating is not None and rotating["source"] == "fit":
                marker = rotating["pose"]
                vx, _vy = rotating["velocity"]
                source = "hub"
                predict_sec = max(
                    0.0,
                    age + max(0.0, marker[2] + self.camera_to_muzzle_offset)
                    / self.projectile_speed + self.rotating_lead / 1000.0,
                )
                predicted_angle = rotating["angle"] + rotating["omega"] * predict_sec
                local_x, local_y = ROTATING_TAG_LAYOUT[self.target_id]
                hub_x, hub_y, _hub_z = rotating["hub"]
                predicted_pose = (
                    hub_x + rotating["scale"] * (
                        math.cos(predicted_angle) * local_x
                        - math.sin(predicted_angle) * local_y
                    ),
                    hub_y + rotating["scale"] * (
                        math.sin(predicted_angle) * local_x
                        + math.cos(predicted_angle) * local_y
                    ),
                    marker[2],
                )
                pred_x, pred_y = predicted_pose[0], predicted_pose[1]
                fit_ready = len(self.rotating_angle_history) >= 3
            else:
                marker = self.markers.get(self.target_id)
                vx, vy = self.marker_velocities.get(self.target_id, (0.0, 0.0))
                lead_ms = self.rotating_lead if self.kind == "rotating" else self.moving_lead
                if marker is not None:
                    predict_sec = max(
                        0.0,
                        age + max(0.0, marker[2] + self.camera_to_muzzle_offset)
                        / self.projectile_speed + lead_ms / 1000.0,
                    )
                    pred_x = marker[0] + vx * predict_sec
                    pred_y = marker[1] + vy * predict_sec
                else:
                    pred_x = pred_y = 0.0
                fit_ready = True
                if self.kind != "rotating":
                    self.rotating_status = None
            height_ok = (
                marker is not None
                and (self.kind != "rotating"
                or self.rotating_y_low <= pred_y <= self.rotating_y_high
                )
            )
            x_tolerance = (
                0.018 if self.kind == "rotating" and rotating is not None
                and rotating["source"] == "fit" else 0.015
            )
            ready = (
                marker is not None and fit_ready
                and abs(pred_x) <= x_tolerance and height_ok
            )
            if rotating is not None and rotating["source"] == "fit":
                self.rotating_status.update(
                    predicted_pose=predicted_pose,
                    ready=ready,
                )
            self.last_pred_y = pred_y
            self.last_rotating_fit = rotating
            return dx, dy, distance, vx, pred_x, height_ok, ready, source

        def _fire_once(self):
            now = time.monotonic()
            if now - self.last_fire < 1.0:
                self.status_text = "Fire cooldown: wait {:.1f}s".format(1.0 - (now - self.last_fire))
                return False
            self.shoot_pub.publish(String(data="fire"))
            self.last_fire = now
            metrics = self._current_metrics()
            if metrics:
                dx, dy, _distance, vx, pred_x, _height_ok, _ready, _source = metrics
                self.last_shot_text = "ID{} dx={:+.2f} dy={:+.2f} vx={:+.2f} pred_x={:+.2f}".format(
                    self.target_id, dx, dy, vx, pred_x
                )
            self.status_text = "Fire command sent"
            return True

        def _jog(self, direction):
            self.jog_direction = direction if direction in ("left", "right") else ""
            if not self.jog_direction:
                self._publish_stop()

        def _clear_auto(self):
            self.auto_mode = ""
            self.auto_phase = ""
            self.auto_settled_since = None
            self.auto_ready_count = 0
            self.prev_pred_x = None
            self.prev_pred_y = None

        def _begin_auto(self, mode):
            self._clear_auto()
            self.locked_rotating_side = None
            if self.odom_pose is None or time.monotonic() - self.odom_wall > 1.0:
                self.status_text = "No fresh /odom; auto aim unavailable"
                self._publish_stop()
                return
            self.auto_mode = mode
            self.auto_phase = (
                "waiting_window"
                if self.kind == "moving" and mode == "shoot" else "aligning"
            )
            self.auto_start_pose = self.odom_pose
            self.auto_started = time.monotonic()
            self.jog_direction = ""
            self.auto_settled_since = None
            self._publish_stop()
            self.status_text = "Auto aiming; firing disabled" if mode == "aim" else "Auto aim and fire armed"

        def _handle_command(self, command):
            fields = command.split("|")
            op = fields[0]
            try:
                if op == "target" and len(fields) == 3:
                    kind, target_id = fields[1], int(fields[2])
                    ranges = {"ring": range(0, 1), "rotating": range(1, 6), "moving": range(6, 9)}
                    if kind in ranges and target_id in ranges[kind]:
                        if kind != self.kind or target_id != self.target_id:
                            self._clear_auto()
                            self.locked_rotating_side = None
                        if kind != self.kind:
                            self._reset_rotating_fit()
                        self.kind, self.target_id = kind, target_id
                        self.aim_x, self.aim_y = self.aim_centers[self.kind]
                        self.target_id_pub.publish(UInt8(data=self.target_id))
                        self._clear_auto()
                        self._publish_stop()
                elif op == "jog" and len(fields) == 2:
                    self._jog(fields[1])
                elif op == "fire":
                    self._fire_once()
                elif op == "auto" and len(fields) == 2 and fields[1] in ("aim", "shoot"):
                    self.target_id_pub.publish(UInt8(data=self.target_id))
                    self._begin_auto(fields[1])
                elif op == "stop":
                    self._clear_auto()
                    self.locked_rotating_side = None
                    self.jog_direction = ""
                    self._publish_stop(repeats=10)
                    self.status_text = "Emergency stop: zero velocity sent"
                elif op == "snap":
                    pose = self.markers.get(self.target_id)
                    if pose and pose[2] > 0.1:
                        cur_u, cur_v = self._active_aim_center()
                        self._set_active_aim(
                            cur_u + self.fx * pose[0] / pose[2],
                            cur_v + self.fy * pose[1] / pose[2],
                        )
                        self.dirty = True
                elif op == "adjust" and len(fields) == 3:
                    dx_cm, dy_cm = float(fields[1]), float(fields[2])
                    distance = self._current_metrics()
                    z = distance[2] if distance else self.distance
                    cur_u, cur_v = self._active_aim_center()
                    self._set_active_aim(
                        cur_u + self.fx * dx_cm / 100.0 / max(0.1, z),
                        cur_v + self.fy * dy_cm / 100.0 / max(0.1, z),
                    )
                    self.dirty = True
                elif op == "reset":
                    self._set_active_aim(self.cx, self.cy)
                    self.dirty = True
                elif op == "lead" and len(fields) == 3:
                    delta = float(fields[2])
                    if fields[1] == "rotating":
                        self.rotating_lead = max(-150.0, min(500.0, self.rotating_lead + delta))
                        self.dirty = True
                    elif fields[1] == "moving":
                        self.moving_lead = max(-150.0, min(500.0, self.moving_lead + delta))
                        self.dirty = True
                elif op == "window" and len(fields) == 3:
                    name, value = fields[1], float(fields[2])
                    if name == "low" and value < self.rotating_y_high:
                        self.rotating_y_low = value
                        self.dirty = True
                    elif name == "high" and value > self.rotating_y_low:
                        self.rotating_y_high = value
                        self.dirty = True
                elif op == "tolerance" and len(fields) == 2:
                    self.lateral_tolerance = max(0.002, min(0.05, self.lateral_tolerance + float(fields[1])))
                    self.dirty = True
                elif op == "distance" and len(fields) == 2:
                    value = float(fields[1])
                    if value <= 0.1 or not math.isfinite(value):
                        raise ValueError("fixed target distance must be greater than 0.1 m")
                    self.distance = value
                    self._set_detector_parameters(fixed_target_distance=value)
                    self.dirty = True
                elif op == "pulse" and len(fields) == 2:
                    updated = max(40, min(500, self.pulse_ms + int(fields[1])))
                    if updated != self.pulse_ms:
                        self.pulse_ms = updated
                        self._restart_shooter()
                        self.dirty = True
                elif op == "save":
                    self._save_car_env()
            except (ValueError, OSError) as exc:
                self.status_text = "Command failed: {}".format(exc)
                self.get_logger().warning(self.status_text)

        def _save_car_env(self):
            path = Path("/ws/real_maps/car_env.sh")
            active_aim_x, active_aim_y = self._active_aim_center()
            updates = {
                "AIM_PIXEL_X": "{:.2f}".format(active_aim_x),
                "AIM_PIXEL_Y": "{:.2f}".format(active_aim_y),
                "FIXED_TARGET_DISTANCE": "{:.3f}".format(self.distance),
                "SHOOT_PULSE_MS": str(self.pulse_ms),
            }
            for kind in ("ring", "rotating", "moving"):
                kind_name = kind.upper()
                center = self.aim_centers[kind]
                updates["{}_AIM_PIXEL_X".format(kind_name)] = (
                    "{:.2f}".format(center[0]) if center[0] > 0.0 else ""
                )
                updates["{}_AIM_PIXEL_Y".format(kind_name)] = (
                    "{:.2f}".format(center[1]) if center[1] > 0.0 else ""
                )
            args = shlex.split(os.environ.get("SHOOT_CONTROL_ARGS", ""))
            desired = {
                "rotating_fire_lead": "{:.3f}".format(self.rotating_lead / 1000.0),
                "moving_fire_lead": "{:.3f}".format(self.moving_lead / 1000.0),
                "rotating_y_low": "{:.3f}".format(self.rotating_y_low),
                "rotating_y_high": "{:.3f}".format(self.rotating_y_high),
                "vision_lateral_tolerance": "{:.3f}".format(self.lateral_tolerance),
            }
            output = []
            index = 0
            while index < len(args):
                token = args[index]
                if token in ("-p", "--param") and index + 1 < len(args) and ":=" in args[index + 1]:
                    assignment = args[index + 1]
                    name = assignment.split(":=", 1)[0]
                    if name not in desired:
                        output.extend((token, assignment))
                    index += 2
                    continue
                if ":=" in token and token.split(":=", 1)[0] in desired:
                    index += 1
                    continue
                output.append(token)
                index += 1
            for name, value in desired.items():
                output.append("{}:={}".format(name, value))
            updates["SHOOT_CONTROL_ARGS"] = shlex.join(output)

            if not path.is_file():
                raise OSError("car_env.sh is missing")
            lines = path.read_text(encoding="utf-8").splitlines()
            import re
            for name, value in updates.items():
                assignment = "export {}={}".format(name, shlex.quote(value))
                pattern = re.compile(r"^\s*(?:export\s+)?{}\s*=".format(re.escape(name)))
                updated_lines = []
                kept_assignment = False
                for line in lines:
                    if pattern.match(line):
                        if not kept_assignment:
                            updated_lines.append(assignment)
                            kept_assignment = True
                    else:
                        updated_lines.append(line)
                if not kept_assignment:
                    updated_lines.append(assignment)
                lines = updated_lines
            path.write_text("\n".join(lines) + "\n", encoding="utf-8")
            self.dirty = False
            os.environ.update(updates)
            self.status_text = "已保存 car_env.sh：{} aim=({:.0f},{:.0f}) z={:.2f}m rot={:.0f}ms move={:.0f}ms pulse={}ms".format(
                self.kind,
                active_aim_x,
                active_aim_y,
                self.distance,
                self.rotating_lead,
                self.moving_lead,
                self.pulse_ms,
            )

        def _publish_stop(self, repeats=1):
            zero = Twist()
            for _ in range(repeats):
                self.cmd_pub.publish(zero)
                if repeats > 1:
                    time.sleep(0.05)

        def _tick(self):
            while True:
                try:
                    self._handle_command(self.commands.get_nowait())
                except queue.Empty:
                    break
            if self.auto_mode:
                self.jog_direction = ""
            if (
                self.auto_mode
                and self.auto_phase == "aligning"
                and self.kind == "rotating"
                and self.locked_rotating_side is None
            ):
                fit = self._infer_rotating_target(self.target_id)
                if fit is not None and fit["source"] == "fit":
                    lead_sec = max(0.0, fit["z"] + self.camera_to_muzzle_offset) / self.projectile_speed + self.rotating_lead / 1000.0
                    self.locked_rotating_side = choose_rotating_intersection_side(
                        fit, self.target_id, self.rotating_omega,
                        lead_sec=lead_sec, max_shift=0.30,
                    )
            if self.jog_direction:
                command = Twist()
                command.linear.y = 0.04 if self.jog_direction == "left" else -0.04
                self.cmd_pub.publish(command)
            metrics = self._current_metrics()
            if self.auto_mode:
                now = time.monotonic()
                if now - self.auto_started > 15.0:
                    self._clear_auto()
                    self._publish_stop()
                    self.status_text = "Auto aim timed out"
                elif self.odom_pose is None or time.monotonic() - self.odom_wall > 1.0:
                    self._clear_auto()
                    self._publish_stop()
                    self.status_text = "Lost /odom; auto aim stopped"
                elif self.auto_start_pose is not None and math.hypot(
                    self.odom_pose[0] - self.auto_start_pose[0],
                    self.odom_pose[1] - self.auto_start_pose[1],
                ) >= 0.35:
                    self._clear_auto()
                    self._publish_stop()
                    self.status_text = "Auto aim stopped at 0.35 m odom limit"
                elif self.auto_phase == "waiting_window":
                    self._publish_stop()
                    stopped = self.odom_speed <= 0.015 and self.odom_wz <= 0.025
                    if self.kind == "rotating":
                        history = self.rotating_angle_history
                        history_ready = (
                            len(history) >= 5
                            and history[-1][0] - history[0][0] >= 0.12
                        )
                        if stopped and metrics is not None and metrics[7] == "hub" and history_ready:
                            pred_x = metrics[4]
                            pred_y = self.last_pred_y
                            rot = self.last_rotating_fit
                            side_crossing = (
                                rot is not None
                                and rot.get("hub") is not None
                                and abs(rot["hub"][1]) < 0.15 * rot.get("scale", 1.0)
                            )
                            if side_crossing:
                                fire_hit = abs(pred_x) <= 0.015 and (
                                    abs(pred_y) <= 0.003
                                    or (
                                        self.prev_pred_y is not None
                                        and self.prev_pred_y * pred_y <= 0.0
                                        and abs(pred_y) <= 0.010
                                    )
                                )
                            else:
                                fire_hit = abs(pred_y) <= 0.015 and (
                                    abs(pred_x) <= 0.002
                                    or (
                                        self.prev_pred_x is not None
                                        and self.prev_pred_x * pred_x <= 0.0
                                        and abs(pred_x) <= 0.008
                                    )
                                )
                            if fire_hit and self._fire_once():
                                self._clear_auto()
                            else:
                                self.prev_pred_x = pred_x
                                self.prev_pred_y = pred_y
                        else:
                            self.prev_pred_x = None
                            self.prev_pred_y = None
                    elif self.kind == "moving":
                        history = self.marker_history.get(self.target_id, ())
                        history_ready = (
                            len(history) >= 6
                            and history[-1][0] - history[0][0] >= 0.20
                        )
                        if stopped and metrics is not None and history_ready:
                            pred_x = metrics[4]
                            fire_hit = abs(pred_x) <= 0.004 or (
                                self.prev_pred_x is not None
                                and self.prev_pred_x * pred_x <= 0.0
                                and abs(pred_x) <= 0.010
                            )
                            if fire_hit and self._fire_once():
                                self._clear_auto()
                            else:
                                self.prev_pred_x = pred_x
                        else:
                            self.prev_pred_x = None
                    else:
                        target_ready = metrics is not None and metrics[6]
                        if stopped and target_ready:
                            if self.auto_settled_since is None:
                                self.auto_settled_since = now
                            self.auto_ready_count += 1
                            if now - self.auto_settled_since >= 0.20 and self.auto_ready_count >= 2:
                                if self._fire_once():
                                    self._clear_auto()
                        else:
                            self.auto_settled_since = None
                            self.auto_ready_count = 0
                    if metrics is None or (
                        self.kind == "rotating" and metrics[7] != "hub"
                    ):
                        self.status_text = "Waiting for target firing window"
                elif metrics is None:
                    self._clear_auto()
                    self._publish_stop()
                    self.status_text = "Target lost; auto aim stopped"
                else:
                    dx, _dy, _distance, _vx, _pred_x, _height_ok, ready, source = metrics
                    if self.kind == "rotating" and source != "hub":
                        self._publish_stop()
                        self.auto_settled_since = None
                        self.status_text = "Waiting for rotating hub fit; base stopped"
                    else:
                        tolerance = self.lateral_tolerance
                        if abs(dx) > tolerance:
                            self.auto_settled_since = None
                            command = Twist()
                            speed_limit = 0.09 if abs(dx) > 0.05 else 0.05
                            speed = max(
                                -speed_limit, min(speed_limit, -1.2 * dx)
                            )
                            if 0.0 < abs(speed) < 0.035:
                                speed = math.copysign(0.035, speed)
                            command.linear.y = speed
                            self.cmd_pub.publish(command)
                        else:
                            self._publish_stop()
                            stopped = self.odom_speed <= 0.015 and self.odom_wz <= 0.025
                            if stopped:
                                if self.auto_settled_since is None:
                                    self.auto_settled_since = now
                                if now - self.auto_settled_since >= 0.20:
                                    if self.auto_mode == "aim":
                                        self._clear_auto()
                                        self.status_text = "Target centered; no shot sent"
                                    elif self.kind == "ring" and ready:
                                        if self._fire_once():
                                            self._clear_auto()
                                    elif self.kind == "rotating":
                                        self.auto_phase = "waiting_window"
                                        self.status_text = "Base settled; waiting for rotating firing window"
                            else:
                                self.auto_settled_since = None
                                self.status_text = "Braking to a stop before firing"

            fps = 0.0
            if len(self.camera_wall_times) >= 2:
                elapsed = self.camera_wall_times[-1] - self.camera_wall_times[0]
                fps = (len(self.camera_wall_times) - 1) / elapsed if elapsed > 0 else 0.0
            camera_online = self.camera_wall > 0.0 and time.monotonic() - self.camera_wall < 1.0
            detections_online = (
                self.detections_wall > 0.0 and time.monotonic() - self.detections_wall <= 0.5
            )
            if camera_online and detections_online and self.status_text == "Waiting for ROS topics":
                self.status_text = "已就绪"
            chassis_online = self.odom_wall > 0.0 and time.monotonic() - self.odom_wall < 1.0
            shooter_online = self.shooter is not None and self.shooter.poll() is None
            if metrics:
                dx, dy, distance, vx, pred_x, _height_ok, ready, source = metrics
            else:
                dx = dy = distance = vx = pred_x = 0.0
                ready = False
                source = "none"
            fit_status = self.rotating_status if source in ("fit", "hub") else None
            display_source = "fit" if source == "hub" else source
            aim_x, aim_y = self._active_aim_center()
            fields = (
                "STATE", "{:.1f}".format(fps), "{:.1f}".format(self.mean_luma),
                "1" if chassis_online else "0", "1" if shooter_online else "0",
                "1" if camera_online else "0", self.kind, str(self.target_id),
                "{:.1f}".format(aim_x), "{:.1f}".format(aim_y),
                "{:.2f}".format(distance), "{:+.3f}".format(dx),
                "{:+.3f}".format(dy), "{:+.3f}".format(vx),
                "{:+.3f}".format(pred_x), "1" if ready else "0",
                self.status_text.replace("|", "/"), self.last_shot_text.replace("|", "/"),
                "{:.2f}".format(self.rotating_lead), "{:.2f}".format(self.moving_lead),
                "{:.3f}".format(self.rotating_y_low), "{:.3f}".format(self.rotating_y_high),
                "{:.3f}".format(self.lateral_tolerance), str(self.pulse_ms),
                "{:.3f}".format(self.distance), display_source,
                "{:+.4f}".format(fit_status["omega"]) if fit_status else "0.0000",
                "{:.4f}".format(fit_status["scale"]) if fit_status else "1.0000",
                "1" if self.dirty else "0",
            )
            now = time.monotonic()
            if now - self.last_state_sent_wall >= 0.05:
                self._send("|".join(fields))
                marker_rows = []
                if self.detections_wall > 0.0 and now - self.detections_wall <= 0.5:
                    for target_id in range(9):
                        pose = self.markers.get(target_id)
                        if pose is not None:
                            marker_rows.append(
                                "{},{:+.1f},{:+.1f},{:.2f}".format(
                                    target_id, pose[0] * 100.0, pose[1] * 100.0, pose[2]
                                )
                            )
                self._send("MARKERS|" + ";".join(marker_rows))
                self.last_state_sent_wall = now
            if (
                self.preview_seq != self.sent_preview_seq
                and now - self.last_preview_sent_wall >= 0.033
            ):
                self._send("FRAME|" + self.preview_b64)
                self.sent_preview_seq = self.preview_seq
                self.last_preview_sent_wall = now

        def close(self):
            self._clear_auto()
            self.locked_rotating_side = None
            self.jog_direction = ""
            self._publish_stop(repeats=10)
            self._stop_shooter()
            try:
                self.server.close()
            except OSError:
                pass

    rclpy.init()
    def handle_sigterm(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, handle_sigterm)
    node = AimShootTuner(port)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def run_host_ui(port):
    import gi
    gi.require_version("Gtk", "3.0")
    from gi.repository import Gdk, GdkPixbuf, GLib, Gtk, Pango

    css = b"""
    window, dialog { background: #0D131A; color: #E7EDF5; }
    label { color: #E7EDF5; }
    frame { background: #151E2B; border: 1px solid #263447; border-radius: 10px; padding: 6px; }
    frame > label { color: #85B8FF; font-weight: bold; }
    label.pill { font-family: monospace; background: #1A2838; border: 1px solid #263447; border-radius: 12px; padding: 5px 9px; }
    label.ready { background: #17452F; color: #83F0AA; }
    label.not-ready { background: #252D38; color: #AAB4C1; }
    label.marker-readout { font-family: monospace; font-size: 8.5pt; }
    label.marker-missing { color: #788492; }
    label.marker-detected { color: #65F28B; }
    label.marker-selected { color: #48E5F3; background: #163544; }
    button { background: #202B39; color: #F3F6FA; border: 1px solid #35445A; border-radius: 7px; padding: 6px 9px; }
    button:hover { background: #2C3B4F; }
    button.shoot { background: #245CB5; font-weight: bold; }
    button.emergency { background: #B32632; color: #FFFFFF; font-weight: bold; }
    button.auto { background: #236A50; font-weight: bold; }
    button.step { padding: 4px 6px; font-size: 9pt; }
    entry, spinbutton { background: #111923; color: #E7EDF5; border: 1px solid #35445A; padding: 5px; }
    """
    provider = Gtk.CssProvider()
    provider.load_from_data(css)
    Gtk.StyleContext.add_provider_for_screen(
        Gdk.Screen.get_default(), provider, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION
    )

    class TunerWindow(Gtk.Window):
        def __init__(self):
            super().__init__(title="Abot 瞄准射击控制台")
            display = Gdk.Display.get_default()
            monitor = display.get_primary_monitor() if display is not None else None
            if monitor is not None:
                geometry = monitor.get_geometry()
                screen_w, screen_h = geometry.width, geometry.height
            else:
                screen = Gdk.Screen.get_default()
                screen_w = screen.get_width() if screen is not None else 1240
                screen_h = screen.get_height() if screen is not None else 720
            self.set_default_size(
                max(320, min(1160, screen_w - 80)),
                max(240, min(660, screen_h - 60)),
            )
            self.set_resizable(True)
            self.sock = None
            self.port = int(port)
            self.connection_deadline = time.monotonic() + 25.0
            self.rx_buffer = b""
            self.state = {}
            self.kind = "ring"
            self.target_id = 0
            self.marker_readouts = {}
            self.marker_values = {}
            self.fire_available = True
            self.last_shot_request = 0.0
            self._syncing_controls = False
            self.cal_step_cm = 0.2
            self._build_ui()
            self.connect("destroy", self._close)
            GLib.timeout_add(200, self._try_connect)

        def _try_connect(self):
            if self.sock is not None:
                return False
            if time.monotonic() >= self.connection_deadline:
                self.status.set_text(
                    "连接超时，请查看 real_logs/aim_tune_*.log"
                )
                return False
            try:
                sock = socket.create_connection(
                    ("127.0.0.1", self.port), timeout=0.15
                )
                if time.monotonic() >= self.connection_deadline:
                    sock.close()
                    self.status.set_text(
                        "连接超时，请查看 real_logs/aim_tune_*.log"
                    )
                    return False
                sock.setblocking(False)
                self.sock = sock
                GLib.io_add_watch(
                    self.sock, GLib.IO_IN | GLib.IO_HUP | GLib.IO_ERR,
                    self._read_socket,
                )
                self.status.set_text("已连接，等待画面与话题…")
                return False
            except OSError:
                if time.monotonic() >= self.connection_deadline:
                    self.status.set_text(
                        "连接超时，请查看 real_logs/aim_tune_*.log"
                    )
                    return False
                return True

        def _send(self, text):
            if self.sock is None:
                return
            try:
                self.sock.sendall((text + "\n").encode("utf-8"))
            except OSError:
                self.status.set_text("连接断开；请关闭并重新打开调参工具")

        def _button(self, label, callback, css_class=None):
            button = Gtk.Button(label=label)
            if css_class:
                button.get_style_context().add_class(css_class)
            button.connect("clicked", callback)
            return button

        def _frame(self, title):
            box = Gtk.Frame(label=title)
            box.set_shadow_type(Gtk.ShadowType.NONE)
            return box

        def _build_ui(self):
            root = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
            root.set_border_width(8)
            self.add(root)
            top = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
            title = Gtk.Label()
            title.set_markup('<span size="large" weight="bold">Abot 瞄准射击控制台</span>')
            top.pack_start(title, False, False, 0)
            self.camera_status = Gtk.Label(label="相机 -- Hz | 亮度 --")
            self.camera_status.set_ellipsize(Pango.EllipsizeMode.END)
            self.camera_status.set_single_line_mode(True)
            self.camera_status.get_style_context().add_class("pill")
            top.pack_start(self.camera_status, True, True, 0)
            self.link_status = Gtk.Label(label="底盘离线 | 发射器离线")
            self.link_status.set_ellipsize(Pango.EllipsizeMode.END)
            self.link_status.set_single_line_mode(True)
            self.link_status.get_style_context().add_class("pill")
            top.pack_end(self.link_status, False, False, 0)
            root.pack_start(top, False, False, 0)

            content = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=10)
            root.pack_start(content, True, True, 0)
            left = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=5)
            content.pack_start(left, False, False, 0)
            self.preview = Gtk.Image()
            self.preview.set_size_request(640, 480)
            self.preview.set_halign(Gtk.Align.START)
            self.preview.set_valign(Gtk.Align.START)
            left.pack_start(self.preview, False, False, 0)
            self.readiness = Gtk.Label(label="击发窗未就绪")
            self.readiness.set_size_request(640, -1)
            self.readiness.set_ellipsize(Pango.EllipsizeMode.END)
            self.readiness.set_single_line_mode(True)
            self.readiness.set_xalign(0.0)
            self.readiness.get_style_context().add_class("pill")
            self.readiness.get_style_context().add_class("not-ready")
            left.pack_start(self.readiness, False, False, 0)
            self.last_shot = Gtk.Label(label="最近一发：--")
            self.last_shot.set_size_request(640, -1)
            self.last_shot.set_ellipsize(Pango.EllipsizeMode.END)
            self.last_shot.set_single_line_mode(True)
            self.last_shot.set_xalign(0.0)
            self.last_shot.get_style_context().add_class("pill")
            left.pack_start(self.last_shot, False, False, 0)

            right = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
            right_scroll = Gtk.ScrolledWindow()
            right_scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
            right_scroll.set_size_request(470, -1)
            content.pack_start(right_scroll, True, True, 0)
            right_scroll.add(right)
            self._build_target_card(right)
            self._build_marker_readouts(right)
            self._build_control_card(right)
            self._build_calibration_card(right)
            self._build_parameter_card(right)

            self.save_button = self._button("保存参数到 car_env.sh", lambda _b: self._send("save"), "shoot")
            save = self.save_button
            root.pack_end(save, False, False, 0)
            self.status = Gtk.Label(label="正在启动并连接后台服务…")
            self.status.set_ellipsize(Pango.EllipsizeMode.END)
            self.status.set_single_line_mode(True)
            self.status.set_xalign(0.0)
            root.pack_end(self.status, False, False, 0)

        def _build_target_card(self, parent):
            frame = self._frame("目标选择")
            grid = Gtk.Grid(column_spacing=6, row_spacing=6, margin=6)
            frame.add(grid)
            parent.pack_start(frame, False, False, 0)
            self.target_spin = Gtk.SpinButton.new_with_range(0, 0, 1)
            self.target_spin.set_value(0)
            self.target_spin.connect("value-changed", self._target_changed)
            self.target_radios = {}
            group = None
            for column, (kind, title) in enumerate((("ring", "0 环靶"), ("rotating", "1–5 旋转"), ("moving", "6–8 移动"))):
                radio = Gtk.RadioButton.new_with_label_from_widget(group, title)
                if group is None:
                    group = radio
                radio.connect("toggled", self._kind_changed, kind)
                grid.attach(radio, column, 0, 1, 1)
                self.target_radios[kind] = radio
            grid.attach(Gtk.Label(label="靶号"), 0, 1, 1, 1)
            grid.attach(self.target_spin, 1, 1, 1, 1)
            snap = self._button("吸附当前靶心 (Snap IDx)", lambda _b: self._send("snap"))
            grid.attach(snap, 2, 1, 1, 1)

        def _build_marker_readouts(self, parent):
            frame = self._frame("目标读数 (ID0–ID8)")
            grid = Gtk.Grid(column_spacing=8, row_spacing=2, margin=4)
            frame.add(grid)
            parent.pack_start(frame, False, False, 0)
            left_ids = (1, 2, 3, 4, 5)
            right_ids = (0, 6, 7, 8, None)
            for row, (left_id, right_id) in enumerate(zip(left_ids, right_ids)):
                for column, target_id in enumerate((left_id, right_id)):
                    if target_id is None:
                        label = Gtk.Label(label="")
                    else:
                        label = Gtk.Label(label="ID{}  --".format(target_id))
                        label.set_xalign(0.0)
                        label.set_width_chars(25)
                        label.set_size_request(205, 20)
                        label.set_ellipsize(Pango.EllipsizeMode.END)
                        label.set_single_line_mode(True)
                        label.get_style_context().add_class("marker-readout")
                        label.get_style_context().add_class("marker-missing")
                        self.marker_readouts[target_id] = label
                    grid.attach(label, column, row, 1, 1)

        def _update_marker_readouts(self, values):
            self.marker_values = values
            for target_id, label in self.marker_readouts.items():
                style = label.get_style_context()
                for name in ("marker-missing", "marker-detected", "marker-selected"):
                    style.remove_class(name)
                if target_id in values:
                    dx_cm, dy_cm, z = values[target_id]
                    label.set_text(
                        "ID{}  {:+6.1f}  {:+5.1f}cm  {:.2f}m".format(
                            target_id, dx_cm, dy_cm, z
                        )
                    )
                    style.add_class(
                        "marker-selected" if target_id == self.target_id
                        else "marker-detected"
                    )
                else:
                    label.set_text("ID{}  --".format(target_id))
                    style.add_class(
                        "marker-selected" if target_id == self.target_id
                        else "marker-missing"
                    )

        def _build_control_card(self, parent):
            frame = self._frame("对准与点动")
            grid = Gtk.Grid(column_spacing=6, row_spacing=6, margin=6)
            frame.add(grid)
            parent.pack_start(frame, False, False, 0)
            left = Gtk.Button(label="底盘左移 · 按住")
            right = Gtk.Button(label="底盘右移 · 按住")
            left.connect("button-press-event", lambda *_: self._send("jog|left"))
            left.connect("button-release-event", lambda *_: self._send("jog|stop"))
            left.connect("leave-notify-event", self._stop_jog_on_focus_loss)
            left.connect("focus-out-event", self._stop_jog_on_focus_loss)
            right.connect("button-press-event", lambda *_: self._send("jog|right"))
            right.connect("button-release-event", lambda *_: self._send("jog|stop"))
            right.connect("leave-notify-event", self._stop_jog_on_focus_loss)
            right.connect("focus-out-event", self._stop_jog_on_focus_loss)
            grid.attach(left, 0, 0, 1, 1)
            grid.attach(self._button("点射 1 发", lambda _b: self._fire_with_cooldown("fire"), "shoot"), 1, 0, 1, 1)
            grid.attach(right, 2, 0, 1, 1)
            grid.attach(self._button("仅自动对准目标", lambda _b: self._send("auto|aim"), "auto"), 0, 1, 2, 1)
            grid.attach(self._button("自动对准并射击", lambda _b: self._fire_with_cooldown("auto|shoot"), "shoot"), 2, 1, 1, 1)
            grid.attach(self._button("紧急停止", lambda _b: self._send("stop"), "emergency"), 0, 2, 3, 1)

        def _build_calibration_card(self, parent):
            frame = self._frame("静止准星校准")
            grid = Gtk.Grid(column_spacing=6, row_spacing=6, margin=6)
            frame.add(grid)
            parent.pack_start(frame, False, False, 0)
            self.cal_direction_buttons = {}
            steps = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            step_group = None
            for label, step in (("0.2 cm", 0.2), ("0.5 cm", 0.5), ("1 cm", 1.0)):
                radio = Gtk.RadioButton.new_with_label_from_widget(step_group, label)
                if step_group is None:
                    step_group = radio
                radio.connect("toggled", self._cal_step_changed, step)
                steps.pack_start(radio, False, False, 0)
                if step == self.cal_step_cm:
                    radio.set_active(True)
            steps.set_hexpand(True)
            grid.attach(steps, 0, 0, 4, 1)
            grid.attach(self._button("重置光心", lambda _b: self._send("reset")), 4, 0, 1, 1)

            directions = (
                ("left", "←", -1.0, 0.0),
                ("right", "→", 1.0, 0.0),
                ("up", "↑", 0.0, -1.0),
                ("down", "↓", 0.0, 1.0),
            )
            for column, (name, arrow, dx, dy) in enumerate(directions):
                button = self._button(
                    "{} {:.1f} cm".format(arrow, self.cal_step_cm),
                    lambda _button, x=dx, y=dy: self._adjust_calibration(x, y),
                )
                self.cal_direction_buttons[name] = (button, arrow)
                grid.attach(button, column, 1, 1, 1)

        def _cal_step_changed(self, radio, step):
            if not radio.get_active():
                return
            self.cal_step_cm = step
            for button, arrow in self.cal_direction_buttons.values():
                label = "{} {} cm".format(
                    arrow, "1" if self.cal_step_cm == 1.0 else "{:.1f}".format(self.cal_step_cm)
                )
                button.set_label(label)

        def _adjust_calibration(self, dx_sign, dy_sign):
            dx_cm = dx_sign * self.cal_step_cm
            dy_cm = dy_sign * self.cal_step_cm
            self._send("adjust|{}|{}".format(dx_cm, dy_cm))

        def _stop_jog_on_focus_loss(self, *_args):
            self._send("jog|stop")
            return False

        def _low_spin_changed(self, widget):
            if not self._syncing_controls:
                self._send("window|low|{:.3f}".format(widget.get_value()))

        def _high_spin_changed(self, widget):
            if not self._syncing_controls:
                self._send("window|high|{:.3f}".format(widget.get_value()))

        def _distance_spin_changed(self, widget):
            if not self._syncing_controls:
                self._send("distance|{:.3f}".format(widget.get_value()))

        def _build_parameter_card(self, parent):
            frame = self._frame("动态参数")
            grid = Gtk.Grid(column_spacing=5, row_spacing=4, margin=6)
            frame.add(grid)
            parent.pack_start(frame, True, True, 0)
            self.rot_lead = Gtk.Label(label="0 ms")
            self.move_lead = Gtk.Label(label="0 ms")
            for row, (kind, label, value_label) in enumerate((("rotating", "旋转提前量", self.rot_lead), ("moving", "移动提前量", self.move_lead))):
                grid.attach(Gtk.Label(label=label), 0, row, 1, 1)
                grid.attach(value_label, 1, row, 1, 1)
                for col, delta in enumerate((-20, -10, 10, 20), start=2):
                    button = self._button("{:+d}".format(delta), lambda _b, k=kind, d=delta: self._send("lead|{}|{}".format(k, d)), "step")
                    grid.attach(button, col, row, 1, 1)
            row = 3
            grid.attach(Gtk.Label(label="旋转高度窗 low / high"), 0, row, 2, 1)
            self.low_spin = Gtk.SpinButton.new_with_range(-2.0, 2.0, 0.01)
            self.high_spin = Gtk.SpinButton.new_with_range(-2.0, 2.0, 0.01)
            self.low_spin.set_value(-0.04)
            self.high_spin.set_value(0.04)
            self.low_spin.connect("value-changed", self._low_spin_changed)
            self.high_spin.connect("value-changed", self._high_spin_changed)
            grid.attach(self.low_spin, 2, row, 1, 1)
            grid.attach(self.high_spin, 3, row, 1, 1)
            grid.attach(Gtk.Label(label="环靶容差"), 0, 4, 1, 1)
            self.tolerance = Gtk.Label(label="0.010 m")
            grid.attach(self.tolerance, 1, 4, 1, 1)
            grid.attach(Gtk.Label(label="固定靶距"), 0, 6, 1, 1)
            self.distance_spin = Gtk.SpinButton.new_with_range(0.2, 4.0, 0.05)
            self.distance_spin.set_value(1.35)
            self.distance_spin.connect("value-changed", self._distance_spin_changed)
            grid.attach(self.distance_spin, 1, 6, 2, 1)
            grid.attach(Gtk.Label(label="准星坐标"), 3, 6, 1, 1)
            self.aim_label = Gtk.Label(label="(0, 0)")
            grid.attach(self.aim_label, 4, 6, 1, 1)
            grid.attach(self._button("-0.005 m", lambda _b: self._send("tolerance|-0.005")), 2, 4, 1, 1)
            grid.attach(self._button("+0.005 m", lambda _b: self._send("tolerance|0.005")), 3, 4, 1, 1)
            grid.attach(Gtk.Label(label="发射脉宽"), 0, 5, 1, 1)
            self.pulse = Gtk.Label(label="180 ms")
            grid.attach(self.pulse, 1, 5, 1, 1)
            grid.attach(self._button("-20 ms", lambda _b: self._send("pulse|-20")), 2, 5, 1, 1)
            grid.attach(self._button("+20 ms", lambda _b: self._send("pulse|20")), 3, 5, 1, 1)

        def _kind_changed(self, radio, kind):
            if not radio.get_active():
                return
            self.kind = kind
            value = {"ring": 0, "rotating": 1, "moving": 6}[kind]
            self.target_spin.set_range(*({"ring": (0, 0), "rotating": (1, 5), "moving": (6, 8)}[kind]))
            self.target_spin.set_value(value)

        def _target_changed(self, widget):
            self.target_id = int(widget.get_value())
            self._update_marker_readouts(self.marker_values)
            self._send("target|{}|{}".format(self.kind, self.target_id))

        def _fire_with_cooldown(self, command):
            now = time.monotonic()
            if now - self.last_shot_request < 1.0:
                self.status.set_text("点射冷却中，请等待 1 秒")
                return
            self.last_shot_request = now
            self._send(command)

        def _read_socket(self, source, condition):
            if condition & (GLib.IO_HUP | GLib.IO_ERR):
                self.status.set_text("ROS 2 调参服务连接已断开")
                return False
            try:
                while True:
                    try:
                        chunk = self.sock.recv(262144)
                    except BlockingIOError:
                        break
                    if not chunk:
                        self.status.set_text("ROS 2 调参服务连接已关闭")
                        return False
                    self.rx_buffer += chunk
                latest_frame = None
                while b"\n" in self.rx_buffer:
                    raw, self.rx_buffer = self.rx_buffer.split(b"\n", 1)
                    packet = raw.decode("utf-8", "replace")
                    if packet.startswith("FRAME|"):
                        latest_frame = packet
                    else:
                        self._handle_packet(packet)
                if latest_frame is not None:
                    self._handle_packet(latest_frame)
            except OSError:
                return False
            return True

        def _handle_packet(self, packet):
            if packet.startswith("FRAME|"):
                encoded = packet[6:]
                try:
                    loader = GdkPixbuf.PixbufLoader.new_with_type("jpeg")
                    loader.write(base64.b64decode(encoded))
                    loader.close()
                    self.preview.set_from_pixbuf(loader.get_pixbuf())
                except Exception as exc:
                    self.status.set_text("画面解码失败：{}".format(exc))
                return
            if packet.startswith("MARKERS|"):
                values = {}
                for row in packet[8:].split(";"):
                    if not row:
                        continue
                    fields = row.split(",")
                    if len(fields) != 4:
                        continue
                    try:
                        target_id = int(fields[0])
                        if target_id in range(9):
                            values[target_id] = tuple(float(value) for value in fields[1:])
                    except ValueError:
                        continue
                self._update_marker_readouts(values)
                return
            fields = packet.split("|")
            if len(fields) < 25 or fields[0] != "STATE":
                return
            fps, luma = float(fields[1]), float(fields[2])
            source = fields[25] if len(fields) > 25 else "direct"
            omega = fields[26] if len(fields) > 26 else "0.0000"
            scale = fields[27] if len(fields) > 27 else "1.0000"
            self.camera_status.set_text("相机 {:.1f} Hz | mean_luma {:.1f}".format(fps, luma))
            self.camera_status.get_style_context().remove_class("warning")
            if luma < 40.0:
                self.camera_status.override_color(Gtk.StateFlags.NORMAL, Gdk.RGBA(1.0, 0.73, 0.16, 1.0))
            else:
                self.camera_status.override_color(Gtk.StateFlags.NORMAL, Gdk.RGBA(0.88, 0.92, 0.97, 1.0))
            self.link_status.set_text(
                ("底盘在线" if fields[3] == "1" else "底盘离线")
                + " | " + ("发射器在线" if fields[4] == "1" else "发射器离线")
                + " | " + ("相机在线" if fields[5] == "1" else "相机离线")
            )
            if source == "fit":
                readiness_text = " · ID{}[拟合] · pred_x {} m · hub_x {} m · ω {} rad/s · R×{}".format(
                    fields[7], fields[14], fields[11], omega, scale
                )
            else:
                readiness_text = " · source={} · ID{} · pred_x {} m · dx {} m · dy {} m · vx {} m/s · z {} m".format(
                    source, fields[7], fields[14], fields[11], fields[12], fields[13], fields[10]
                )
            self.readiness.set_text(
                ("击发窗就绪" if fields[15] == "1" else "击发窗未就绪") + readiness_text
            )
            readiness_style = self.readiness.get_style_context()
            readiness_style.remove_class("ready")
            readiness_style.remove_class("not-ready")
            readiness_style.add_class("ready" if fields[15] == "1" else "not-ready")
            self.last_shot.set_text("最近一发：" + fields[17])
            self.status.set_text(fields[16])
            self.aim_label.set_text("({}, {})".format(fields[8], fields[9]))
            self.rot_lead.set_text("{} ms".format(fields[18]))
            self.move_lead.set_text("{} ms".format(fields[19]))
            self._syncing_controls = True
            try:
                if abs(self.low_spin.get_value() - float(fields[20])) > 0.005:
                    self.low_spin.set_value(float(fields[20]))
                if abs(self.high_spin.get_value() - float(fields[21])) > 0.005:
                    self.high_spin.set_value(float(fields[21]))
                if abs(self.distance_spin.get_value() - float(fields[24])) > 0.01:
                    self.distance_spin.set_value(float(fields[24]))
            finally:
                self._syncing_controls = False
            self.tolerance.set_text("{} m".format(fields[22]))
            self.pulse.set_text("{} ms".format(fields[23]))
            dirty_flag = fields[28] if len(fields) > 28 else "0"
            self.dirty_state = dirty_flag == "1"
            if self.dirty_state:
                self.save_button.set_label("* 有未保存修改 — 点击保存到 car_env.sh")
            else:
                self.save_button.set_label("保存参数到 car_env.sh")

        def _close(self, *_args):
            try:
                if self.sock is not None:
                    if getattr(self, "dirty_state", False):
                        self._send("save")
                        time.sleep(0.25)
                    self._send("stop")
                    self.sock.close()
                    self.sock = None
            except OSError:
                pass
            Gtk.main_quit()

    window = TunerWindow()
    window.show_all()
    Gtk.main()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("node", "host-ui"), default="node")
    parser.add_argument("--port", type=int, default=UI_PORT)
    args = parser.parse_args()
    if args.mode == "host-ui":
        run_host_ui(args.port)
    else:
        run_ros_node(args.port)


if __name__ == "__main__":
    main()
