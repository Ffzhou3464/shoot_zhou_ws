#!/usr/bin/env python3
"""ROS 2 competition flow for clue detection and placeholder shooting."""

import math
import numbers
import os
import re
import select
import shutil
import signal
import stat
import struct
import subprocess
import sys
import threading
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from collections import deque
from statistics import median
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import Empty, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray
from .aim_shoot_core import AimShootConfig, AimShootCore


GOALS = (
    ("clue", -1.03, 1.15, 180.0),
    ("ring", -1.10, 0.50, -90.0),
    ("rotating", 0.0, 0.50, -90.0),
    ("moving", 1.10, 0.50, -90.0),
)
END_APPROACH_GOAL = (1.50, 1.50, -90.0)
CORRIDOR_Y = 1.44
BASE_LINK_OFFSET_X = 0.04
ROTATING_X_AIM = 0.0
ROTATING_X_TOLERANCE = 0.012
ROTATING_X_CONFIRM_TOLERANCE = 0.035
# In the calibrated 640x480 Gazebo camera, tag 1 reaches the upper firing
# crossing at y≈-0.415 m while its lead-predicted x passes through the muzzle axis.
ROTATING_Y_LOW = -0.50
ROTATING_Y_HIGH = -0.28
# Camera optical x/y reverse the station's world x/z tag offsets.
ROTATING_TAG_LAYOUT = {
    1: (-0.150000, 0.000000),
    2: (-0.046353, -0.142658),
    3: (0.121353, -0.088168),
    4: (0.121353, 0.088168),
    5: (-0.046353, 0.142658),
}


def choose_rotating_intersection_side(
    fit, target_id, omega, lead_sec=0.10, max_shift=0.25
):
    hub_x = fit.get("hub_x")
    hub_y = fit.get("hub_y")
    if hub_x is None or hub_y is None:
        return 0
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

    target_x = fit["x"]
    target_y = fit["y"]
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


def build_no_go_wall_points(ring, rotating, moving, no_go_offset):
    ring_x, ring_y = float(ring[0]), float(ring[1])
    rotating_x, rotating_y, rotating_yaw_deg = map(float, rotating[:3])
    moving_x, moving_y = float(moving[0]), float(moving[1])
    dx = moving_x - ring_x
    dy = moving_y - ring_y
    distance = math.hypot(dx, dy)
    rotating_yaw = math.radians(rotating_yaw_deg)
    if distance < 0.05:
        tangent_x = -math.sin(rotating_yaw)
        tangent_y = math.cos(rotating_yaw)
    else:
        tangent_x = dx / distance
        tangent_y = dy / distance
    normal_x = -tangent_y
    normal_y = tangent_x
    facing_x = math.cos(rotating_yaw)
    facing_y = math.sin(rotating_yaw)
    if normal_x * facing_x + normal_y * facing_y <= 0.0:
        normal_x = -normal_x
        normal_y = -normal_y

    stations = ((ring_x, ring_y), (rotating_x, rotating_y), (moving_x, moving_y))
    normal_projection = [x * normal_x + y * normal_y for x, y in stations]
    tangent_projection = [x * tangent_x + y * tangent_y for x, y in stations]
    p_base = max(normal_projection) + float(no_go_offset)
    s_start = min(tangent_projection) - 1.2
    s_end = max(tangent_projection) + 1.2
    intervals = int(math.floor((s_end - s_start) / 0.04))
    s_values = [s_start + index * 0.04 for index in range(intervals + 1)]
    if s_values[-1] < s_end - 1e-9:
        s_values.append(s_end)
    points = []
    for normal_distance in (p_base, p_base + 0.04):
        for along in s_values:
            points.append((
                tangent_x * along + normal_x * normal_distance,
                tangent_y * along + normal_y * normal_distance,
                0.20,
            ))
    endpoints = (
        points[0], points[len(s_values) - 1],
        points[len(s_values)], points[-1],
    )
    return points, endpoints
VISION_LOST_TIMEOUT_SEC = 6.0
MOVING_AIM = 0.0
MOVING_AIM_TOLERANCE = 0.015
MOVING_CONFIRM_TOLERANCE = 0.035
# The simulated cart follows a 0.15 m, 0.25 m/s sinusoid (period ~= 3.77 s).
MOVING_ALIGNMENT_WINDOW_SEC = 2.0 * (2.0 * math.pi * 0.15 / 0.25)
MOVING_ALIGNMENT_MAX_OFFSET = 0.30


class ShootControlNode(Node):
    def __init__(self):
        super().__init__("shoot_control_ros2")
        self.declare_parameter("auto_start", False)
        self.declare_parameter("start_trigger_file", "")
        self.declare_parameter("mock_clue", True)
        self.declare_parameter("clue_settle", 0.20)
        self.declare_parameter("mp3_dir", "")
        self.declare_parameter("navigation_timeout_sec", 180.0)
        self.declare_parameter("vision_alignment", True)
        self.declare_parameter("vision_timeout_sec", 14.0)
        self.declare_parameter("vision_lateral_tolerance", 0.010)
        self.declare_parameter("pose_trim_timeout_sec", 12.0)
        self.declare_parameter("real_trim_pos_tolerance", 0.020)
        self.declare_parameter("real_trim_yaw_tolerance_deg", 1.5)
        self.declare_parameter("post_shot_dwell_sec", 0.45)
        self.declare_parameter("allow_ring_blind_fire", False)
        self.declare_parameter("field_origin_offset_x", 0.0)
        self.declare_parameter("field_origin_offset_y", 0.0)
        self.declare_parameter("field_origin_offset_yaw", 0.0)
        self.declare_parameter("projectile_speed", 15.0)
        self.declare_parameter("camera_to_muzzle_offset", 0.21)
        self.declare_parameter("moving_fire_lead", 0.0)
        self.declare_parameter("rotating_fire_lead", 0.0)
        self.declare_parameter("rotating_use_y", True)
        self.declare_parameter("rotating_y_low", ROTATING_Y_LOW)
        self.declare_parameter("rotating_y_high", ROTATING_Y_HIGH)
        self.declare_parameter("rotating_stable_frames", 1)
        self.declare_parameter("moving_stable_frames", 2)
        self.declare_parameter("skip_moving_center_align", False)
        self.declare_parameter("align_clue_board", True)
        self.declare_parameter("real_waypoints_file", "/ws/real_maps/real_waypoints.yaml")
        self.declare_parameter("moving_min_samples", 4)
        self.declare_parameter("fast_omni_executor", True)
        self.declare_parameter("omni_cruise_speed", 0.68)
        self.declare_parameter("omni_corner_speed", 0.34)
        self.declare_parameter("rotating_fire_x_tol", 0.015)
        self.declare_parameter("rotating_cross_tol", 0.010)
        self.declare_parameter("moving_cross_tol", 0.010)
        self.declare_parameter("hub_smooth_alpha", 0.25)
        self.declare_parameter("direct_bay_transfer", True)
        self.declare_parameter("direct_bay_speed", 0.60)

        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.start_trigger_file = str(
            self.get_parameter("start_trigger_file").value
        ).strip()
        self.mock_clue = bool(self.get_parameter("mock_clue").value)
        self.clue_settle = float(self.get_parameter("clue_settle").value)
        self.navigation_timeout_sec = float(
            self.get_parameter("navigation_timeout_sec").value
        )
        self.vision_alignment = bool(self.get_parameter("vision_alignment").value)
        self.vision_timeout_sec = float(self.get_parameter("vision_timeout_sec").value)
        self.vision_lateral_tolerance = float(self.get_parameter("vision_lateral_tolerance").value)
        self.pose_trim_timeout_sec = float(self.get_parameter("pose_trim_timeout_sec").value)
        self.real_trim_pos_tolerance = float(self.get_parameter("real_trim_pos_tolerance").value)
        self.real_trim_yaw_tolerance_deg = float(
            self.get_parameter("real_trim_yaw_tolerance_deg").value
        )
        self.allow_ring_blind_fire = bool(self.get_parameter("allow_ring_blind_fire").value)
        self.field_origin_offset_x = float(self.get_parameter("field_origin_offset_x").value)
        self.field_origin_offset_y = float(self.get_parameter("field_origin_offset_y").value)
        self.field_origin_offset_yaw = float(self.get_parameter("field_origin_offset_yaw").value)
        self.projectile_speed = float(self.get_parameter("projectile_speed").value)
        self.camera_to_muzzle_offset = float(self.get_parameter("camera_to_muzzle_offset").value)
        self.moving_fire_lead = float(self.get_parameter("moving_fire_lead").value)
        self.use_sim_time = bool(self.get_parameter("use_sim_time").value)
        configured_dwell = float(self.get_parameter("post_shot_dwell_sec").value)
        self.post_shot_dwell_sec = 0.0 if self.use_sim_time else configured_dwell
        self.rotating_fire_lead = float(self.get_parameter("rotating_fire_lead").value)
        self.rotating_use_y = bool(self.get_parameter("rotating_use_y").value)
        self.rotating_y_low = float(self.get_parameter("rotating_y_low").value)
        self.rotating_y_high = float(self.get_parameter("rotating_y_high").value)
        if (
            not self.use_sim_time
            and self.rotating_y_low == -0.50
            and self.rotating_y_high == -0.28
        ):
            self.rotating_y_low, self.rotating_y_high = -0.04, 0.04
        self.rotating_stable_frames = int(self.get_parameter("rotating_stable_frames").value)
        self.moving_stable_frames = int(self.get_parameter("moving_stable_frames").value)
        self.skip_moving_center_align = bool(self.get_parameter("skip_moving_center_align").value)
        self.align_clue_board = bool(self.get_parameter("align_clue_board").value)
        self.real_waypoints = None
        self.virtual_baffles = []
        self.route_via = {}
        if not self.use_sim_time:
            waypoint_path = Path(str(self.get_parameter("real_waypoints_file").value))
            if not waypoint_path.is_file():
                waypoint_path = (
                    Path(get_package_share_directory("shoot_bringup"))
                    / "config"
                    / "real_waypoints.yaml"
                )
            with waypoint_path.open(encoding="utf-8") as stream:
                waypoint_config = yaml.safe_load(stream)
            waypoint_data = (
                waypoint_config.get("waypoints")
                if isinstance(waypoint_config, dict) else None
            )
            required_waypoints = ("clue", "ring", "rotating", "moving", "finish")
            if not isinstance(waypoint_data, dict):
                raise ValueError(
                    "Invalid real waypoint file {}: expected a top-level 'waypoints' mapping".format(
                        waypoint_path
                    )
                )
            corridor_x = waypoint_data.get("corridor_x")
            if (
                isinstance(corridor_x, bool)
                or not isinstance(corridor_x, numbers.Real)
                or not math.isfinite(float(corridor_x))
            ):
                raise ValueError(
                    "Invalid real waypoint file {}: 'corridor_x' must be a finite number".format(
                        waypoint_path
                    )
                )
            for name in required_waypoints:
                coordinates = waypoint_data.get(name)
                if (
                    not isinstance(coordinates, list)
                    or len(coordinates) != 3
                    or any(
                        isinstance(value, bool)
                        or not isinstance(value, numbers.Real)
                        or not math.isfinite(float(value))
                        for value in coordinates
                    )
                ):
                    raise ValueError(
                        "Invalid real waypoint file {}: '{}' must be a list of three finite numbers".format(
                            waypoint_path, name
                        )
                    )
            self.real_waypoints = waypoint_data
            raw_virtual_baffles = waypoint_data.get("virtual_baffles", []) or []
            if not isinstance(raw_virtual_baffles, list):
                raise ValueError(
                    "Invalid real waypoint file {}: 'virtual_baffles' must be a list of line segments".format(
                        waypoint_path
                    )
                )
            for segment in raw_virtual_baffles:
                if (
                    not isinstance(segment, list)
                    or len(segment) != 2
                    or any(
                        not isinstance(point, list)
                        or len(point) != 2
                        or any(
                            isinstance(value, bool)
                            or not isinstance(value, numbers.Real)
                            or not math.isfinite(float(value))
                            for value in point
                        )
                        for point in segment
                    )
                ):
                    raise ValueError(
                        "Invalid real waypoint file {}: each 'virtual_baffles' entry must contain two finite [x, y] points".format(
                            waypoint_path
                        )
                    )
                self.virtual_baffles.append(
                    tuple(tuple(float(value) for value in point) for point in segment)
                )
                if math.hypot(
                    self.virtual_baffles[-1][1][0] - self.virtual_baffles[-1][0][0],
                    self.virtual_baffles[-1][1][1] - self.virtual_baffles[-1][0][1],
                ) <= 1e-6:
                    raise ValueError(
                        "Invalid real waypoint file {}: virtual_baffles segments must have non-zero length".format(
                            waypoint_path
                        )
                    )
            raw_route_via = waypoint_data.get("route_via", {}) or {}
            if not isinstance(raw_route_via, dict):
                raise ValueError(
                    "Invalid real waypoint file {}: 'route_via' must be a stage mapping".format(
                        waypoint_path
                    )
                )
            for stage in (
                "start_to_clue", "ring_to_rotating", "rotating_to_moving", "moving_to_finish"
            ):
                if stage not in raw_route_via:
                    continue
                raw_points = raw_route_via[stage]
                if not isinstance(raw_points, list):
                    raise ValueError(
                        "Invalid real waypoint file {}: route_via.{} must be a list".format(
                            waypoint_path, stage
                        )
                    )
                points = []
                for point in raw_points:
                    if (
                        not isinstance(point, list)
                        or len(point) != 3
                        or any(
                            isinstance(value, bool)
                            or not isinstance(value, numbers.Real)
                            or not math.isfinite(float(value))
                            for value in point
                        )
                    ):
                        raise ValueError(
                            "Invalid real waypoint file {}: route_via.{} entries must be finite [x, y, yaw] lists".format(
                                waypoint_path, stage
                            )
                        )
                    points.append(tuple(float(value) for value in point))
                self.route_via[stage] = points
            if "no_go_x" in waypoint_data and "no_go_offset" not in waypoint_data:
                self.no_go_legacy_x = float(waypoint_data["no_go_x"])
                if not math.isfinite(self.no_go_legacy_x):
                    raise ValueError("Invalid real waypoint file {}: no_go_x must be finite".format(waypoint_path))
                self.no_go_offset = None
            else:
                self.no_go_legacy_x = None
                self.no_go_offset = float(waypoint_data.get("no_go_offset", 0.35))
                if not math.isfinite(self.no_go_offset) or self.no_go_offset < 0.0:
                    raise ValueError("Invalid real waypoint file {}: no_go_offset must be finite and non-negative".format(waypoint_path))
            loaded_path = waypoint_path.resolve()
            self.get_logger().info(
                "Loaded real waypoints from {} (virtual_baffles={}): {}".format(
                    loaded_path,
                    len(self.virtual_baffles),
                    ", ".join(
                        "{}={}".format(name, self.real_waypoints[name])
                        for name in required_waypoints
                    ),
                )
            )
        self.moving_min_samples = int(self.get_parameter("moving_min_samples").value)
        self.fast_omni_executor = bool(self.get_parameter("fast_omni_executor").value)
        self.omni_cruise_speed = float(self.get_parameter("omni_cruise_speed").value)
        self.omni_corner_speed = float(self.get_parameter("omni_corner_speed").value)
        self.rotating_fire_x_tol = float(self.get_parameter("rotating_fire_x_tol").value)
        self.rotating_cross_tol = float(self.get_parameter("rotating_cross_tol").value)
        self.moving_cross_tol = float(self.get_parameter("moving_cross_tol").value)
        self.hub_smooth_alpha = float(self.get_parameter("hub_smooth_alpha").value)
        self.direct_bay_transfer = bool(self.get_parameter("direct_bay_transfer").value)
        self.direct_bay_speed = float(self.get_parameter("direct_bay_speed").value)
        self.aim_core = AimShootCore(AimShootConfig(
            projectile_speed=self.projectile_speed,
            camera_to_muzzle_offset=self.camera_to_muzzle_offset,
            rotating_fire_lead=self.rotating_fire_lead,
            moving_fire_lead=self.moving_fire_lead,
            rotating_y_low=self.rotating_y_low,
            rotating_y_high=self.rotating_y_high,
            rotating_use_y=self.rotating_use_y,
            lateral_tolerance=self.vision_lateral_tolerance,
            rotating_fire_x_tol=self.rotating_fire_x_tol,
            rotating_cross_tol=self.rotating_cross_tol,
            moving_cross_tol=self.moving_cross_tol,
            hub_smooth_alpha=self.hub_smooth_alpha,
            use_sim_time=self.use_sim_time,
            max_shift=0.25,
            max_odom_travel=0.30,
            target_lost_timeout_sec=VISION_LOST_TIMEOUT_SEC,
            rotating_timeout_sec=max(self.vision_timeout_sec, 35.0),
            moving_timeout_sec=max(self.vision_timeout_sec, 18.0),
        ))
        if (
            self.projectile_speed <= 0.0
            or self.pose_trim_timeout_sec <= 0.0
            or self.real_trim_pos_tolerance <= 0.0
            or self.real_trim_yaw_tolerance_deg <= 0.0
            or configured_dwell < 0.0
            or not all(math.isfinite(value) for value in (
                self.field_origin_offset_x, self.field_origin_offset_y, self.field_origin_offset_yaw
            ))
            or self.moving_fire_lead < -0.20
            or self.rotating_fire_lead < -0.20
        ):
            raise ValueError(
                "projectile_speed and pose_trim_timeout_sec must be positive; "
                "fire leads must be at least -0.20 seconds"
            )
        self.mp3_dir = Path(str(self.get_parameter("mp3_dir").value))
        self._async_audio_thread = None
        self.audio_process = None

        self.executor = None
        self.current_goal_handle = None
        # Feed direct alignment commands through Nav2's smoother and collision monitor.
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.shoot_pub = self.create_publisher(String, "/shoot", 10)
        # Simulation-only shot metadata; the real /shoot interface stays "fire".
        self.sim_target_pub = self.create_publisher(UInt8, "/shoot_sim/target_id", 10)
        self.sim_complete_pub = self.create_publisher(Bool, "/shoot_sim/mission_complete", 10)
        self.no_go_wall_pub = None
        self.no_go_wall_timer = None
        self.virtual_baffle_points = []
        if not self.use_sim_time:
            if self.no_go_legacy_x is not None:
                y_values = [-4.5 + index * 0.04 for index in range(138)]
                self.no_go_wall_points = [
                    (x, y, 0.20)
                    for x in (self.no_go_legacy_x, self.no_go_legacy_x + 0.04)
                    for y in y_values
                ]
                self.no_go_wall_endpoints = (
                    self.no_go_wall_points[0], self.no_go_wall_points[137],
                    self.no_go_wall_points[138], self.no_go_wall_points[-1],
                )
                wall_mode = "legacy no_go_x={:.2f}".format(self.no_go_legacy_x)
            else:
                self.no_go_wall_points, self.no_go_wall_endpoints = build_no_go_wall_points(
                    self.real_waypoints["ring"],
                    self.real_waypoints["rotating"],
                    self.real_waypoints["moving"],
                    self.no_go_offset,
                )
                wall_mode = "no_go_offset={:.2f}".format(self.no_go_offset)
            for (x1, y1), (x2, y2) in self.virtual_baffles:
                dx, dy = x2 - x1, y2 - y1
                length = math.hypot(dx, dy)
                normal_x, normal_y = -dy / length, dx / length
                steps = int(math.floor(length / 0.04))
                along_values = [index * 0.04 for index in range(steps + 1)]
                if not along_values or along_values[-1] < length - 1e-9:
                    along_values.append(length)
                for offset in (-0.01, 0.01):
                    for along in along_values:
                        ratio = along / length
                        self.virtual_baffle_points.append((
                            x1 + dx * ratio + normal_x * offset,
                            y1 + dy * ratio + normal_y * offset,
                            0.20,
                        ))
            self.get_logger().info(
                "No-go wall {} endpoints: {} | {} | {} | {}; virtual_baffles={} points={}".format(
                    wall_mode,
                    *["({:.2f},{:.2f})".format(point[0], point[1]) for point in self.no_go_wall_endpoints],
                    len(self.virtual_baffles), len(self.virtual_baffle_points),
                )
            )
            self.no_go_wall_pub = self.create_publisher(
                PointCloud2, "/no_go_wall", 10
            )
            self._publish_no_go_wall()
            self.no_go_wall_timer = self.create_timer(0.1, self._publish_no_go_wall)
        self.latest_detections = {}
        self.target_seen_wall = {}
        self.latest_rotating_codes_wall = None
        self.create_subscription(MarkerArray, "/target/detections", self._target_callback, 1)
        self.rotating_history = deque(maxlen=8)
        self.rotating_angle_history = deque(maxlen=40)
        self.rotating_history_source = None
        self.rotating_angle_raw = None
        self.rotating_angle_unwrapped = None
        self.moving_center_history = deque(maxlen=15)
        self.moving_history_ids = None
        self.latest_moving_visible_ids = ()
        self.latest_moving_center = None
        self.latest_moving_center_wall = None
        self.latest_odom = None
        self.last_clue_failure_math_id = None
        self.last_clue_failure_fruit_id = None
        self.create_subscription(Odometry, "/odom", self._odom_callback, 10)
        self.bridge = CvBridge()
        self.latest_camera = None
        if self.align_clue_board:
            self.create_subscription(
                Image, "/camera/image_raw", self._camera_callback,
                QoSProfile(
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1,
                ),
            )
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.nav_through_client = ActionClient(
            self, NavigateThroughPoses, "/navigate_through_poses"
        )
        self.nav_state_client = self.create_client(GetState, "/bt_navigator/get_state")
        self.nomotion_update_client = self.create_client(
            Empty, "/request_nomotion_update"
        )
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.clue_client = self.create_client(Trigger, "/clue_detection")
        self.clue_service = None
        if self.mock_clue:
            self.clue_service = self.create_service(
                Trigger, "/clue_detection", self._mock_clue_callback
            )

        self.get_logger().info(
            "Controller ready: use_sim_time={}, auto_start={}, mock_clue={}".format(
                self.get_parameter("use_sim_time").value, self.auto_start, self.mock_clue
            )
        )

    def _publish_no_go_wall(self):
        points = self.no_go_wall_points + self.virtual_baffle_points
        message = PointCloud2()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.height = 1
        message.width = len(points)
        message.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        message.is_bigendian = False
        message.point_step = 12
        message.row_step = message.width * message.point_step
        message.is_dense = True
        message.data = b"".join(struct.pack("<fff", *point) for point in points)
        self.no_go_wall_pub.publish(message)

    def _mock_clue_callback(self, _request, response):
        response.success = True
        response.message = "3,7"
        self.get_logger().info("Mock /clue_detection returned 3,7")
        return response

    def _request_start_nomotion_updates(self):
        client = self.nomotion_update_client
        if not client.service_is_ready():
            self.get_logger().warning(
                "/request_nomotion_update is not ready; skipping start localization updates"
            )
            return

        for index in range(3):
            try:
                future = client.call_async(Empty.Request())
                deadline = time.monotonic() + 0.3
                while rclpy.ok() and not future.done() and time.monotonic() < deadline:
                    self._spin_once(min(0.02, max(0.0, deadline - time.monotonic())))
                if not future.done():
                    self.get_logger().warning(
                        "Start localization update {}/3 timed out".format(index + 1)
                    )
                else:
                    exception = future.exception()
                    if exception is not None:
                        self.get_logger().warning(
                            "Start localization update {}/3 failed: {}".format(
                                index + 1, exception
                            )
                        )
            except Exception as exc:
                self.get_logger().warning(
                    "Start localization update {}/3 failed: {}".format(index + 1, exc)
                )
            next_call = time.monotonic() + 0.12
            while rclpy.ok() and time.monotonic() < next_call:
                self._spin_once(
                    min(0.02, max(0.0, next_call - time.monotonic()))
                )

    def _target_callback(self, message):
        self.latest_detections = {marker.id: marker for marker in message.markers}
        received_wall = time.monotonic()
        marker_poses = {
            marker.id: (
                marker.pose.position.x,
                marker.pose.position.y,
                marker.pose.position.z,
            )
            for marker in message.markers
        }
        stamp_ns = max(
            (marker.header.stamp.sec * 1_000_000_000 + marker.header.stamp.nanosec
             for marker in message.markers),
            default=0,
        )
        self.aim_core.update_detections(marker_poses, stamp_ns, received_wall)
        for marker in message.markers:
            if marker.id in range(1, 6):
                self.latest_rotating_codes_wall = received_wall
            self.target_seen_wall[marker.id] = received_wall

        moving_markers = [marker for marker in message.markers if marker.id in (6, 7, 8)]
        if not moving_markers:
            return
        # Camera x is opposite world x. Undo each tag's fixed slide offset before
        # combining detections, so changing visible IDs cannot move the estimated center.
        camera_offsets = {6: 0.085, 7: 0.0, 8: -0.085}
        visible_ids = tuple(sorted(marker.id for marker in moving_markers))
        stamp = max(
            marker.header.stamp.sec + marker.header.stamp.nanosec / 1e9
            for marker in moving_markers
        )
        center_x = median(
            marker.pose.position.x - camera_offsets[marker.id]
            for marker in moving_markers
        )
        center_y = median(marker.pose.position.y for marker in moving_markers)
        center_z = median(marker.pose.position.z for marker in moving_markers)
        sample = (stamp, center_x, center_y, center_z)
        history = self.moving_center_history
        if history and visible_ids != self.moving_history_ids:
            previous = history[-1]
            elapsed = max(0.0, stamp - previous[0])
            plausible_step = 0.015 + 0.25 * elapsed
            if abs(center_x - previous[1]) > plausible_step:
                history.clear()
                self.get_logger().info(
                    "Moving target marker subset changed {}->{} with center discontinuity; "
                    "resetting velocity history".format(self.moving_history_ids, visible_ids)
                )
        self.moving_history_ids = visible_ids
        self.latest_moving_visible_ids = visible_ids
        if not history or stamp > history[-1][0]:
            history.append(sample)
            self.latest_moving_center = sample
            self.latest_moving_center_wall = received_wall
    def _odom_callback(self, message):
        self.latest_odom = message.twist.twist
        self.aim_core.update_odom(
            (message.pose.pose.position.x, message.pose.pose.position.y),
            math.hypot(message.twist.twist.linear.x, message.twist.twist.linear.y),
            abs(message.twist.twist.angular.z),
            time.monotonic(),
        )

    def _camera_callback(self, message):
        self.latest_camera = message

    def _spin_once(self, timeout_sec=0.1):
        self.executor.spin_once(timeout_sec=timeout_sec)

    def _wait_for_sim_time(self, timeout_sec=30.0):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if self.get_clock().now().nanoseconds > 0:
                return True
            self._spin_once(0.1)
        self.get_logger().error("No advancing /clock received; refusing wall-time run")
        return False

    def _wait_future(self, future, timeout_sec, label):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                self.get_logger().error("Timed out waiting for {}".format(label))
                return None
            self._spin_once(0.1)
        if not rclpy.ok():
            return None
        try:
            return future.result()
        except Exception as exc:
            self.get_logger().error("{} failed: {}".format(label, exc))
            return None

    def _sleep_sim_time(self, seconds, label):
        if seconds <= 0.0:
            return True
        start = self.get_clock().now()
        target_ns = start.nanoseconds + int(seconds * 1_000_000_000)
        wall_deadline = time.monotonic() + max(10.0, seconds * 10.0)
        while rclpy.ok() and self.get_clock().now().nanoseconds < target_ns:
            if time.monotonic() >= wall_deadline:
                self.get_logger().error(
                    "Simulation clock stopped during {}".format(label)
                )
                return False
            self._spin_once(0.1)
        return rclpy.ok()

    def _elapsed_sim(self, start):
        return max(0.0, (self.get_clock().now() - start).nanoseconds / 1e9)

    def _publish_stop(self):
        self.cmd_vel_pub.publish(Twist())

    def _post_shot_dwell(self):
        if self.post_shot_dwell_sec <= 0.0:
            return True
        deadline = time.monotonic() + self.post_shot_dwell_sec
        while rclpy.ok() and time.monotonic() < deadline:
            self._publish_stop()
            self._spin_once(min(0.02, max(0.0, deadline - time.monotonic())))
        return rclpy.ok()

    def _blind_fire_fallback(self, stage):
        self._publish_stop()
        self.get_logger().warning(
            "WARN stage={} FALLBACK_BLIND_FIRE".format(stage)
        )

    def _align_clue_board(self):
        if not self.align_clue_board:
            return True
        started = self.get_clock().now()
        timeout_sec = (
            min(self.vision_timeout_sec, 4.5)
            if not self.use_sim_time else self.vision_timeout_sec
        )
        deadline = time.monotonic() + timeout_sec
        last_stamp = None
        stable = 0
        while rclpy.ok() and time.monotonic() < deadline:
            msg = self.latest_camera
            stamp = None if msg is None else (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if msg is not None and stamp != last_stamp:
                last_stamp = stamp
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                height, width = frame.shape[:2]
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                if self.use_sim_time:
                    binary = cv2.threshold(gray, 180, 255, cv2.THRESH_BINARY)[1]
                else:
                    roi_y = int(height * 0.10)
                    roi = gray[roi_y:, :]
                    background = cv2.GaussianBlur(roi, (0, 0), 21)
                    normalized = cv2.divide(roi, cv2.max(background, 1), scale=255)
                    threshold = cv2.threshold(normalized, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)[1]
                    binary = cv2.copyMakeBorder(threshold, roi_y, 0, 0, 0, cv2.BORDER_CONSTANT)
                mask = cv2.morphologyEx(binary,
                                        cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7)))
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                boxes = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > 500]
                boxes = [b for b in boxes if b[2] >= 25 and b[3] >= 40 and b[2] < width * .8
                         and b[3] / b[2] > .4]
                command = Twist()
                if boxes:
                    x, y, w, h = max(boxes, key=lambda b: b[2] * b[3])
                    error = (x + w / 2) - width / 2
                    complete = x > 5 and x + w < width - 5 and y > 5 and y + h < height - 5
                    if complete and w >= 80 and h >= 100 and abs(error) < 35:
                        stable += 1
                        if stable >= 2:
                            self._publish_stop()
                            self.get_logger().info("RESULT stage=clue_alignment status=SUCCEEDED sim_sec={:.3f} box={}".format(self._elapsed_sim(started), (x, y, w, h)))
                            return True
                    else:
                        stable = 0
                        command.angular.z = max(-.25, min(.25, -error * .0015))
                        if (
                            not self.use_sim_time
                            and 0.0 < abs(command.angular.z) < 0.10
                        ):
                            command.angular.z = math.copysign(
                                0.10, command.angular.z
                            )
                        if (y <= 5 or y + h >= height - 5) and abs(error) < width * .25:
                            command.linear.x = -.05
                else:
                    stable = 0
                self.cmd_vel_pub.publish(command)
            self._spin_once(.05)
        self._publish_stop()
        if self.use_sim_time:
            self.get_logger().error("RESULT stage=clue_alignment status=TIMEOUT: complete clue board not visible")
        else:
            self.get_logger().warning("RESULT stage=clue_alignment status=TIMEOUT: complete clue board not visible")
        return False

    def _align_to_target(self, target_id, allow_motion=True):
        started = self.get_clock().now()
        fresh_after_ns = started.nanoseconds
        deadline = time.monotonic() + self.vision_timeout_sec
        stable_frames = 0
        last_stamp_ns = None
        lost_since = self.target_seen_wall.get(target_id, time.monotonic())
        while rclpy.ok() and time.monotonic() < deadline:
            marker = self.latest_detections.get(target_id)
            command = None
            stamp_ns = None if marker is None else (marker.header.stamp.sec * 1_000_000_000 + marker.header.stamp.nanosec)
            lateral = None if marker is None else marker.pose.position.x
            fresh = (
                stamp_ns is not None
                and stamp_ns > fresh_after_ns
                and 0 <= self.get_clock().now().nanoseconds - stamp_ns <= 500_000_000
            )
            if fresh:
                lost_since = None
            elif lost_since is None:
                lost_since = self.target_seen_wall.get(target_id, time.monotonic())
            if lost_since is not None and time.monotonic() - lost_since >= VISION_LOST_TIMEOUT_SEC:
                self._publish_stop()
                return None

            if fresh and stamp_ns != last_stamp_ns:
                last_stamp_ns = stamp_ns
                if abs(lateral) <= self.vision_lateral_tolerance:
                    # Stop as soon as this frame enters the window.  Otherwise the
                    # previous lateral command remains active while stable frames
                    # accumulate and the chassis coasts past its task-center limit.
                    command = Twist()
                    stable_frames += 1
                    if stable_frames >= 3:
                        self._publish_stop()
                        if not self._settle_robot("ring vision alignment"):
                            return False
                        pose = self._lookup_pose()
                        if pose is None:
                            return False
                        if self.use_sim_time:
                            ring_pose = (-1.10, 0.50 + BASE_LINK_OFFSET_X, -90.0)
                        else:
                            ring_pose = tuple(self.real_waypoints["ring"])
                        expected_x, expected_y, _ = self._field_pose(*ring_pose)
                        center_error = math.hypot(expected_x - pose[0], expected_y - pose[1])
                        self.get_logger().info(
                            "RESULT stage=target_alignment target_id={} status=SUCCEEDED "
                            "lateral_m={:.3f} tolerance_m={:.3f} "
                            "center_error_cm={:.2f} sim_sec={:.3f}".format(
                                target_id, lateral, self.vision_lateral_tolerance,
                                center_error * 100.0,
                                self._elapsed_sim(started),
                            )
                        )
                        return True
                else:
                    stable_frames = 0
                    command = Twist()
                    if allow_motion:
                        if self.use_sim_time:
                            lateral_cmd = max(-0.06, min(0.06, -1.2 * lateral))
                        else:
                            speed_limit = 0.09 if abs(lateral) > 0.05 else 0.05
                            lateral_cmd = max(
                                -speed_limit, min(speed_limit, -1.2 * lateral)
                            )
                        if not self.use_sim_time and 0.0 < abs(lateral_cmd) < 0.035:
                            lateral_cmd = math.copysign(0.035, lateral_cmd)
                        command.linear.y = lateral_cmd
            else:
                if stamp_ns is None or self.get_clock().now().nanoseconds - stamp_ns > 500_000_000:
                    stable_frames = 0
                    command = Twist()
            if command is not None:
                self.cmd_vel_pub.publish(command)
            self._spin_once(0.05)
        self._publish_stop()
        if rclpy.ok():
            self.get_logger().info(
                "RESULT stage=target_alignment target_id={} status=TIMEOUT sim_sec={:.3f}".format(
                    target_id, self._elapsed_sim(started)
                )
            )
            return None
        return False

    def _pull_moving_center(self):
        sample = self.latest_moving_center
        sample_wall = self.latest_moving_center_wall
        if (
            sample is None
            or sample_wall is None
            or time.monotonic() - sample_wall > 0.5
            or abs(sample[1]) <= 0.10
        ):
            return None

        previous_pose = self._lookup_pose(timeout_sec=0.1)
        if previous_pose is None:
            return False
        started_sim = self.get_clock().now()
        started_wall = time.monotonic()
        deadline = started_wall + 4.0
        moved = 0.0
        status = "VISION_LOST"
        while rclpy.ok() and time.monotonic() < deadline:
            sample = self.latest_moving_center
            sample_wall = self.latest_moving_center_wall
            if sample is None or sample_wall is None or time.monotonic() - sample_wall > 0.5:
                break
            center_x = sample[1]
            if abs(center_x) <= 0.08:
                status = "CENTERED"
                break
            if moved >= 0.30:
                status = "LIMIT_REACHED"
                break

            command = Twist()
            lateral_speed = self._clamp(-1.2 * center_x, -0.06, 0.06)
            remaining = 0.30 - moved
            command.linear.y = math.copysign(
                min(abs(lateral_speed), remaining / 0.05), lateral_speed
            )
            if not self.use_sim_time and 0.0 < abs(command.linear.y) < 0.035:
                command.linear.y = math.copysign(0.035, command.linear.y)
            self.cmd_vel_pub.publish(command)
            self._spin_once(0.05)
            pose = self._lookup_pose(timeout_sec=0.05)
            if pose is None:
                self._publish_stop()
                return False
            moved += math.hypot(pose[0] - previous_pose[0], pose[1] - previous_pose[1])
            previous_pose = pose
        else:
            if not rclpy.ok():
                self._publish_stop()
                return False
            status = "LIMIT_REACHED"

        if moved >= 0.30:
            status = "LIMIT_REACHED"
        self._publish_stop()
        if not self._settle_robot("moving target fast visual pull"):
            return False
        self.get_logger().info(
            "RESULT stage=moving_visual_fast_pull status={} center_x_m={} moved_m={:.3f} sim_sec={:.3f}".format(
                status,
                "UNAVAILABLE" if sample is None else "{:.4f}".format(sample[1]),
                moved,
                self._elapsed_sim(started_sim),
            )
        )
        return True

    def _align_moving_station(self):
        self._moving_station_moved = False
        if self.skip_moving_center_align:
            return True
        quick_pull = self._pull_moving_center()
        if quick_pull is not None:
            return quick_pull

        started = self.get_clock().now()
        start_ns = started.nanoseconds
        end_ns = start_ns + int(MOVING_ALIGNMENT_WINDOW_SEC * 1_000_000_000)
        wall_deadline = time.monotonic() + max(30.0, MOVING_ALIGNMENT_WINDOW_SEC * 5.0)
        lost_since = self.latest_moving_center_wall or time.monotonic()
        samples = []
        last_stamp_ns = None
        while rclpy.ok() and self.get_clock().now().nanoseconds < end_ns:
            if time.monotonic() >= wall_deadline:
                break
            sample = self.latest_moving_center
            sample_wall = self.latest_moving_center_wall
            if (
                sample is not None
                and sample_wall is not None
                and time.monotonic() - sample_wall <= 0.5
            ):
                lost_since = None
                stamp_ns = int(sample[0] * 1_000_000_000)
                if start_ns < stamp_ns <= self.get_clock().now().nanoseconds and stamp_ns != last_stamp_ns:
                    samples.append(float(sample[1]))
                    last_stamp_ns = stamp_ns
            elif lost_since is None:
                lost_since = sample_wall or time.monotonic()
            if lost_since is not None and time.monotonic() - lost_since >= VISION_LOST_TIMEOUT_SEC:
                self._publish_stop()
                return None
            self._publish_stop()
            self._spin_once(0.05)

        if not rclpy.ok():
            return False
        if len(samples) < self.moving_min_samples:
            self.get_logger().info(
                "RESULT stage=moving_visual_alignment status=INSUFFICIENT_VISION samples={} required={}".format(
                    len(samples), self.moving_min_samples
                )
            )
            return None

        mean_lateral = median(samples)
        if abs(mean_lateral) <= self.vision_lateral_tolerance:
            self.get_logger().info(
                "RESULT stage=moving_visual_alignment status=SUCCEEDED mean_x_m={:.4f} "
                "samples={} correction_m=0.000 sim_sec={:.3f}".format(
                    mean_lateral, len(samples), self._elapsed_sim(started)
                )
            )
            return True

        correction_m = self._clamp(
            -mean_lateral, -MOVING_ALIGNMENT_MAX_OFFSET, MOVING_ALIGNMENT_MAX_OFFSET
        )
        command = Twist()
        command.linear.y = self._clamp(-1.2 * mean_lateral, -0.06, 0.06)
        if not self.use_sim_time and 0.0 < abs(command.linear.y) < 0.035:
            command.linear.y = math.copysign(0.035, command.linear.y)
        move_duration = abs(correction_m / command.linear.y)
        move_start_ns = self.get_clock().now().nanoseconds
        move_end_ns = move_start_ns + int(move_duration * 1_000_000_000)
        move_wall_deadline = time.monotonic() + max(20.0, move_duration * 5.0)
        self._moving_station_moved = True
        while rclpy.ok() and self.get_clock().now().nanoseconds < move_end_ns:
            if time.monotonic() >= move_wall_deadline:
                self._publish_stop()
                self.get_logger().error(
                    "Moving target visual correction timed out after {:.3f}s".format(move_duration)
                )
                return False
            self.cmd_vel_pub.publish(command)
            self._spin_once(0.05)
        self._publish_stop()
        if not self._settle_robot("moving target visual alignment"):
            return False
        self.get_logger().info(
            "RESULT stage=moving_visual_alignment status=CORRECTED mean_x_m={:.4f} "
            "samples={} correction_m={:.3f} speed_mps={:.3f} move_sim_sec={:.3f} sim_sec={:.3f}".format(
                mean_lateral, len(samples), correction_m, command.linear.y,
                move_duration, self._elapsed_sim(started),
            )
        )
        return True

    @staticmethod
    def _wrap_angle(angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _clamp(value, low, high):
        return max(low, min(high, value))

    @staticmethod
    def _regression_velocity(history):
        values = list(history)
        preferred_x = []
        preferred_y = []
        fallback_x = []
        fallback_y = []
        for index, first in enumerate(values):
            for second in values[index + 1:]:
                elapsed = second[0] - first[0]
                if elapsed <= 1e-6:
                    continue
                slope_x = (second[1] - first[1]) / elapsed
                slope_y = (second[2] - first[2]) / elapsed
                fallback_x.append(slope_x)
                fallback_y.append(slope_y)
                if elapsed >= 0.08:
                    preferred_x.append(slope_x)
                    preferred_y.append(slope_y)
        slopes_x = preferred_x if preferred_x else fallback_x
        slopes_y = preferred_y if preferred_y else fallback_y
        if not slopes_x:
            return 0.0, 0.0
        return median(slopes_x), median(slopes_y)

    @staticmethod
    def _recent_robust_velocity(history):
        values = list(history)[-12:]
        pref_x, pref_y = [], []
        fall_x, fall_y = [], []
        for index, first in enumerate(values):
            for second in values[index + 1:]:
                elapsed = second[0] - first[0]
                if elapsed > 1e-6:
                    sx = (second[1] - first[1]) / elapsed
                    sy = (second[2] - first[2]) / elapsed
                    fall_x.append(sx)
                    fall_y.append(sy)
                    if elapsed >= 0.08:
                        pref_x.append(sx)
                        pref_y.append(sy)
        slopes_x = pref_x if pref_x else fall_x
        slopes_y = pref_y if pref_y else fall_y
        if not slopes_x:
            return 0.0, 0.0
        return median(slopes_x), median(slopes_y)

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
                    if elapsed >= 0.08:
                        preferred.append(slope)
        slopes = preferred if preferred else fallback
        return median(slopes) if slopes else 0.0
    def _settle_robot(self, label, timeout_sec=2.0):
        self._publish_stop()
        deadline = time.monotonic() + timeout_sec
        stable = 0
        stable_since = None
        linear_limit = 0.02 if self.use_sim_time else 0.015
        angular_limit = 0.03 if self.use_sim_time else 0.025
        stable_checks = 2 if self.use_sim_time else 10
        while rclpy.ok() and time.monotonic() < deadline:
            velocity = self.latest_odom
            if velocity is not None and (
                math.hypot(velocity.linear.x, velocity.linear.y) < linear_limit
                and abs(velocity.angular.z) < angular_limit
            ):
                if stable == 0:
                    stable_since = time.monotonic()
                stable += 1
                if stable >= stable_checks and (
                    self.use_sim_time or time.monotonic() - stable_since >= 0.20
                ):
                    return True
            else:
                stable = 0
                stable_since = None
            self._spin_once(0.02)
        self.get_logger().error("Robot did not settle before {}".format(label))
        return False

    def _robot_is_stopped(self):
        velocity = self.latest_odom
        linear_limit = 0.02 if self.use_sim_time else 0.015
        angular_limit = 0.03 if self.use_sim_time else 0.025
        return velocity is not None and (
            math.hypot(velocity.linear.x, velocity.linear.y) < linear_limit
            and abs(velocity.angular.z) < angular_limit
        )

    def _trim_pose(
        self,
        label,
        target_x,
        target_y,
        target_yaw_deg,
        position_tolerance=None,
        yaw_tolerance_deg=None,
        timeout_sec=None,
        settle=True,
        max_linear_speed=None,
        hold_x=False,
        x_range=None,
        line_start=None,
    ):
        range_y = target_y
        range_yaw_deg = target_yaw_deg
        target_x, target_y, target_yaw_deg = self._field_pose(
            target_x, target_y, target_yaw_deg
        )
        if x_range is not None:
            range_x_values = (
                self._field_pose(x_range[0], range_y, range_yaw_deg)[0],
                self._field_pose(x_range[1], range_y, range_yaw_deg)[0],
            )
            x_range = (min(range_x_values), max(range_x_values))
        if line_start is not None:
            line_start_x, line_start_y, _ = self._field_pose(
                line_start[0], line_start[1], range_yaw_deg
            )
        if position_tolerance is None:
            position_tolerance = 0.008 if self.use_sim_time else self.real_trim_pos_tolerance
        if yaw_tolerance_deg is None:
            yaw_tolerance_deg = (
                0.5 if self.use_sim_time else self.real_trim_yaw_tolerance_deg
            )
        yaw_tolerance = math.radians(yaw_tolerance_deg)
        started = self.get_clock().now()
        timeout_sec = self.pose_trim_timeout_sec if timeout_sec is None else timeout_sec
        deadline = time.monotonic() + timeout_sec
        target_yaw = math.radians(target_yaw_deg)
        stable = 0
        prev_vx = 0.0
        prev_vy = 0.0
        prev_wz = 0.0
        prev_cmd_time = time.monotonic()
        int_x = 0.0
        x_min = None
        x_max = None
        max_yaw_err_deg = 0.0
        max_track_x_err_cm = 0.0

        def straightness_suffix():
            x_span = (
                "({:.3f}..{:.3f})".format(x_min, x_max)
                if x_min is not None else "(None..None)"
            )
            suffix = " x_span={} max_yaw_deg={:.2f}".format(x_span, max_yaw_err_deg)
            if hold_x:
                suffix += " max_x_err_cm={:.2f}".format(max_track_x_err_cm)
            return suffix

        def within_position(px, py, tolerance):
            if x_range is not None:
                return x_range[0] <= px <= x_range[1] and abs(target_y - py) <= tolerance
            return math.hypot(target_x - px, target_y - py) <= tolerance

        while rclpy.ok() and time.monotonic() < deadline:
            pose = self._lookup_pose(timeout_sec=0.5)
            if pose is None:
                return False
            x, y, yaw = pose
            error_x = target_x - x
            error_y = target_y - y
            error_yaw = self._wrap_angle(target_yaw - yaw)
            distance = math.hypot(error_x, error_y)
            x_min = x if x_min is None else min(x_min, x)
            x_max = x if x_max is None else max(x_max, x)
            max_yaw_err_deg = max(max_yaw_err_deg, math.degrees(abs(error_yaw)))
            if hold_x:
                max_track_x_err_cm = max(max_track_x_err_cm, abs(target_x - x) * 100.0)
            if within_position(x, y, position_tolerance) and abs(error_yaw) <= yaw_tolerance:
                if not settle:
                    self.get_logger().info(
                        "RESULT stage=pose_trim target={} status=SUCCEEDED tf_center=({:.3f},{:.3f}) "
                        "target=({:.3f},{:.3f}) center_error_cm={:.2f} yaw_error_deg={:.2f} sim_sec={:.3f}{}".format(
                            label,
                            x, y, target_x, target_y,
                            distance * 100.0, math.degrees(abs(error_yaw)),
                            self._elapsed_sim(started),
                            straightness_suffix(),
                        )
                    )
                    return True
                stable += 1
                self._publish_stop()
                prev_vx = 0.0
                prev_vy = 0.0
                prev_wz = 0.0
                prev_cmd_time = time.monotonic()
                if stable >= 3:
                    if not self._settle_robot(label):
                        return False
                    final_pose = self._lookup_pose(timeout_sec=0.5)
                    if final_pose is None:
                        return False
                    final_error = math.hypot(target_x - final_pose[0], target_y - final_pose[1])
                    final_yaw_error = abs(self._wrap_angle(target_yaw - final_pose[2]))
                    ok = within_position(final_pose[0], final_pose[1], position_tolerance) and final_yaw_error <= yaw_tolerance
                    self.get_logger().info(
                        "RESULT stage=pose_trim target={} status={} tf_center=({:.3f},{:.3f}) "
                        "target=({:.3f},{:.3f}) center_error_cm={:.2f} yaw_error_deg={:.2f} sim_sec={:.3f}{}".format(
                            label,
                            "SUCCEEDED" if ok else "OUT_OF_TOLERANCE",
                            final_pose[0], final_pose[1], target_x, target_y,
                            final_error * 100.0, math.degrees(final_yaw_error),
                            self._elapsed_sim(started),
                            straightness_suffix(),
                        )
                    )
                    if self.use_sim_time or ok:
                        return ok
                    stable = 0
            else:
                stable = 0
                cosine = math.cos(yaw)
                sine = math.sin(yaw)
                velocity = self.latest_odom
                vx = 0.0 if velocity is None else float(velocity.linear.x)
                vy = 0.0 if velocity is None else float(velocity.linear.y)
                wz = 0.0 if velocity is None else float(velocity.angular.z)
                v_map_cur_x = cosine * vx - sine * vy
                v_map_cur_y = sine * vx + cosine * vy
                eff_map_x = error_x - 0.10 * v_map_cur_x
                eff_map_y = error_y - 0.10 * v_map_cur_y
                eff_yaw = error_yaw - 0.08 * wz
                now = time.monotonic()
                dt = max(0.01, min(0.2, now - prev_cmd_time))
                x_in_range = (
                    x_range is not None and x_range[0] <= x <= x_range[1]
                )
                near_distance = abs(error_y) if x_in_range else distance
                near = settle and near_distance < 0.05
                command = Twist()
                if near:
                    linear_gain = 1.8
                    linear_limit = 0.15
                    angular_gain = 1.8
                    angular_limit = 0.30
                else:
                    linear_gain = 2.2
                    linear_limit = 0.30 if max_linear_speed is None else float(max_linear_speed)
                    angular_gain = 2.4
                    angular_limit = 1.20
                if hold_x:
                    if line_start is not None and abs(target_y - line_start_y) >= 0.05:
                        t = self._clamp(
                            (y - line_start_y) / (target_y - line_start_y),
                            0.0,
                            1.0,
                        )
                        desired_x = line_start_x + t * (target_x - line_start_x)
                        line_slope = (target_x - line_start_x) / (target_y - line_start_y)
                    else:
                        desired_x = target_x
                        line_slope = 0.0
                    track_error_x = desired_x - x
                    max_track_x_err_cm = max(max_track_x_err_cm, abs(track_error_x) * 100.0)
                    eff_track_x = track_error_x - 0.15 * v_map_cur_x
                    v_map_y = self._clamp(
                        linear_gain * eff_map_y, -linear_limit, linear_limit
                    )
                    if abs(track_error_x) > 0.015:
                        y_scale = max(
                            0.25, 1.0 - (abs(track_error_x) - 0.015) / 0.035
                        )
                        v_map_y *= y_scale
                    if near:
                        int_x = 0.0
                        v_map_x = self._clamp(
                            line_slope * v_map_y + linear_gain * eff_track_x,
                            -linear_limit, linear_limit
                        )
                    else:
                        if int_x * track_error_x < 0.0:
                            int_x = 0.0
                        int_x = self._clamp(
                            int_x + track_error_x * dt, -0.05, 0.05
                        )
                        v_map_x = self._clamp(
                            line_slope * v_map_y
                            + 3.5 * eff_track_x
                            + self._clamp(1.5 * int_x, -0.08, 0.08),
                            -linear_limit,
                            linear_limit,
                        )
                else:
                    v_map_x = linear_gain * eff_map_x
                    v_map_y = linear_gain * eff_map_y
                    speed = math.hypot(v_map_x, v_map_y)
                    if speed > linear_limit:
                        scale = linear_limit / speed
                        v_map_x *= scale
                        v_map_y *= scale
                command.linear.x = cosine * v_map_x + sine * v_map_y
                command.linear.y = -sine * v_map_x + cosine * v_map_y
                if not self.use_sim_time and distance > position_tolerance:
                    minimum_speed = 0.035
                    command_speed = math.hypot(command.linear.x, command.linear.y)
                    if (
                        eff_map_x * error_x + eff_map_y * error_y > 0.0
                        and 0.0 < command_speed < minimum_speed
                    ):
                        scale = minimum_speed / command_speed
                        command.linear.x *= scale
                        command.linear.y *= scale
                command.angular.z = self._clamp(
                    angular_gain * eff_yaw, -angular_limit, angular_limit
                )
                if (
                    not self.use_sim_time
                    and abs(error_yaw) > yaw_tolerance
                    and eff_yaw * error_yaw > 0.0
                    and 0.0 < abs(command.angular.z) < 0.10
                ):
                    command.angular.z = math.copysign(0.10, eff_yaw)
                elif (
                    self.use_sim_time
                    and abs(error_yaw) > math.radians(0.5)
                    and abs(command.angular.z) < 0.035
                ):
                    command.angular.z = math.copysign(0.035, error_yaw)
                if not self.use_sim_time:
                    target_vx = command.linear.x
                    target_vy = command.linear.y
                    target_speed = math.hypot(target_vx, target_vy)
                    prev_speed = math.hypot(prev_vx, prev_vy)
                    if (
                        target_speed > prev_speed
                        and (prev_speed == 0.0 or target_vx * prev_vx + target_vy * prev_vy >= 0.0)
                    ):
                        clamped_speed = min(target_speed, prev_speed + 1.8 * dt)
                        if target_speed > 0.0:
                            scale = clamped_speed / target_speed
                            command.linear.x = target_vx * scale
                            command.linear.y = target_vy * scale
                    target_wz = command.angular.z
                    if abs(target_wz) > abs(prev_wz) and target_wz * prev_wz >= 0.0:
                        max_wz = abs(prev_wz) + 3.6 * dt
                        if abs(target_wz) > max_wz:
                            command.angular.z = math.copysign(max_wz, target_wz)
                    prev_vx = command.linear.x
                    prev_vy = command.linear.y
                    prev_wz = command.angular.z
                    prev_cmd_time = now
                self.cmd_vel_pub.publish(command)
            self._spin_once(0.02)
        self._publish_stop()
        pose = self._lookup_pose(timeout_sec=0.5)
        if pose is not None and not self.use_sim_time:
            final_error = math.hypot(target_x - pose[0], target_y - pose[1])
            final_yaw_error = abs(self._wrap_angle(target_yaw - pose[2]))
            timeout_position_ok = within_position(pose[0], pose[1], 0.08)
            timeout_yaw_limit = math.radians(8.0 if label == "finish" else 5.0)
            if timeout_position_ok and final_yaw_error <= timeout_yaw_limit:
                self.get_logger().warning(
                    "Pose trim timed out at {:.2f}cm/{:.2f}deg for {}; {}".format(
                        final_error * 100.0,
                        math.degrees(final_yaw_error),
                        label,
                        "accepting finish pose as settled" if label == "finish"
                        else "continuing to visual alignment",
                    )
                )
                return True
        self.get_logger().error(
            "RESULT stage=pose_trim target={} status=TIMEOUT tf_center={} target=({:.3f},{:.3f}) "
            "center_error_cm={} yaw_error_deg={} sim_sec={:.3f}{}".format(
                label,
                None if pose is None else "({:.3f},{:.3f})".format(pose[0], pose[1]),
                target_x,
                target_y,
                None if pose is None else "{:.2f}".format(
                    math.hypot(target_x - pose[0], target_y - pose[1]) * 100.0
                ),
                None if pose is None else "{:.2f}".format(
                    math.degrees(abs(self._wrap_angle(target_yaw - pose[2])))
                ),
                self._elapsed_sim(started),
                straightness_suffix(),
            )
        )
        return False

    def _task_pose_trim(self, label, x, y, yaw_deg=-90.0):
        # base_link is 4 cm ahead of base_footprint in the ROS 1 URDF.
        target_y = y + BASE_LINK_OFFSET_X if self.use_sim_time else y
        expected_x, expected_y, expected_yaw_deg = self._field_pose(x, target_y, yaw_deg)
        pose = self._lookup_pose()
        if pose is None:
            return False
        center_error = math.hypot(expected_x - pose[0], expected_y - pose[1])
        yaw_error = abs(self._wrap_angle(math.radians(expected_yaw_deg) - pose[2]))
        pos_tol = (
            0.010
            if (not self.use_sim_time and label in ("ring", "rotating", "moving"))
            else self.real_trim_pos_tolerance
        )
        yaw_tol_deg = (
            1.0
            if (not self.use_sim_time and label in ("ring", "rotating", "moving"))
            else self.real_trim_yaw_tolerance_deg
        )
        if (
            not self.use_sim_time
            and center_error <= pos_tol
            and yaw_error <= math.radians(yaw_tol_deg)
            and self._robot_is_stopped()
        ):
            return True
        trim_threshold = 0.15 if not self.use_sim_time else 0.035
        yaw_threshold = math.radians(8.0) if not self.use_sim_time else math.radians(1.5)
        if center_error > trim_threshold or yaw_error > yaw_threshold:
            if not self._navigate(label + "_precision_approach", x, target_y, yaw_deg):
                return False
        return self._trim_pose(
            label,
            x,
            target_y,
            yaw_deg,
            position_tolerance=None if self.use_sim_time else pos_tol,
            yaw_tolerance_deg=None if self.use_sim_time else yaw_tol_deg,
            timeout_sec=None if self.use_sim_time else 5.0,
        )

    def _reset_aim_history(self, target_id=None):
        self.rotating_history.clear()
        self.rotating_angle_history.clear()
        self.rotating_history_source = None
        self.rotating_angle_raw = None
        self.rotating_angle_unwrapped = None
        self.moving_center_history.clear()
        self.moving_history_ids = None
        self.latest_moving_center = None
    def _flight_time(self, camera_range):
        muzzle_range = max(0.0, camera_range + self.camera_to_muzzle_offset)
        return muzzle_range / self.projectile_speed

    def _rotating_observation(self, target_id):
        now_ns = self.get_clock().now().nanoseconds
        visible = []
        direct = None
        for marker_id, (local_x, local_y) in ROTATING_TAG_LAYOUT.items():
            marker = self.latest_detections.get(marker_id)
            if marker is None:
                continue
            stamp_ns = marker.header.stamp.sec * 1_000_000_000 + marker.header.stamp.nanosec
            age_ns = now_ns - stamp_ns
            if stamp_ns <= 0 or age_ns < 0 or age_ns > 500_000_000:
                continue
            visible.append((marker_id, local_x, local_y, marker, stamp_ns))
            if marker_id == target_id:
                direct = marker, stamp_ns

        if len(visible) >= 2:
            mean_local_x = sum(item[1] for item in visible) / len(visible)
            mean_local_y = sum(item[2] for item in visible) / len(visible)
            mean_observed_x = sum(item[3].pose.position.x for item in visible) / len(visible)
            mean_observed_y = sum(item[3].pose.position.y for item in visible) / len(visible)
            cosine_sum = 0.0
            sine_sum = 0.0
            for _marker_id, local_x, local_y, marker, _stamp_ns in visible:
                centered_local_x = local_x - mean_local_x
                centered_local_y = local_y - mean_local_y
                observed_x = marker.pose.position.x - mean_observed_x
                observed_y = marker.pose.position.y - mean_observed_y
                cosine_sum += centered_local_x * observed_x + centered_local_y * observed_y
                sine_sum += centered_local_x * observed_y - centered_local_y * observed_x
            if abs(cosine_sum) + abs(sine_sum) > 1e-8:
                angle = math.atan2(sine_sum, cosine_sum)
                cosine = math.cos(angle)
                sine = math.sin(angle)
                scale = 1.0
                if not self.use_sim_time:
                    local_norm2 = sum(
                        (local_x - mean_local_x) ** 2 + (local_y - mean_local_y) ** 2
                        for _marker_id, local_x, local_y, _marker, _stamp_ns in visible
                    )
                    if local_norm2 > 1e-8:
                        scale = max(
                            0.4,
                            min(1.5, math.hypot(cosine_sum, sine_sum) / local_norm2),
                        )
                hub_x = mean_observed_x - cosine * (scale * mean_local_x) + sine * (scale * mean_local_y)
                hub_y = mean_observed_y - sine * (scale * mean_local_x) - cosine * (scale * mean_local_y)
                local_x, local_y = ROTATING_TAG_LAYOUT[target_id]
                return {
                    "stamp_ns": max(item[4] for item in visible),
                    "x": hub_x + scale * (cosine * local_x - sine * local_y),
                    "y": hub_y + scale * (sine * local_x + cosine * local_y),
                    "z": median(item[3].pose.position.z for item in visible),
                    "hub_x": hub_x,
                    "hub_y": hub_y,
                    "angle": angle,
                    "visible_count": len(visible),
                    "source": "fit",
                    "inferred": True,
                    "scale": scale,
                }

        if direct is None:
            return None
        marker, stamp_ns = direct
        return {
            "stamp_ns": stamp_ns,
            "x": marker.pose.position.x,
            "y": marker.pose.position.y,
            "z": marker.pose.position.z,
            "hub_x": None,
            "hub_y": None,
            "angle": None,
            "visible_count": 1,
            "source": "direct",
            "inferred": False,
        }
    def _rotating_intersection_dx(self, observation, side=None):
        hub_x = observation.get("hub_x")
        hub_y = observation.get("hub_y")
        if hub_x is None or hub_y is None:
            return None
        radius = 0.15 * observation.get("scale", 1.0)
        if side == 0:
            return hub_x, hub_y - math.copysign(radius, hub_y)
        if abs(hub_y) < radius:
            offset_x = math.sqrt(radius * radius - hub_y * hub_y)
            if side in (-1, 1):
                return hub_x + side * offset_x, 0.0
            intersections = (hub_x + offset_x, hub_x - offset_x)
            return min(intersections, key=abs), 0.0
        return hub_x, hub_y - math.copysign(radius, hub_y)

    def _center_rotating_hub(self, target_id):
        self._rotating_hub_moved = False
        observation = self._rotating_observation(target_id)
        omega = None
        if len(self.rotating_angle_history) >= 3:
            omega = self._robust_scalar_velocity(self.rotating_angle_history)
        if omega is None:
            self._publish_stop()
            angle_samples = deque(maxlen=15)
            last_stamp_ns = None
            sample_deadline = time.monotonic() + 0.20
            prev_raw_angle = None
            unwrapped_angle = None
            while rclpy.ok() and time.monotonic() < sample_deadline:
                sample = self._rotating_observation(target_id)
                if (
                    sample is not None
                    and sample.get("source") == "fit"
                    and sample.get("stamp_ns", 0) > 0
                    and sample["stamp_ns"] != last_stamp_ns
                ):
                    raw_angle = sample["angle"]
                    if prev_raw_angle is None:
                        unwrapped_angle = raw_angle
                    else:
                        unwrapped_angle += self._wrap_angle(raw_angle - prev_raw_angle)
                    angle_samples.append((time.monotonic(), unwrapped_angle))
                    prev_raw_angle = raw_angle
                    last_stamp_ns = sample["stamp_ns"]
                    observation = sample
                self._spin_once(0.02)
            if len(angle_samples) >= 3:
                omega = self._robust_scalar_velocity(angle_samples)
            else:
                omega = 0.0
        if observation is None or observation.get("source") != "fit":
            observation = self._rotating_observation(target_id)
        locked_side = 0
        if observation is not None and observation.get("source") == "fit":
            locked_side = choose_rotating_intersection_side(
                observation,
                target_id,
                omega,
                lead_sec=self._flight_time(observation["z"]) + self.rotating_fire_lead,
                max_shift=0.22,
            )
        intersection = (
            self._rotating_intersection_dx(observation, locked_side)
            if observation is not None else None
        )
        if intersection is None:
            return True
        align_dx, _target_y = intersection
        skip_threshold = 0.015 if self.use_sim_time else 0.005
        if not self.use_sim_time:
            align_samples = [align_dx]
            sample_deadline = time.monotonic() + 0.12
            last_sample_stamp = observation.get("stamp_ns", 0) if observation else 0
            while rclpy.ok() and len(align_samples) < 3 and time.monotonic() < sample_deadline:
                sample = self._rotating_observation(target_id)
                if sample is not None and sample.get("stamp_ns", 0) != last_sample_stamp:
                    sample_intersection = self._rotating_intersection_dx(sample, locked_side)
                    if sample_intersection is not None:
                        align_samples.append(sample_intersection[0])
                        last_sample_stamp = sample.get("stamp_ns", 0)
                        observation = sample
                self._spin_once(0.01)
            align_samples.sort()
            align_dx = align_samples[len(align_samples) // 2]
        if abs(align_dx) <= skip_threshold:
            return True

        previous_pose = self._lookup_pose(timeout_sec=0.1)
        if previous_pose is None:
            return False
        started_sim = self.get_clock().now()
        deadline = time.monotonic() + 4.0
        moved = 0.0
        status = "VISION_LOST"
        self._rotating_hub_moved = True
        stop_threshold = 0.012 if self.use_sim_time else 0.004
        while rclpy.ok() and time.monotonic() < deadline:
            observation = self._rotating_observation(target_id)
            intersection = (
                self._rotating_intersection_dx(observation, locked_side)
                if observation is not None else None
            )
            if intersection is None:
                break
            align_dx, _target_y = intersection
            if abs(align_dx) <= stop_threshold:
                status = "CENTERED"
                break
            if moved >= 0.25:
                status = "LIMIT_REACHED"
                break

            command = Twist()
            if self.use_sim_time:
                lateral_speed = self._clamp(-1.2 * align_dx, -0.06, 0.06)
            else:
                speed_limit = 0.09 if abs(align_dx) > 0.05 else 0.05
                lateral_speed = self._clamp(
                    -1.2 * align_dx, -speed_limit, speed_limit
                )
            if not self.use_sim_time and 0.0 < abs(lateral_speed) < 0.035:
                lateral_speed = math.copysign(0.035, lateral_speed)
            remaining = 0.25 - moved
            command.linear.y = math.copysign(
                min(abs(lateral_speed), remaining / 0.05), lateral_speed
            )
            self.cmd_vel_pub.publish(command)
            self._spin_once(0.05)
            pose = self._lookup_pose(timeout_sec=0.05)
            if pose is None:
                self._publish_stop()
                return False
            moved += math.hypot(pose[0] - previous_pose[0], pose[1] - previous_pose[1])
            previous_pose = pose
        else:
            if not rclpy.ok():
                self._publish_stop()
                return False
            status = "LIMIT_REACHED"

        if moved >= 0.25:
            status = "LIMIT_REACHED"
        self._publish_stop()
        if not self._settle_robot("rotating target hub centering"):
            return False
        if not self.use_sim_time and moved < 0.25:
            observation = self._rotating_observation(target_id)
            intersection = self._rotating_intersection_dx(observation, locked_side) if observation else None
            if intersection is not None and abs(intersection[0]) > 0.010:
                correction_deadline = time.monotonic() + 1.5
                previous_pose = self._lookup_pose(timeout_sec=0.1)
                if previous_pose is None:
                    return False
                while rclpy.ok() and time.monotonic() < correction_deadline and moved < 0.25:
                    observation = self._rotating_observation(target_id)
                    intersection = self._rotating_intersection_dx(observation, locked_side) if observation else None
                    if intersection is None or abs(intersection[0]) <= 0.010:
                        break
                    command = Twist()
                    correction_speed = self._clamp(-1.2 * intersection[0], -0.035, 0.035)
                    if 0.0 < abs(correction_speed) < 0.035:
                        correction_speed = math.copysign(0.035, correction_speed)
                    command.linear.y = math.copysign(min(abs(correction_speed), (0.25 - moved) / 0.05), correction_speed)
                    self.cmd_vel_pub.publish(command)
                    self._spin_once(0.05)
                    pose = self._lookup_pose(timeout_sec=0.05)
                    if pose is None:
                        self._publish_stop()
                        return False
                    moved += math.hypot(pose[0] - previous_pose[0], pose[1] - previous_pose[1])
                    previous_pose = pose
                self._publish_stop()
                if not self._settle_robot("rotating target hub correction"):
                    return False
        hub_x_text = (
            "UNAVAILABLE"
            if observation is None or observation["hub_x"] is None
            else "{:.4f}".format(observation["hub_x"])
        )
        self.get_logger().info(
            "RESULT stage=rotating_hub_center status={} hub_x_m={} moved_m={:.3f} sim_sec={:.3f}".format(
                status,
                hub_x_text,
                moved,
                self._elapsed_sim(started_sim),
            )
        )
        return True

    def _wait_rotating_window(self, target_id):
        started = self.get_clock().now()
        stable = 0
        last_stamp = None
        last_logged_stamp = None
        lost_since = time.monotonic()
        prev_pred_x = None
        prev_pred_y = None
        deadline = time.monotonic() + max(self.vision_timeout_sec, 35.0)
        while rclpy.ok() and (self.use_sim_time or time.monotonic() < deadline):
            observation = self._rotating_observation(target_id)
            command = Twist()
            if observation is not None:
                lost_since = None
                stamp_ns = observation["stamp_ns"]
                source = observation["source"]
                if source != self.rotating_history_source:
                    self.rotating_history.clear()
                    self.rotating_angle_history.clear()
                    self.rotating_angle_raw = None
                    self.rotating_angle_unwrapped = None
                    self.rotating_history_source = source
                    stable = 0
                    last_stamp = None
                    prev_pred_x = None
                    prev_pred_y = None
                sample = (stamp_ns / 1e9, observation["x"], observation["y"], observation["z"])
                if not self.rotating_history or sample[0] > self.rotating_history[-1][0]:
                    self.rotating_history.append(sample)
                    if source == "fit":
                        raw_angle = observation["angle"]
                        if self.rotating_angle_raw is None:
                            self.rotating_angle_unwrapped = raw_angle
                        else:
                            self.rotating_angle_unwrapped += self._wrap_angle(
                                raw_angle - self.rotating_angle_raw
                            )
                        self.rotating_angle_raw = raw_angle
                        self.rotating_angle_history.append(
                            (sample[0], self.rotating_angle_unwrapped)
                        )
                age_ns = self.get_clock().now().nanoseconds - stamp_ns
                if 0 <= age_ns <= 500_000_000 and len(self.rotating_history) >= 3 and stamp_ns > 0:
                    flight_time = self._flight_time(observation["z"])
                    lead = max(0.0, age_ns / 1e9 + flight_time + self.rotating_fire_lead)
                    if source == "fit" and len(self.rotating_angle_history) >= 3:
                        angular_velocity = self._robust_scalar_velocity(self.rotating_angle_history)
                        predicted_angle = self.rotating_angle_unwrapped + angular_velocity * lead
                        local_x, local_y = ROTATING_TAG_LAYOUT[target_id]
                        scale = observation.get("scale", 1.0)
                        predicted_x = observation["hub_x"] + scale * (
                            math.cos(predicted_angle) * local_x - math.sin(predicted_angle) * local_y
                        )
                        predicted_y = observation["hub_y"] + scale * (
                            math.sin(predicted_angle) * local_x + math.cos(predicted_angle) * local_y
                        )
                        velocity_text = "omega={:.4f}".format(angular_velocity)
                    elif source == "direct":
                        vx, vy = self._regression_velocity(self.rotating_history)
                        predicted_x = observation["x"] + vx * lead
                        predicted_y = observation["y"] + vy * lead
                        angular_velocity = None
                        velocity_text = "vx={:.3f} vy={:.3f}".format(vx, vy)
                    else:
                        predicted_x = predicted_y = None
                        angular_velocity = None
                        velocity_text = "velocity=UNAVAILABLE"
                    if predicted_x is not None:
                        confirm_tolerance = (
                            ROTATING_X_CONFIRM_TOLERANCE
                            if self.use_sim_time else 0.025
                        )
                        fire_tolerance = ROTATING_X_TOLERANCE if self.use_sim_time else 0.018
                        angle_history_ready = (
                            self.use_sim_time
                            or (
                                source == "fit"
                                and len(self.rotating_angle_history) >= 5
                                and self.rotating_angle_history[-1][0]
                                - self.rotating_angle_history[0][0] >= 0.12
                            )
                        )
                        y_ok = (
                            not self.rotating_use_y
                            or self.rotating_y_low <= predicted_y <= self.rotating_y_high
                        )
                        stable_required = (
                            self.rotating_stable_frames if self.use_sim_time else 2
                        )
                        x_confirm = abs(predicted_x - ROTATING_X_AIM) <= confirm_tolerance
                        if self.use_sim_time:
                            x_fire = abs(predicted_x - ROTATING_X_AIM) <= fire_tolerance
                        elif (
                            source == "fit"
                            and observation.get("hub_y") is not None
                            and abs(observation["hub_y"]) < 0.15 * observation.get("scale", 1.0)
                        ):
                            x_fire = abs(predicted_x - ROTATING_X_AIM) <= 0.015 and (
                                abs(predicted_y) <= 0.003
                                or (
                                    prev_pred_y is not None
                                    and prev_pred_y * predicted_y <= 0.0
                                    and abs(predicted_y) <= 0.010
                                )
                            )
                        else:
                            x_fire = y_ok and (
                                abs(predicted_x - ROTATING_X_AIM) <= 0.002
                                or (
                                    prev_pred_x is not None
                                    and (prev_pred_x - ROTATING_X_AIM) * (predicted_x - ROTATING_X_AIM) <= 0.0
                                    and abs(predicted_x - ROTATING_X_AIM) <= 0.008
                                )
                            )
                        if not angle_history_ready:
                            prev_pred_x = None
                            prev_pred_y = None
                        if x_confirm and y_ok and angle_history_ready:
                            if stamp_ns != last_stamp:
                                stable += 1
                                last_stamp = stamp_ns
                                prev_pred_x = predicted_x
                                prev_pred_y = predicted_y
                            stable_required = (
                                self.rotating_stable_frames if self.use_sim_time else 2
                            )
                            if stable >= stable_required and x_fire:
                                if not self._robot_is_stopped():
                                    stable = 0
                                    last_stamp = stamp_ns
                                    self._publish_stop()
                                    self._spin_once(0.05 if self.use_sim_time else 0.015)
                                    continue
                                self.get_logger().info(
                                    "RESULT stage=target_aim target=rotating target_id={} status=SUCCEEDED "
                                    "source={} camera_angle_deg={} angular_velocity_rad_s={} "
                                    "predicted_x_m={:.4f} predicted_y_m={:.4f} lead_ms={:.1f} "
                                    "frames={} sim_sec={:.3f}".format(
                                        target_id, source,
                                        "UNAVAILABLE" if observation["angle"] is None else "{:.2f}".format(math.degrees(observation["angle"])),
                                        "UNAVAILABLE" if angular_velocity is None else "{:.5f}".format(angular_velocity),
                                        predicted_x, predicted_y, lead * 1000.0,
                                        stable, self._elapsed_sim(started),
                                    )
                                )
                                return True
                        else:
                            stable = 0
                            if stamp_ns != last_stamp:
                                last_stamp = stamp_ns
                                if angle_history_ready:
                                    prev_pred_x = predicted_x
                                    prev_pred_y = predicted_y
                        if stamp_ns != last_logged_stamp:
                            angle_text = "UNAVAILABLE" if observation["angle"] is None else "{:.2f}".format(math.degrees(observation["angle"]))
                            self.get_logger().info(
                                "AIM rotating id={} source={} visible_codes={} camera_angle_deg={} "
                                "x={:.4f} y={:.4f} {} pred_x={:.4f} pred_y={:.4f} "
                                "lead_ms={:.1f} stable={}/{}".format(
                                    target_id, source, observation["visible_count"], angle_text,
                                    observation["x"], observation["y"], velocity_text,
                                    predicted_x, predicted_y, lead * 1000.0,
                                    stable, stable_required,
                                )
                            )
                            last_logged_stamp = stamp_ns
                    else:
                        stable = 0
                else:
                    stable = 0
                    last_stamp = None
            else:
                stable = 0
                last_stamp = None
                prev_pred_x = None
                prev_pred_y = None
                if lost_since is None:
                    lost_since = time.monotonic()
                if time.monotonic() - lost_since >= VISION_LOST_TIMEOUT_SEC:
                    self._publish_stop()
                    self.get_logger().info(
                        "RESULT stage=target_aim target=rotating target_id={} status=VISION_LOST sim_sec={:.3f}".format(
                            target_id, self._elapsed_sim(started)
                        )
                    )
                    return None
            self.cmd_vel_pub.publish(command)
            self._spin_once(0.05 if self.use_sim_time else 0.015)
        self._publish_stop()
        if rclpy.ok():
            self.get_logger().info(
                "RESULT stage=target_aim target=rotating target_id={} status=TIMEOUT sim_sec={:.3f}".format(
                    target_id, self._elapsed_sim(started)
                )
            )
            return None
        return False
    def _wait_moving_window(self, target_id):
        started = self.get_clock().now()
        stable = 0
        last_stamp = None
        last_logged_stamp = None
        lost_since = time.monotonic()
        prev_predicted = None
        deadline = time.monotonic() + max(self.vision_timeout_sec, 18.0)
        while rclpy.ok() and (self.use_sim_time or time.monotonic() < deadline):
            sample = self.latest_moving_center
            command = Twist()
            if sample is not None:
                stamp, lateral, _vertical, distance = sample
                stamp_ns = int(stamp * 1e9)
                age_ns = self.get_clock().now().nanoseconds - stamp_ns
                if 0 <= age_ns <= 500_000_000:
                    lost_since = None
                    history = self.moving_center_history
                    if len(history) >= self.moving_min_samples:
                        velocity_x, _velocity_y = self._recent_robust_velocity(history)
                        if not self.use_sim_time and abs(velocity_x) > 0.8:
                            stable = 0
                            last_stamp = stamp_ns
                            prev_predicted = None
                            self._publish_stop()
                            self._spin_once(0.015)
                            continue
                        flight_time = self._flight_time(distance)
                        lead = max(0.0, age_ns / 1e9 + flight_time + self.moving_fire_lead)
                        predicted = lateral + velocity_x * lead
                        in_confirm_window = abs(predicted - MOVING_AIM) <= MOVING_CONFIRM_TOLERANCE
                        if self.use_sim_time:
                            in_fire_window = abs(predicted - MOVING_AIM) <= MOVING_AIM_TOLERANCE
                        else:
                            in_fire_window = abs(predicted - MOVING_AIM) <= 0.004 or (
                                prev_predicted is not None
                                and (prev_predicted - MOVING_AIM) * (predicted - MOVING_AIM) <= 0.0
                                and abs(predicted - MOVING_AIM) <= 0.010
                            )
                        if in_confirm_window:
                            if stamp_ns != last_stamp:
                                stable += 1
                                last_stamp = stamp_ns
                                prev_predicted = predicted
                            if stable >= self.moving_stable_frames and in_fire_window:
                                if not self._robot_is_stopped():
                                    stable = 0
                                    last_stamp = stamp_ns
                                    self._publish_stop()
                                    self._spin_once(0.05 if self.use_sim_time else 0.015)
                                    continue
                                self.get_logger().info(
                                    "RESULT stage=target_aim target=moving target_id={} status=SUCCEEDED "
                                    "center_x_m={:.4f} velocity_mps={:.3f} visible_ids={} lead_ms={:.1f} "
                                    "frames={} sim_sec={:.3f}".format(
                                        target_id, predicted, velocity_x,
                                        self.latest_moving_visible_ids, lead * 1000.0,
                                        stable, self._elapsed_sim(started),
                                    )
                                )
                                return True
                        else:
                            stable = 0
                            if stamp_ns != last_stamp:
                                last_stamp = stamp_ns
                                prev_predicted = predicted
                        if stamp_ns != last_logged_stamp:
                            self.get_logger().info(
                                "AIM moving center_x={:.4f} vx={:.3f} predicted_x={:.4f} "
                                "visible_ids={} lead_ms={:.1f} stable={}/{}".format(
                                    lateral, velocity_x, predicted,
                                    self.latest_moving_visible_ids, lead * 1000.0,
                                    stable, self.moving_stable_frames,
                                )
                            )
                            last_logged_stamp = stamp_ns
                else:
                    stable = 0
                    last_stamp = None
                    prev_predicted = None
            else:
                stable = 0
                last_stamp = None
                prev_predicted = None
            if lost_since is None and (
                sample is None
                or self.latest_moving_center_wall is None
                or time.monotonic() - self.latest_moving_center_wall > 0.5
            ):
                lost_since = time.monotonic()
            if lost_since is not None and time.monotonic() - lost_since >= VISION_LOST_TIMEOUT_SEC:
                self._publish_stop()
                self.get_logger().info(
                    "RESULT stage=target_aim target=moving target_id={} status=VISION_LOST sim_sec={:.3f}".format(
                        target_id, self._elapsed_sim(started)
                    )
                )
                return None
            self.cmd_vel_pub.publish(command)
            self._spin_once(0.05 if self.use_sim_time else 0.015)
        self._publish_stop()
        if rclpy.ok():
            self.get_logger().info(
                "RESULT stage=target_aim target=moving target_id={} status=TIMEOUT sim_sec={:.3f}".format(
                    target_id, self._elapsed_sim(started)
                )
            )
            return None
        return False
    def _play_mp3(self, path, block=True):
        if not block:
            self._async_audio_thread = threading.Thread(
                target=self._play_mp3_sequence,
                args=([path],),
                daemon=True,
            )
            self._async_audio_thread.start()
            return True
        return self._play_mp3_sequence([path])

    def _play_mp3_sequence(self, paths):
        async_thread = self._async_audio_thread
        if (
            async_thread is not None
            and async_thread.is_alive()
            and async_thread is not threading.current_thread()
        ):
            async_thread.join(timeout=8.5)
        self._stop_audio_process()
        valid_paths = []
        for raw_path in paths:
            path = Path(raw_path)
            if not path.is_file():
                self.get_logger().warning("Audio file missing; continuing: {}".format(path))
                continue
            valid_paths.append(path)
        if not valid_paths:
            return False

        if not self.use_sim_time:
            host_audio_dir = os.environ.get("HOST_AUDIO_DIR", "").strip()
            if host_audio_dir:
                req_fifo = Path(host_audio_dir) / "req.fifo"
                ack_fifo = Path(host_audio_dir) / "ack.fifo"
                try:
                    bridge_ready = (
                        stat.S_ISFIFO(req_fifo.stat().st_mode)
                        and stat.S_ISFIFO(ack_fifo.stat().st_mode)
                    )
                except OSError:
                    bridge_ready = False

                if bridge_ready:
                    req_fd = None
                    ack_fd = None
                    request_deadline = time.monotonic() + 8.0
                    try:
                        ack_fd = os.open(str(ack_fifo), os.O_RDONLY | os.O_NONBLOCK)
                        req_fd = os.open(str(req_fifo), os.O_WRONLY | os.O_NONBLOCK)
                        while select.select([ack_fd], [], [], 0)[0]:
                            if not os.read(ack_fd, 4096):
                                break

                        mp3_root = self.mp3_dir.resolve()
                        rel_paths = []
                        for path in valid_paths:
                            rel_path = path.resolve().relative_to(mp3_root).as_posix()
                            if (
                                not rel_path
                                or rel_path.startswith("/")
                                or ".." in rel_path
                                or "|" in rel_path
                            ):
                                raise ValueError("invalid host audio path")
                            rel_paths.append(rel_path)

                        request = ("|".join(rel_paths) + "\n").encode("utf-8")
                        offset = 0
                        while offset < len(request):
                            remaining = request_deadline - time.monotonic()
                            if remaining <= 0:
                                self.get_logger().warning(
                                    "Host audio bridge write timed out for {}".format(
                                        ", ".join(path.name for path in valid_paths)
                                    )
                                )
                                return False
                            _readable, writable, _errors = select.select(
                                [], [req_fd], [req_fd], remaining
                            )
                            if not writable:
                                self.get_logger().warning(
                                    "Host audio bridge write timed out for {}".format(
                                        ", ".join(path.name for path in valid_paths)
                                    )
                                )
                                return False
                            offset += os.write(req_fd, request[offset:])

                        ack_deadline = time.monotonic() + 8.0
                        ack_data = bytearray()
                        while True:
                            remaining = ack_deadline - time.monotonic()
                            if remaining <= 0:
                                self.get_logger().warning(
                                    "Host audio bridge timed out for {}".format(
                                        ", ".join(path.name for path in valid_paths)
                                    )
                                )
                                return False
                            readable, _writable, _errors = select.select(
                                [ack_fd], [], [], remaining
                            )
                            if not readable:
                                self.get_logger().warning(
                                    "Host audio bridge timed out for {}".format(
                                        ", ".join(path.name for path in valid_paths)
                                    )
                                )
                                return False
                            chunk = os.read(ack_fd, 4096)
                            if chunk:
                                ack_data.extend(chunk)
                                if b"\n" in ack_data:
                                    rc = int(ack_data.split(b"\n", 1)[0].strip())
                                    if rc != 0:
                                        self.get_logger().warning(
                                            "Host audio bridge exited with code {} for {}".format(
                                                rc, ", ".join(path.name for path in valid_paths)
                                            )
                                        )
                                        return False
                                    return True
                    except (OSError, ValueError) as exc:
                        self.get_logger().warning(
                            "Host audio bridge unavailable; using local playback: {}".format(exc)
                        )
                    finally:
                        if req_fd is not None:
                            os.close(req_fd)
                        if ack_fd is not None:
                            os.close(ack_fd)

        ffmpeg_bin = shutil.which("ffmpeg") if not self.use_sim_time else None
        if ffmpeg_bin and Path("/dev/snd").is_dir():
            alsa_dev = os.environ.get("AUDIO_ALSA_DEVICE", "").strip() or "plughw:0,0"
            tempo = float(os.environ.get("AUDIO_TEMPO", "1.0") or "1.0")
            filter_tail = f"atempo={tempo:.2f}"
            command = [ffmpeg_bin, "-hide_banner", "-loglevel", "error"]
            if len(valid_paths) == 1:
                command.extend(
                    ["-i", str(valid_paths[0]), "-af", filter_tail, "-f", "alsa", alsa_dev]
                )
            else:
                for path in valid_paths:
                    command.extend(["-i", str(path)])
                n = len(valid_paths)
                filter_graph = (
                    "".join(f"[{index}:a]" for index in range(n))
                    + f"concat=n={n}:v=0:a=1,{filter_tail}[out]"
                )
                command.extend(
                    ["-filter_complex", filter_graph, "-map", "[out]", "-f", "alsa", alsa_dev]
                )
        else:
            player = shutil.which("mplayer")
            if player:
                command = [player, "-nolirc", "-really-quiet", *(str(p) for p in valid_paths)]
            else:
                player = shutil.which("ffplay")
                if not player:
                    self.get_logger().warning(
                        "Neither mplayer nor ffplay is installed; skipping {}".format(
                            ", ".join(p.name for p in valid_paths)
                        )
                    )
                    return False
                if len(valid_paths) == 1:
                    command = [
                        player,
                        "-hide_banner",
                        "-loglevel",
                        "error",
                        "-nodisp",
                        "-autoexit",
                        str(valid_paths[0]),
                    ]
                else:
                    command = [
                        "sh",
                        "-c",
                        'player="$1"; shift; for f in "$@"; do "$player" -hide_banner -loglevel error -nodisp -autoexit "$f"; done',
                        "_",
                        player,
                        *(str(p) for p in valid_paths),
                    ]

        try:
            self.audio_process = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
        except OSError as exc:
            self.get_logger().warning("Audio playback unavailable; continuing: {}".format(exc))
            return False
        if not self.use_sim_time:
            try:
                rc = self.audio_process.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                self.get_logger().error("Audio playback exceeded 8.0 s")
                self._stop_audio_process()
                return False
            if rc != 0:
                self.get_logger().warning(
                    "Audio player exited with code {} for {}".format(
                        rc, ", ".join(str(path.name) for path in valid_paths)
                    )
                )
            self.audio_process = None
        return True

    def _stop_audio_process(self):
        process = self.audio_process
        self.audio_process = None
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except OSError:
            process.terminate()
        try:
            process.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except OSError:
                process.kill()
            process.wait()

    def destroy_node(self):
        async_thread = self._async_audio_thread
        if (
            async_thread is not None
            and async_thread.is_alive()
            and async_thread is not threading.current_thread()
        ):
            async_thread.join(timeout=1.0)
        self._stop_audio_process()
        return super().destroy_node()

    def _resolve_target_audio(self, kind, target_id):
        self.get_logger().info("Target identified: {} {}".format(kind, target_id))
        candidates = (
            self.mp3_dir / ("spin" if kind == "rotating" else "move") / "{}.mp3".format(target_id),
            self.mp3_dir / "ar{}.mp3".format(target_id),
            self.mp3_dir / "{:02d}.mp3".format(target_id),
        )
        audio = next((candidate for candidate in candidates if candidate.is_file()), None)
        if audio is None:
            self.get_logger().warning("No target audio found for {}".format(target_id))
        return audio

    def _announce_target(self, kind, target_id):
        audio = self._resolve_target_audio(kind, target_id)
        if audio is not None:
            self._play_mp3(audio)

    def _announce_targets(self, *targets):
        audios = [
            audio
            for kind, target_id in targets
            for audio in (self._resolve_target_audio(kind, target_id),)
            if audio is not None
        ]
        if audios:
            self._play_mp3_sequence(audios)

    def _wait_for_nav_server(self, timeout_sec=120.0):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if (
                self.nav_client.wait_for_server(timeout_sec=0.2)
                and self.nav_through_client.wait_for_server(timeout_sec=0.2)
                and self.nav_state_client.service_is_ready()
            ):
                future = self.nav_state_client.call_async(GetState.Request())
                while rclpy.ok() and not future.done() and time.monotonic() < deadline:
                    self._spin_once(0.1)
                if future.done() and future.result() is not None and future.result().current_state.label == "active":
                    return True
            self._spin_once(1.0)
        self.get_logger().error("Nav2 /navigate_to_pose action server is unavailable")
        return False

    def _field_pose(self, x, y, yaw_deg):
        cosine = math.cos(self.field_origin_offset_yaw)
        sine = math.sin(self.field_origin_offset_yaw)
        return (
            cosine * float(x) - sine * float(y) + self.field_origin_offset_x,
            sine * float(x) + cosine * float(y) + self.field_origin_offset_y,
            float(yaw_deg) + math.degrees(self.field_origin_offset_yaw),
        )

    def _make_pose(self, x, y, yaw_deg, stamp):
        x, y, yaw_deg = self._field_pose(x, y, yaw_deg)
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = stamp
        pose.pose.position.x = x
        pose.pose.position.y = y
        half_yaw = math.radians(yaw_deg) * 0.5
        pose.pose.orientation.z = math.sin(half_yaw)
        pose.pose.orientation.w = math.cos(half_yaw)
        return pose

    def _make_goal(self, x, y, yaw_deg, stamp):
        goal = NavigateToPose.Goal()
        goal.pose = self._make_pose(x, y, yaw_deg, stamp)
        return goal

    def _follow_omni_waypoints(self, name, waypoints):
        waypoints = [self._field_pose(x, y, yaw) for x, y, yaw in waypoints]
        if not waypoints:
            self.get_logger().error("Cannot follow an empty route ({})".format(name))
            return False

        initial_pose = self._lookup_pose(timeout_sec=1.0)
        if initial_pose is None:
            return False
        points = [(initial_pose[0], initial_pose[1])]
        for x, y, _yaw in waypoints:
            if math.hypot(x - points[-1][0], y - points[-1][1]) > 1e-4:
                points.append((x, y))

        # Replace each polyline vertex with a tangent circular fillet, limiting
        # its tangent length so adjacent corners can never overlap on one edge.
        edges = []
        for start, end in zip(points, points[1:]):
            dx = end[0] - start[0]
            dy = end[1] - start[1]
            length = math.hypot(dx, dy)
            edges.append((dx / length, dy / length, length))
        corners = {}
        for index in range(1, len(points) - 1):
            in_x, in_y, in_length = edges[index - 1]
            out_x, out_y, out_length = edges[index]
            cross = in_x * out_y - in_y * out_x
            dot = max(-1.0, min(1.0, in_x * out_x + in_y * out_y))
            turn = math.atan2(cross, dot)
            if abs(turn) < math.radians(12.0) or abs(abs(turn) - math.pi) < 1e-4:
                continue
            tangent = min(0.22 * math.tan(abs(turn) * 0.5), 0.45 * in_length, 0.45 * out_length)
            radius = tangent / math.tan(abs(turn) * 0.5)
            vertex_x, vertex_y = points[index]
            entry = (vertex_x - in_x * tangent, vertex_y - in_y * tangent)
            exit_point = (vertex_x + out_x * tangent, vertex_y + out_y * tangent)
            side = 1.0 if turn > 0.0 else -1.0
            center = (entry[0] - side * in_y * radius, entry[1] + side * in_x * radius)
            corners[index] = (entry, exit_point, center, side, radius, turn)

        primitives = []
        cursor = points[0]
        for index in range(1, len(points) - 1):
            corner = corners.get(index)
            if corner is None:
                continue
            entry, exit_point, center, side, radius, turn = corner
            line_length = math.hypot(entry[0] - cursor[0], entry[1] - cursor[1])
            if line_length > 1e-8:
                primitives.append(("line", cursor, entry, line_length, 0.0))
            arc_length = radius * abs(turn)
            primitives.append(("arc", entry, exit_point, arc_length, 0.0, center, side, radius, turn))
            cursor = exit_point
        final_point = points[-1]
        line_length = math.hypot(final_point[0] - cursor[0], final_point[1] - cursor[1])
        if line_length > 1e-8:
            primitives.append(("line", cursor, final_point, line_length, 0.0))

        sample_spacing = 0.02
        path = []
        distance = 0.0
        for primitive in primitives:
            kind, start, end, length = primitive[:4]
            count = max(1, int(math.ceil(length / sample_spacing)))
            if kind == "line":
                tangent_yaw = math.atan2(end[1] - start[1], end[0] - start[0])
                for sample in range(1 if path else 0, count + 1):
                    fraction = sample / count
                    path.append((
                        start[0] + (end[0] - start[0]) * fraction,
                        start[1] + (end[1] - start[1]) * fraction,
                        tangent_yaw,
                        distance + length * fraction,
                        False,
                    ))
            else:
                _kind, start, end, length, _unused, center, side, radius, turn = primitive
                start_angle = math.atan2(start[1] - center[1], start[0] - center[0])
                for sample in range(1 if path else 0, count + 1):
                    fraction = sample / count
                    angle = start_angle + turn * fraction
                    path.append((
                        center[0] + radius * math.cos(angle),
                        center[1] + radius * math.sin(angle),
                        angle + side * math.pi * 0.5,
                        distance + length * fraction,
                        True,
                    ))
            distance += length

        goal_x, goal_y, goal_yaw = waypoints[-1]
        target_yaw = math.radians(goal_yaw)
        if not path:
            path = [(goal_x, goal_y, target_yaw, 0.0, False)]
        else:
            path[-1] = (goal_x, goal_y, target_yaw, distance, path[-1][4])
        total_length = distance
        initial_yaw = initial_pose[2]
        yaw_delta = self._wrap_angle(target_yaw - initial_yaw)
        for index, sample in enumerate(path):
            ratio = sample[3] / total_length if total_length > 1e-8 else 1.0
            ratio = max(0.0, min(1.0, ratio))
            blend = ratio * ratio * (3.0 - 2.0 * ratio)
            path[index] = (
                sample[0],
                sample[1],
                self._wrap_angle(initial_yaw + yaw_delta * blend),
                sample[3],
                sample[4],
            )
        path_distances = [sample[3] for sample in path]

        acceleration = 0.8
        speed_limits = [self.omni_corner_speed if sample[4] else self.omni_cruise_speed for sample in path]
        reference_speeds = list(speed_limits)
        if reference_speeds:
            reference_speeds[0] = 0.0
            reference_speeds[-1] = 0.0
            for index in range(1, len(path)):
                ds = path_distances[index] - path_distances[index - 1]
                reference_speeds[index] = min(
                    reference_speeds[index],
                    math.sqrt(reference_speeds[index - 1] ** 2 + 2.0 * acceleration * ds),
                )
            for index in range(len(path) - 2, -1, -1):
                ds = path_distances[index + 1] - path_distances[index]
                reference_speeds[index] = min(
                    reference_speeds[index],
                    math.sqrt(reference_speeds[index + 1] ** 2 + 2.0 * acceleration * ds),
                )

        def nearest_index(x, y, previous):
            first = max(0, previous - 2)
            last = min(len(path), previous + int(math.ceil(0.50 / sample_spacing)) + 1)
            return min(
                range(first, max(first + 1, last)),
                key=lambda index: (path[index][0] - x) ** 2 + (path[index][1] - y) ** 2,
            )

        def lookahead_index(index, lookahead):
            wanted = min(total_length, path_distances[index] + lookahead)
            for candidate in range(index, len(path)):
                if path_distances[candidate] >= wanted:
                    return candidate
            return len(path) - 1

        started = self.get_clock().now()
        deadline = time.monotonic() + self.navigation_timeout_sec
        path_index = 0
        next_tick = time.monotonic()
        lookahead = 0.18
        kp_yaw = 1.8
        alpha = 0.35
        previous_command = [0.0, 0.0, 0.0]
        tf_lost_since = None

        while rclpy.ok() and time.monotonic() < deadline:
            try:
                transform = self.tf_buffer.lookup_transform(
                    "map", "base_footprint", Time(), timeout=Duration(seconds=0.0)
                )
            except TransformException:
                self._publish_stop()
                if tf_lost_since is None:
                    tf_lost_since = time.monotonic()
                if time.monotonic() - tf_lost_since <= 0.30:
                    self._spin_once(0.02)
                    continue
                self.get_logger().error(
                    "RESULT stage={} status=TF_LOST sim_sec={:.3f}".format(
                        name, self._elapsed_sim(started)
                    )
                )
                return False
            tf_lost_since = None

            position = transform.transform.translation
            orientation = transform.transform.rotation
            x = position.x
            y = position.y
            yaw = math.atan2(
                2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
                1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z),
            )
            goal_dx = goal_x - x
            goal_dy = goal_y - y
            goal_distance = math.hypot(goal_dx, goal_dy)
            yaw_error = self._wrap_angle(target_yaw - yaw)
            if goal_distance < 0.035 and abs(yaw_error) < math.radians(2.0):
                self._publish_stop()
                if not self._settle_robot(name):
                    self.get_logger().error(
                        "RESULT stage={} status=SETTLE_TIMEOUT sim_sec={:.3f}".format(
                            name, self._elapsed_sim(started)
                        )
                    )
                    return False
                self.get_logger().info(
                    "RESULT stage={} status=SUCCEEDED sim_sec={:.3f} waypoints={}".format(
                        name, self._elapsed_sim(started), len(waypoints)
                    )
                )
                return True

            nearest = nearest_index(x, y, path_index)
            if path_index == 0 and len(path) > 1:
                nearest = max(1, nearest)
            if len(path) > 1:
                nearest = min(nearest, len(path) - 2)
                path_index = min(path_index, len(path) - 2)
            path_index = max(path_index, nearest)
            target_index = lookahead_index(path_index, lookahead)
            ahead_x, ahead_y, ahead_yaw, _ahead_s, _ahead_arc = path[target_index]
            guide_x = ahead_x - x
            guide_y = ahead_y - y
            guide_length = math.hypot(guide_x, guide_y)
            speed = reference_speeds[path_index]
            if guide_length > 1e-6:
                world_vx = speed * guide_x / guide_length
                world_vy = speed * guide_y / guide_length
            else:
                world_vx = world_vy = 0.0

            desired_yaw = ahead_yaw
            command = Twist()
            command.linear.x = math.cos(yaw) * world_vx + math.sin(yaw) * world_vy
            command.linear.y = -math.sin(yaw) * world_vx + math.cos(yaw) * world_vy
            command.angular.z = self._clamp(
                kp_yaw * self._wrap_angle(desired_yaw - yaw), -1.2, 1.2
            )
            values = (command.linear.x, command.linear.y, command.angular.z)
            smoothed = [
                previous + alpha * (target - previous)
                for previous, target in zip(previous_command, values)
            ]
            previous_command = smoothed
            command.linear.x, command.linear.y, command.angular.z = smoothed
            self.cmd_vel_pub.publish(command)

            next_tick += 0.04
            while rclpy.ok() and time.monotonic() < next_tick:
                remaining = next_tick - time.monotonic()
                if remaining > 0.0:
                    self._spin_once(min(0.005, remaining))
            if time.monotonic() > next_tick + 0.04:
                next_tick = time.monotonic()

        self._publish_stop()
        pose = self._lookup_pose(timeout_sec=0.2)
        self.get_logger().error(
            "RESULT stage={} status=TIMEOUT sim_sec={:.3f} center_error_cm={} yaw_error_deg={}".format(
                name,
                self._elapsed_sim(started),
                "{:.2f}".format(math.hypot(goal_x - pose[0], goal_y - pose[1]) * 100.0)
                if pose is not None else "unavailable",
                "{:.2f}".format(math.degrees(abs(self._wrap_angle(target_yaw - pose[2]))))
                if pose is not None else "unavailable",
            )
        )
        return False

    def _navigate_route(
        self,
        name,
        waypoints,
        nav2_poses=None,
        handoff_pose=None,
        handoff_radius=None,
        timeout_sec=None,
    ):
        if self.fast_omni_executor:
            return self._follow_omni_waypoints(name, waypoints)
        return self._navigate_through_poses(
            name,
            waypoints if nav2_poses is None else nav2_poses,
            handoff_pose=handoff_pose,
            handoff_radius=handoff_radius,
            timeout_sec=timeout_sec,
        )

    def _adaptive_corridor_x(self, y_val):
        return float(self.real_waypoints["corridor_x"])

    def _direct_bay_transfer(self, route_name, prev_y, target_x, target_y, target_yaw_deg):
        exit_x = self._adaptive_corridor_x(prev_y)
        enter_x = self._adaptive_corridor_x(target_y)
        pose = self._lookup_pose(timeout_sec=0.1)
        if pose is None:
            return False
        if target_x >= exit_x:
            if pose[0] > exit_x + 0.08:
                return False
        elif pose[0] < exit_x - 0.08:
            return False
        corridor_max_x = enter_x + 0.010
        if target_x >= exit_x and self.virtual_baffles:
            route_y_low = min(prev_y, target_y) - 0.15
            route_y_high = max(prev_y, target_y) + 0.15
            route_baffles = [
                segment for segment in self.virtual_baffles
                if max(segment[0][1], segment[1][1]) >= route_y_low
                and min(segment[0][1], segment[1][1]) <= route_y_high
            ]
            if route_baffles:
                baffle_min_x = min(
                    point[0] for segment in route_baffles for point in segment
                )
                safe_x = baffle_min_x - 0.215 - 0.06
                if pose[0] > safe_x or enter_x > safe_x:
                    return False
                corridor_max_x = min(corridor_max_x, safe_x)
        corridor_distance = math.hypot(enter_x - pose[0], target_y - pose[1])
        corridor_speed = min(self.direct_bay_speed, 0.45)
        corridor_timeout = max(
            10.0,
            corridor_distance / max(0.2, corridor_speed) * 2.5 + 2.0,
        )
        if not self._trim_pose(
            route_name + "_corridor", enter_x, target_y, target_yaw_deg,
            position_tolerance=0.010, yaw_tolerance_deg=1.0,
            timeout_sec=corridor_timeout, settle=True,
            max_linear_speed=corridor_speed,
            hold_x=True,
            x_range=(enter_x - 0.010, corridor_max_x),
            line_start=(exit_x, prev_y),
        ):
            self._publish_stop()
            return False
        self._publish_stop()
        pose = self._lookup_pose(timeout_sec=0.1)
        if pose is None:
            return False
        enter_distance = math.hypot(target_x - pose[0], target_y - pose[1])
        enter_timeout = max(
            10.0,
            enter_distance / max(0.2, self.direct_bay_speed) * 2.5 + 2.0,
        )
        if not self._trim_pose(
            route_name + "_enter", target_x, target_y, target_yaw_deg,
            position_tolerance=0.010,
            yaw_tolerance_deg=1.0,
            timeout_sec=enter_timeout, settle=True,
            max_linear_speed=self.direct_bay_speed,
        ):
            self._publish_stop()
            return False
        self._publish_stop()
        return True

    def _engage_target_real(self, kind, target_id, aim_only=False):
        now = time.monotonic()
        self.aim_core.reset_tracking_history()
        self.aim_core.start_session(
            kind, target_id, now,
            skip_moving_align=self.skip_moving_center_align,
        )
        self.aim_core.config.rotating_y_low = self.rotating_y_low
        self.aim_core.config.rotating_y_high = self.rotating_y_high
        self.aim_core.config.rotating_use_y = self.rotating_use_y
        self.aim_core.config.lateral_tolerance = self.vision_lateral_tolerance
        last_logged_stamp = None
        last_cmd_wall = 0.0
        last_cmd_vy = None
        while rclpy.ok():
            now_loop = time.monotonic()
            decision = self.aim_core.step(
                now_loop, self.get_clock().now().nanoseconds
            )
            if decision.should_fire:
                self.get_logger().info(
                    "RESULT stage=target_aim target={} target_id={} status=SUCCEEDED".format(
                        kind, target_id
                    )
                )
                self.aim_core.stop_session()
                self._publish_stop()
                return True
            if aim_only and self.aim_core.phase == "waiting_window":
                self.aim_core.stop_session()
                self._publish_stop()
                return True
            if decision.done:
                self.get_logger().info(
                    "RESULT stage=target_aim target={} target_id={} status={}".format(
                        kind, target_id, decision.status
                    )
                )
                self.aim_core.stop_session()
                self._publish_stop()
                if decision.status == "CENTERED":
                    return True
                if decision.status in ("TARGET_LOST", "TIMEOUT", "ODOM_TRAVEL_LIMIT"):
                    return None
                return False
            if (
                last_cmd_vy is None
                or abs(decision.cmd_vy - last_cmd_vy) > 1e-4
                or now_loop - last_cmd_wall >= 0.015
            ):
                command = Twist()
                command.linear.y = decision.cmd_vy
                self.cmd_vel_pub.publish(command)
                last_cmd_wall = now_loop
                last_cmd_vy = decision.cmd_vy
            if self.aim_core.last_stamp != last_logged_stamp and decision.status in ("ALIGNING", "WAITING_WINDOW", "FIRE_WINDOW"):
                self.get_logger().info(
                    "AIM kind={} target={} status={} pred_x={:.4f} pred_y={:.4f} lead_ms={:.1f}".format(
                        kind, target_id, decision.status, decision.pred_x,
                        decision.pred_y, decision.lead_ms,
                    )
                )
                last_logged_stamp = self.aim_core.last_stamp
            self._spin_once(0.015)
        self.aim_core.stop_session()
        self._publish_stop()
        return False

    def _navigate_through_poses(
        self,
        name,
        poses,
        handoff_pose=None,
        handoff_radius=None,
        timeout_sec=None,
    ):
        goal = NavigateThroughPoses.Goal()
        stamp = self.get_clock().now().to_msg()
        goal.poses = [
            self._make_pose(x, y, yaw_deg, stamp)
            for x, y, yaw_deg in poses
        ]
        started = self.get_clock().now()
        self.get_logger().info(
            "Navigate through stage={} poses={}".format(name, poses)
        )

        response = self._wait_future(
            self.nav_through_client.send_goal_async(goal),
            15.0,
            "Nav2 through-poses acceptance ({})".format(name),
        )
        if response is None or not response.accepted:
            self._publish_stop()
            self.get_logger().error("Nav2 rejected through-poses stage {}".format(name))
            return False

        self.current_goal_handle = response
        result_future = response.get_result_async()
        result_label = "Nav2 through-poses result ({})".format(name)
        use_polling = (
            (handoff_pose is not None and handoff_radius is not None)
            or timeout_sec is not None
        )
        if use_polling:
            deadline = time.monotonic() + (
                self.navigation_timeout_sec if timeout_sec is None else timeout_sec
            )
            handoff_started = False
            while rclpy.ok() and not result_future.done():
                if handoff_pose is not None and handoff_radius is not None:
                    pose = self._lookup_pose(timeout_sec=0.05)
                    if pose is not None:
                        dist = math.hypot(
                            pose[0] - float(handoff_pose[0]),
                            pose[1] - float(handoff_pose[1]),
                        )
                        if dist <= handoff_radius:
                            cancel_future = response.cancel_goal_async()
                            self._wait_future(
                                cancel_future,
                                2.0,
                                "cancel Nav2 through-poses handoff ({})".format(name),
                            )
                            self.current_goal_handle = None
                            self._publish_stop()
                            self.get_logger().info(
                                "RESULT stage={} status=HANDOFF sim_sec={:.3f} dist={:.3f}".format(
                                    name, self._elapsed_sim(started), dist
                                )
                            )
                            handoff_started = True
                            break
                if time.monotonic() >= deadline:
                    break
                self._spin_once(0.1)
            if handoff_started:
                return True
            if (
                result_future.done()
                and rclpy.ok()
                and time.monotonic() < deadline
            ):
                result = self._wait_future(result_future, 0.1, result_label)
            else:
                self.current_goal_handle = None
                self._publish_stop()
                cancel_future = response.cancel_goal_async()
                self._wait_future(
                    cancel_future, 2.0, "cancel Nav2 through-poses ({})".format(name)
                )
                self.get_logger().error(
                    "Timed out waiting for {}".format(result_label)
                )
                return False
        else:
            result = self._wait_future(
                result_future,
                self.navigation_timeout_sec,
                result_label,
            )
        self.current_goal_handle = None
        self._publish_stop()
        if result is None:
            cancel = response.cancel_goal_async()
            self._wait_future(cancel, 5.0, "cancel Nav2 through-poses ({})".format(name))
            return False

        elapsed = self._elapsed_sim(started)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                "RESULT stage={} status={} sim_sec={:.3f}".format(
                    name, result.status, elapsed
                )
            )
            return False
        self.get_logger().info(
            "RESULT stage={} status=SUCCEEDED sim_sec={:.3f} poses={}".format(
                name, elapsed, len(poses)
            )
        )
        return True

    def _navigate(self, name, x, y, yaw_deg):
        self._publish_stop()
        if not self._sleep_sim_time(0.2, "pre-navigation stop"):
            return False
        goal = self._make_goal(x, y, yaw_deg, self.get_clock().now().to_msg())
        started = self.get_clock().now()
        self.get_logger().info(
            "Navigate stage={} goal=({:.3f}, {:.3f}, {:.1f}deg)".format(
                name, x, y, yaw_deg
            )
        )

        response = self._wait_future(
            self.nav_client.send_goal_async(goal),
            15.0,
            "Nav2 goal acceptance ({})".format(name),
        )
        if response is None or not response.accepted:
            self._publish_stop()
            self.get_logger().error("Nav2 rejected stage {}".format(name))
            return False

        self.current_goal_handle = response
        result = self._wait_future(
            response.get_result_async(),
            self.navigation_timeout_sec,
            "Nav2 result ({})".format(name),
        )
        self.current_goal_handle = None
        self._publish_stop()
        if result is None:
            cancel = response.cancel_goal_async()
            self._wait_future(cancel, 5.0, "cancel Nav2 goal ({})".format(name))
            return False

        elapsed = self._elapsed_sim(started)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                "RESULT stage={} status={} sim_sec={:.3f}".format(
                    name, result.status, elapsed
                )
            )
            return False
        self.get_logger().info(
            "RESULT stage={} status=SUCCEEDED sim_sec={:.3f}".format(name, elapsed)
        )
        return True

    def _call_clue_service(self):
        max_attempts = 2 if not self.use_sim_time else 3
        for attempt in range(max_attempts):
            result = self._call_clue_service_once()
            if result is not None:
                return result
            if attempt + 1 < max_attempts and rclpy.ok():
                time.sleep(0.25)
        return None

    def _call_clue_service_once(self):
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < deadline:
            if self.clue_client.wait_for_service(timeout_sec=0.2):
                break
            self._spin_once(0.05)
        else:
            self.get_logger().error("/clue_detection service is unavailable")
            return None

        started = self.get_clock().now()
        response = self._wait_future(
            self.clue_client.call_async(Trigger.Request()),
            10.0,
            "/clue_detection response",
        )
        if response is None or not response.success:
            message = "<no response>" if response is None else str(response.message)
            self.get_logger().error(
                "/clue_detection returned failure: {}".format(message)
            )
            self.last_clue_failure_math_id = None
            self.last_clue_failure_fruit_id = None
            math_match = re.search(r"\bmath\s*=\s*(\d+)\b", message)
            fruit_match = re.search(r"\bfruit\s*=\s*(\d+)\b", message)
            if math_match:
                candidate = int(math_match.group(1))
                if candidate in range(1, 6):
                    self.last_clue_failure_math_id = candidate
            if fruit_match:
                candidate = int(fruit_match.group(1))
                if candidate in range(6, 9):
                    self.last_clue_failure_fruit_id = candidate
            return None

        try:
            rotating_text, moving_text = response.message.split(",")
            rotating_id = int(rotating_text.strip())
            moving_id = int(moving_text.strip())
        except (ValueError, TypeError):
            self.get_logger().error(
                "Invalid clue response; expected rotating,moving IDs: {!r}".format(
                    response.message
                )
            )
            return None
        if rotating_id not in range(1, 6) or moving_id not in range(6, 9):
            self.get_logger().error("Clue IDs are outside the competition ranges")
            return None
        self.get_logger().info(
            "RESULT stage=clue_detection status=SUCCEEDED sim_sec={:.3f} ids={},{}".format(
                self._elapsed_sim(started), rotating_id, moving_id
            )
        )
        return rotating_id, moving_id

    def _lookup_pose(self, timeout_sec=2.0):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            try:
                transform = self.tf_buffer.lookup_transform(
                    "map", "base_footprint", Time(), timeout=Duration(seconds=0.0)
                )
                t = transform.transform.translation
                q = transform.transform.rotation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                return t.x, t.y, yaw
            except TransformException:
                self._spin_once(0.1)
        self.get_logger().error("Could not get TF map -> base_footprint")
        return None

    def _wait_for_start(self):
        if self.start_trigger_file:
            trigger_path = Path(self.start_trigger_file)
            Path(self.start_trigger_file + ".ready").touch()
            self.get_logger().info(
                "Start trigger ready; waiting for {}".format(trigger_path)
            )
            while rclpy.ok():
                if trigger_path.is_file():
                    return True
                self._spin_once(0.02)
            return False
        if self.auto_start:
            self.get_logger().info("auto_start=true; beginning competition")
            return True
        while rclpy.ok():
            try:
                print("输入 1 起跑（q 退出）：", flush=True)
                line = input().strip().lower()
            except EOFError:
                self.get_logger().error("No terminal input available; set auto_start:=true")
                return False
            if line == "1":
                return True
            if line in ("q", "quit", "exit"):
                return False
            self.get_logger().warning("请输入 1 起跑或 q 退出")
        return False

    def run_competition(self):
        if not self._wait_for_sim_time():
            return False
        if not self._wait_for_nav_server():
            return False
        if not self.use_sim_time:
            idle_target = UInt8()
            idle_target.data = 255
            self.sim_target_pub.publish(idle_target)
            self._request_start_nomotion_updates()
        if not self._wait_for_start():
            self.get_logger().warning("Competition not started")
            return False

        if self.use_sim_time:
            clue = GOALS[0][1:]
            clue_route = [(-1.45, 1.35, -90.0), clue]
            clue_nav2 = [(-1.25, 1.35, -90.0), clue]
        else:
            clue = tuple(self.real_waypoints["clue"])
            clue_route = [clue]
            start = tuple(self.real_waypoints.get("start", (0.0, 0.0, 0.0)))
            dy = clue[1] - start[1]
            escape_y = start[1] + (
                math.copysign(min(0.25, abs(dy) * 0.5), dy) if dy != 0.0 else 0.0
            )
            clue_nav2 = (
                [
                    (float(self.real_waypoints["corridor_x"]), escape_y, start[2]),
                    clue,
                ]
                if not self.fast_omni_executor
                else [clue]
            )
            if not self.fast_omni_executor and "start_to_clue" in self.route_via:
                clue_nav2 = [*self.route_via["start_to_clue"], clue]
        if self.use_sim_time:
            # input() blocks the executor; refresh the queued /clock before timing the match.
            self._spin_once(0.1)
        total_started = self.get_clock().now()
        self.get_logger().info("RESULT competition status=STARTED")
        self._play_mp3(self.mp3_dir / "start.mp3", block=False)
        start_to_clue_direct_done = False
        if (
            not self.use_sim_time
            and self.direct_bay_transfer
            and not self.fast_omni_executor
        ):
            start_to_clue_direct_done = True
            for via_pose in self.route_via.get("start_to_clue", []):
                if not self._trim_pose(
                    "start_to_clue_direct_via",
                    *via_pose,
                    position_tolerance=0.08,
                    yaw_tolerance_deg=15.0,
                    settle=False,
                    max_linear_speed=self.direct_bay_speed,
                ):
                    self._publish_stop()
                    start_to_clue_direct_done = False
                    break
            if start_to_clue_direct_done and not self._trim_pose(
                "start_to_clue_direct",
                *clue,
                position_tolerance=self.real_trim_pos_tolerance,
                yaw_tolerance_deg=self.real_trim_yaw_tolerance_deg,
                settle=True,
                max_linear_speed=min(self.direct_bay_speed, 0.45),
            ):
                self._publish_stop()
                start_to_clue_direct_done = False
        if not start_to_clue_direct_done and not self._navigate_route(
            "start_to_clue", clue_route, nav2_poses=clue_nav2
        ):
            self.get_logger().error("Competition aborted before reaching the clue point")
            return False
        if not start_to_clue_direct_done and not self._trim_pose("clue", *clue):
            if self.use_sim_time:
                self.get_logger().error("Competition aborted: precise trim at clue point failed")
                return False
            self.get_logger().warning(
                "Precise trim at clue point failed; checking pose and continuing with clue recognition"
            )
        clue_pose = self._lookup_pose()
        if clue_pose is None:
            self.get_logger().error("Competition aborted: map -> base_footprint TF is unavailable")
            return False
        clue_x, clue_y, _ = self._field_pose(*clue)
        clue_error = math.hypot(clue_x - clue_pose[0], clue_y - clue_pose[1])
        clue_tf_limit = 0.15 if self.use_sim_time else 0.03
        if clue_error > clue_tf_limit:
            if not self.use_sim_time:
                self.get_logger().warning(
                    "Clue pose error {:.3f} m exceeds {:.2f} m; continuing with clue recognition and fallback".format(
                        clue_error, clue_tf_limit
                    )
                )
            else:
                self.get_logger().error(
                    "Competition aborted: clue pose error {:.3f} m exceeds {:.2f} m".format(
                        clue_error, clue_tf_limit
                    )
                )
                return False
        self.get_logger().info(
            "RESULT stage=clue_tf_check status=SUCCEEDED final_error_m={:.3f}".format(
                clue_error
            )
        )

        if not self.mock_clue and not self._align_clue_board():
            if self.use_sim_time:
                return False
            self.get_logger().warning(
                "Clue-board alignment timed out; continuing with clue recognition"
            )

        self._publish_stop()
        settle_started = self.get_clock().now()
        if not self._sleep_sim_time(self.clue_settle, "clue_settle"):
            return False
        self.get_logger().info(
            "RESULT stage=clue_settle status=SUCCEEDED sim_sec={:.3f}".format(
                self._elapsed_sim(settle_started)
            )
        )

        target_ids = self._call_clue_service()
        if target_ids is None:
            if self.use_sim_time:
                self._publish_stop()
                return False
            rotating_id = self.last_clue_failure_math_id or 1
            moving_id = self.last_clue_failure_fruit_id or 6
            self.get_logger().warning(
                "Clue recognition failed; continuing real-car run with rotating_id={}{} and moving_id={}{}".format(
                    rotating_id,
                    " (recognized)" if self.last_clue_failure_math_id else " (default)",
                    moving_id,
                    " (recognized)" if self.last_clue_failure_fruit_id else " (default)",
                )
            )
        else:
            rotating_id, moving_id = target_ids
        self._announce_targets(("rotating", rotating_id), ("moving", moving_id))

        if self.use_sim_time:
            routes = (
                ("ring", -1.10, 0.50, -90.0, 0, None),
                ("rotating", 0.0, 0.50, -90.0, rotating_id, -1.10),
                ("moving", 1.10, 0.50, -90.0, moving_id, 0.0),
            )
            finish_goal = END_APPROACH_GOAL
        else:
            wp = self.real_waypoints
            routes = tuple((name, *wp[name], tid, None) for name, tid in (("ring", 0), ("rotating", rotating_id), ("moving", moving_id)))
            finish_goal = tuple(wp["finish"])

        def pullout_from_bay(station_name, station_y_val, station_yaw_deg):
            if self.use_sim_time or station_name not in ("ring", "rotating"):
                return
            exit_x = self._adaptive_corridor_x(station_y_val)
            pose = self._lookup_pose(timeout_sec=0.1)
            distance = (
                math.hypot(exit_x - pose[0], station_y_val - pose[1])
                if pose is not None else 0.0
            )
            timeout_sec = max(
                6.0,
                distance / max(0.2, self.direct_bay_speed) * 2.5 + 2.0,
            )
            if not self._trim_pose(
                "{}_exit".format(station_name),
                exit_x,
                station_y_val,
                station_yaw_deg,
                position_tolerance=self.real_trim_pos_tolerance,
                yaw_tolerance_deg=self.real_trim_yaw_tolerance_deg,
                timeout_sec=timeout_sec,
                settle=True,
                max_linear_speed=self.direct_bay_speed,
                x_range=None,
            ):
                self.get_logger().warning(
                    "Post-shot pullout failed for {}; stopping before Nav2 continues".format(
                        station_name
                    )
                )
            self._publish_stop()

        def skip_target_shot(target_name, reason):
            if self.use_sim_time or not rclpy.ok():
                return False
            self._publish_stop()
            self.get_logger().warning(
                "RESULT stage=shot_skipped target={} reason={}".format(target_name, reason)
            )
            if entered_bay:
                pullout_from_bay(name, station_y, yaw_deg)
            return True

        shots_sent = 0
        prev_y = None
        for index, (name, x, y, yaw_deg, target_id, entry_x) in enumerate(routes):
            entered_bay = False
            station_y = y if not self.use_sim_time else y + BASE_LINK_OFFSET_X
            target_meta = UInt8()
            target_meta.data = 255 if not self.use_sim_time else int(target_id)
            self.sim_target_pub.publish(target_meta)
            if index == 0:
                route_name = "clue_to_ring"
                fast_waypoints = [(x, station_y, yaw_deg)]
                nav2_poses = [(x, station_y, yaw_deg)]
            else:
                route_name = "ring_to_rotating" if name == "rotating" else "rotating_to_moving"
                if not self.use_sim_time and self.fast_omni_executor:
                    corridor_x = float(self.real_waypoints["corridor_x"])
                    corridor_y = (prev_y + y) * 0.5
                    fast_waypoints = [(corridor_x, corridor_y, yaw_deg), (x, station_y, yaw_deg)]
                    nav2_poses = fast_waypoints
                elif not self.use_sim_time and not self.fast_omni_executor:
                    corridor_x = float(self.real_waypoints["corridor_x"])
                    nav2_poses = [
                        (corridor_x, prev_y, yaw_deg),
                        (corridor_x, station_y, yaw_deg),
                        (x, station_y, yaw_deg),
                    ]
                    fast_waypoints = nav2_poses
                elif name == "rotating":
                    fast_waypoints = [
                        (-1.05, 1.44, -90.0),
                        (0.0, 1.44, -90.0),
                        (0.0, 0.54, -90.0),
                    ]
                    nav2_poses = [
                        (-1.02, CORRIDOR_Y, -90.0),
                        (-0.02, CORRIDOR_Y, -90.0),
                        (x, station_y, yaw_deg),
                    ]
                else:
                    fast_waypoints = [
                        (0.0, 1.44, -90.0),
                        (1.08, 1.44, -90.0),
                        (1.10, 0.54, -90.0),
                    ]
                    nav2_poses = [
                        (0.02, CORRIDOR_Y, -90.0),
                        (1.05, CORRIDOR_Y, -90.0),
                        (x, station_y, yaw_deg),
                    ]
            if (
                not self.use_sim_time
                and not self.fast_omni_executor
                and route_name in self.route_via
            ):
                nav2_poses = [*self.route_via[route_name], (x, station_y, yaw_deg)]
                fast_waypoints = nav2_poses
            direct_transfer_done = False
            if (
                index == 0
                and not self.use_sim_time
                and self.direct_bay_transfer
                and not self.fast_omni_executor
            ):
                direct_transfer_done = self._trim_pose(
                    "clue_to_ring_direct", x, station_y, yaw_deg,
                    position_tolerance=0.010,
                    yaw_tolerance_deg=1.0,
                    timeout_sec=10.0, settle=True,
                    max_linear_speed=self.direct_bay_speed,
                )
                if not direct_transfer_done:
                    self._publish_stop()
            if (
                not self.use_sim_time and self.direct_bay_transfer
                and not self.fast_omni_executor
                and route_name in ("ring_to_rotating", "rotating_to_moving")
            ):
                direct_transfer_done = self._direct_bay_transfer(
                    route_name, prev_y, x, station_y, yaw_deg,
                )
            if not direct_transfer_done and not self._navigate_route(route_name, fast_waypoints, nav2_poses):
                if skip_target_shot(name, "nav_failed"):
                    prev_y = station_y
                    continue
                self.get_logger().error("Competition aborted while navigating {}".format(name))
                return False
            entered_bay = True
            prev_y = station_y
            if not self.use_sim_time:
                target_meta.data = int(target_id)
                self.sim_target_pub.publish(target_meta)
            if not self._task_pose_trim(name, x, y, yaw_deg):
                if skip_target_shot(name, "task_pose_trim_failed"):
                    continue
                self.get_logger().error("Competition aborted while centering at {} station".format(name))
                return False
            if name == "ring":
                if not self.vision_alignment:
                    if skip_target_shot(name, "vision_alignment_disabled"):
                        continue
                    self.get_logger().error("Ring stage requires camera alignment; refusing blind fire")
                    return False
                alignment = (
                    self._engage_target_real("ring", 0, aim_only=True)
                    if not self.use_sim_time else self._align_to_target(0, allow_motion=True)
                )
                if alignment is not True:
                    if not self.allow_ring_blind_fire:
                        if skip_target_shot(name, "ring_visual_alignment_failed"):
                            continue
                        self.get_logger().error("Competition aborted: ring target was not visually aligned")
                        return False
                    self.get_logger().warning(
                        "Ring visual alignment unavailable; allow_ring_blind_fire=true permits the shot"
                    )
                pose = self._lookup_pose()
                if pose is None:
                    if skip_target_shot(name, "ring_pose_unavailable"):
                        continue
                    return False
                expected_x, expected_y, _ = self._field_pose(
                    x, station_y, yaw_deg
                )
                pose_error = math.hypot(expected_x - pose[0], expected_y - pose[1])
                ring_pose_tolerance = 0.08 if self.use_sim_time else 0.15
                self.get_logger().info(
                    "RESULT stage=ring_pose_check status={} tf=({:.3f},{:.3f}) center_error_cm={:.2f}".format(
                        "SUCCEEDED" if pose_error <= ring_pose_tolerance else "RETRIM",
                        pose[0], pose[1], pose_error * 100.0,
                    )
                )
                if pose_error > ring_pose_tolerance:
                    if not self._task_pose_trim(name, x, y, yaw_deg):
                        if skip_target_shot(name, "ring_retrim_failed"):
                            continue
                        return False
                    alignment = (
                        self._engage_target_real("ring", 0, aim_only=True)
                        if not self.use_sim_time else self._align_to_target(0, allow_motion=True)
                    )
                    if alignment is not True:
                        if not self.allow_ring_blind_fire:
                            if skip_target_shot(name, "ring_visual_alignment_lost_after_retrim"):
                                continue
                            self.get_logger().error("Ring target lost during re-trim; refusing blind fire")
                            return False
                        self.get_logger().warning(
                            "Ring visual alignment unavailable after re-trim; allow_ring_blind_fire=true permits the shot"
                        )
                    pose = self._lookup_pose()
                    expected_x, expected_y, _ = self._field_pose(
                        x, station_y, yaw_deg
                    )
                    if pose is None or math.hypot(
                        expected_x - pose[0], expected_y - pose[1]
                    ) > (0.03 if self.use_sim_time else 0.20):
                        if skip_target_shot(name, "ring_retrim_pose_tolerance_failed"):
                            continue
                        self.get_logger().error("Ring shot position exceeded the task-center tolerance after re-trim")
                        return False
            elif name == "rotating":
                if self.use_sim_time and not self._center_rotating_hub(target_id):
                    if skip_target_shot(name, "rotating_hub_alignment_failed"):
                        continue
                    self.get_logger().error("Competition aborted while centering rotating target hub")
                    return False
                if self.use_sim_time and getattr(self, "_rotating_hub_moved", False):
                    self._reset_aim_history(target_id)
                aim_result = (
                    self._wait_rotating_window(target_id) if self.use_sim_time
                    else self._engage_target_real("rotating", target_id)
                )
                if aim_result is False:
                    if skip_target_shot(name, "rotating_window_timeout"):
                        continue
                    self.get_logger().error("Competition aborted before rotating target entered its lead window")
                    return False
                if aim_result is None:
                    if not self.allow_ring_blind_fire:
                        if skip_target_shot(name, "rotating_visual_alignment_unavailable"):
                            continue
                        self.get_logger().error(
                            "Competition aborted: rotating target was not visually aligned; refusing blind fire"
                        )
                        return False
                    self._blind_fire_fallback(name)
            elif name == "moving":
                alignment = True if not self.use_sim_time else self._align_moving_station()
                if alignment is False:
                    if skip_target_shot(name, "moving_station_alignment_failed"):
                        continue
                    self.get_logger().error("Competition aborted before moving target visual alignment")
                    return False
                blind_fire = alignment is None
                if not blind_fire:
                    if getattr(self, "_moving_station_moved", False):
                        self._reset_aim_history()
                    aim_result = (
                        self._wait_moving_window(target_id) if self.use_sim_time
                        else self._engage_target_real("moving", target_id)
                    )
                    if aim_result is False:
                        if skip_target_shot(name, "moving_window_timeout"):
                            continue
                        self.get_logger().error("Competition aborted before moving target entered its lead window")
                        return False
                    blind_fire = aim_result is None
                if blind_fire:
                    if not self.allow_ring_blind_fire:
                        if skip_target_shot(name, "moving_visual_alignment_unavailable"):
                            continue
                        self.get_logger().error(
                            "Competition aborted: moving target was not visually aligned; refusing blind fire"
                        )
                        return False
                    self._blind_fire_fallback(name)
            if not self._robot_is_stopped() and not self._settle_robot(
                "{} shot".format(name)
            ):
                if skip_target_shot(name, "pre_fire_settle_failed"):
                    continue
                self.get_logger().error("Refusing to fire {} before the robot settles".format(name))
                return False
            message = String()
            message.data = "fire"
            self.shoot_pub.publish(message)
            shots_sent += 1
            self.get_logger().info(
                "SHOT stage={} payload=fire target_ids={},{}".format(
                    name, rotating_id, moving_id
                )
            )
            if not self._post_shot_dwell():
                return False
            pullout_from_bay(name, station_y, yaw_deg)

        if not self.use_sim_time:
            target_meta = UInt8()
            target_meta.data = 255
            self.sim_target_pub.publish(target_meta)
        if self.fast_omni_executor:
            end_arrived = self._follow_omni_waypoints(
                "end_translation", [tuple(finish_goal)]
            )
        elif not self.use_sim_time:
            via_poses = list(self.route_via.get("moving_to_finish") or [])
            end_arrived = True
            for via_idx, via_pose in enumerate(via_poses):
                if not self._trim_pose(
                    "end_via_{}".format(via_idx),
                    float(via_pose[0]),
                    float(via_pose[1]),
                    float(via_pose[2]),
                    position_tolerance=0.06,
                    yaw_tolerance_deg=6.0,
                    timeout_sec=8.0,
                    settle=False,
                    max_linear_speed=self.direct_bay_speed,
                ):
                    end_arrived = False
                    break
            if end_arrived:
                end_arrived = self._trim_pose(
                    "end_translation",
                    *finish_goal,
                    position_tolerance=0.010,
                    yaw_tolerance_deg=1.0,
                    timeout_sec=12.0,
                    settle=True,
                    max_linear_speed=self.direct_bay_speed,
                )
        else:
            end_arrived = self._navigate("end_translation", *finish_goal)
        if not end_arrived:
            self.get_logger().error("Competition aborted at end translation")
            self._publish_stop()
            return False
        finish_pose = (1.60, 1.64, -90.0) if self.use_sim_time else tuple(self.real_waypoints["finish"])
        if self.use_sim_time or self.fast_omni_executor:
            if not self._trim_pose(
                "finish",
                *finish_pose,
                timeout_sec=None if self.use_sim_time else 10.0,
                position_tolerance=0.008 if self.use_sim_time else 0.010,
                yaw_tolerance_deg=0.5 if self.use_sim_time else 1.0,
                settle=True,
                max_linear_speed=None if self.use_sim_time else 0.45,
            ):
                if self.use_sim_time:
                    self.get_logger().error("Competition aborted: final vehicle projection is outside the finish tolerance")
                    self._publish_stop()
                    return False
                self.get_logger().warning(
                    "Final pose trim failed; stopping and settling before end announcement"
                )
                self._publish_stop()
                self._settle_robot("finish")

        self._play_mp3(self.mp3_dir / "end.mp3")
        complete = Bool()
        complete.data = True
        self.sim_complete_pub.publish(complete)
        self._spin_once(0.2)
        self.get_logger().info(
            "RESULT competition status=SUCCEEDED total_sim_sec={:.3f} shots_sent={}".format(
                self._elapsed_sim(total_started), shots_sent
            )
        )
        return True


def main(args=None):
    rclpy.init(args=args)
    node = ShootControlNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.executor = executor
    success = False
    try:
        success = node.run_competition()
    except KeyboardInterrupt:
        node.get_logger().warning("Competition interrupted")
        if rclpy.ok():
            node._publish_stop()
            executor.spin_once(timeout_sec=0.1)
        if node.current_goal_handle is not None:
            node.current_goal_handle.cancel_goal_async()
    finally:
        if rclpy.ok():
            node._publish_stop()
            executor.spin_once(timeout_sec=0.1)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
