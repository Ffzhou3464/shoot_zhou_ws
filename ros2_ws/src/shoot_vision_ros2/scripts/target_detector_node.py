#!/usr/bin/env python3
"""ArUco and ring-target detector publishing camera-frame target poses."""

from pathlib import Path
import math
import os
import time

import cv2
try:
    opencv_threads = int(os.environ.get("OPENCV_NUM_THREADS", "2") or "2")
except ValueError:
    opencv_threads = 2
cv2.setNumThreads(opencv_threads if opencv_threads > 0 else 2)
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import UInt8
from visualization_msgs.msg import Marker, MarkerArray

from illumination import preprocess_illumination


def _hamming_enc_block_8(data4):
    block = [False] * 8
    data_idx = 0
    for pos in range(1, 9):
        if pos in (1, 2, 4, 8):
            continue
        bit = bool(data4[data_idx])
        data_idx += 1
        block[pos - 1] = bit
        if bit:
            for parity in (1, 2, 4):
                if pos & parity:
                    block[parity - 1] = not block[parity - 1]
    overall = False
    for pos in range(7):
        if block[pos]:
            overall = not overall
    block[7] = overall
    return block


def alvar_encode_5x5(marker_id):
    marker_id = int(marker_id)
    if not 0 <= marker_id <= 255:
        raise ValueError("alvar 5x5 numeric marker_id must be in 0..255")
    data8 = [bool((marker_id >> shift) & 1) for shift in range(7, -1, -1)]
    encoded = _hamming_enc_block_8(data8[:4]) + _hamming_enc_block_8(data8[4:])
    bits = np.ones((5, 5), dtype=np.uint8)
    bit_idx = 0
    for j in range(5):
        for i in range(5):
            if j == 2:
                if i % 2:
                    bits[j, i] = 0
            elif i == 2 and j < 2:
                bits[j, i] = 0
            elif i == 2 and j > 2:
                bits[j, i] = 1
            else:
                if encoded[bit_idx]:
                    bits[j, i] = 0
                bit_idx += 1
    return bits


def make_alvar_5x5_dictionary(num_ids=9):
    if int(num_ids) <= 0 or int(num_ids) > 256:
        raise ValueError("num_ids must be in 1..256")
    byte_rows = [
        cv2.aruco.Dictionary.getByteListFromBits(alvar_encode_5x5(marker_id))
        for marker_id in range(int(num_ids))
    ]
    bytes_list = np.vstack(byte_rows)
    return cv2.aruco.Dictionary(bytes_list, 5, 1)


def make_aruco_parameters(fast=False, border_bits=1):
    parameters = cv2.aruco.DetectorParameters()
    parameters.adaptiveThreshWinSizeMin = 5
    parameters.adaptiveThreshWinSizeMax = 21 if fast else 31
    parameters.adaptiveThreshWinSizeStep = 8 if fast else 6
    parameters.minMarkerPerimeterRate = 0.02 if fast else 0.01
    parameters.maxMarkerPerimeterRate = 1.5 if fast else 4.0
    parameters.maxErroneousBitsInBorderRate = 0.35
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    parameters.cornerRefinementWinSize = 3 if fast else 5
    parameters.cornerRefinementMaxIterations = 15 if fast else 30
    parameters.cornerRefinementMinAccuracy = 0.1
    parameters.markerBorderBits = int(border_bits)
    if int(border_bits) >= 2:
        parameters.adaptiveThreshWinSizeMin = 11
        parameters.adaptiveThreshWinSizeMax = 23
        parameters.adaptiveThreshWinSizeStep = 6
        parameters.adaptiveThreshConstant = 7
        parameters.errorCorrectionRate = 1.0
        parameters.maxErroneousBitsInBorderRate = 0.30
        parameters.minMarkerPerimeterRate = 0.035
        parameters.maxMarkerPerimeterRate = 1.5
        parameters.polygonalApproxAccuracyRate = 0.05
        parameters.cornerRefinementWinSize = 5
        parameters.cornerRefinementMaxIterations = 30
        parameters.cornerRefinementMinAccuracy = 0.03
        parameters.perspectiveRemovePixelPerCell = 6
        parameters.perspectiveRemoveIgnoredMarginPerCell = 0.22
    return parameters


def detect_aruco(gray, dictionary, parameters, detector=None):
    if detector is None:
        detector = cv2.aruco.ArucoDetector(dictionary, parameters)
    return detector.detectMarkers(gray)


def draw_detection_overlay(image, cx, cy, aruco_items, ring=None, draw_top_left_hud=True):
    height, width = image.shape[:2]
    dark = (28, 28, 28)
    green = (0, 255, 0)
    font = cv2.FONT_HERSHEY_SIMPLEX
    center = (int(cx), int(cy))
    cv2.polylines(image, [np.array([[center[0] - 14, center[1]], [center[0] + 14, center[1]]], dtype=np.int32)], False, (255, 255, 0), 2, cv2.LINE_AA)
    cv2.polylines(image, [np.array([[center[0], center[1] - 14], [center[0], center[1] + 14]], dtype=np.int32)], False, (255, 255, 0), 2, cv2.LINE_AA)
    marker_items = {}
    marker_labels = []
    for item in aruco_items:
        if len(item) == 4:
            marker_corners, target_id, tx, tz = item
            ty = 0.0
        else:
            marker_corners, target_id, tx, ty, tz = item[:5]
        target_id = int(target_id)
        points = np.asarray(marker_corners, dtype=np.float32).reshape((-1, 2))
        polygon = np.rint(points).astype(np.int32).reshape((-1, 1, 2))
        cv2.polylines(image, [polygon], True, green, 2, cv2.LINE_AA)
        min_x = int(np.floor(points[:, 0].min()))
        min_y = int(np.floor(points[:, 1].min()))
        max_x = int(np.ceil(points[:, 0].max()))
        max_y = int(np.ceil(points[:, 1].max()))
        marker_labels.append((target_id, points, min_x, min_y, max_x, max_y))
        marker_items[target_id] = (tx, ty, tz)

    rotating_centers = [points.mean(axis=0) for target_id, points, *_ in marker_labels if 1 <= target_id <= 5]
    rotating_centroid = np.mean(rotating_centers, axis=0) if len(rotating_centers) >= 2 else None
    for target_id, points, min_x, min_y, max_x, max_y in marker_labels:
        label = str(target_id)
        font_scale = 0.38
        text_thickness = 1
        (text_width, text_height), _baseline = cv2.getTextSize(label, font, font_scale, text_thickness)
        marker_center = points.mean(axis=0)
        if 1 <= target_id <= 5 and rotating_centroid is not None:
            radial = marker_center - rotating_centroid
            radial_length = float(np.linalg.norm(radial))
            if radial_length > 1e-6:
                radial *= 12.0 / radial_length
            else:
                radial = np.array([0.0, -12.0], dtype=np.float32)
            label_center = marker_center + radial
            text_x = int(round(float(label_center[0]) - text_width / 2.0))
            text_y = int(round(float(label_center[1]) + text_height / 2.0))
        else:
            text_x = int(round((min_x + max_x - text_width) / 2.0))
            text_y = min_y - 3
            if text_y - text_height < 0:
                text_y = max_y + 3 + text_height
        text_x = min(max(0, text_x), max(0, width - text_width))
        text_y = min(max(text_height, text_y), max(text_height, height - 1))
        text_origin = (text_x, text_y)
        cv2.putText(image, label, text_origin, font, font_scale, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(image, label, text_origin, font, font_scale, green, text_thickness, cv2.LINE_AA)
    if draw_top_left_hud and marker_items:
        target_ids = set(marker_items)
        slot_ids = list(range(1, 6)) if target_ids.intersection(range(1, 6)) else []
        if target_ids.intersection(range(6, 9)):
            slot_ids.extend(range(6, 9))
        if slot_ids:
            hud_rows = []
            for target_id in slot_ids:
                if target_id in marker_items:
                    tx, ty, tz = marker_items[target_id]
                    hud_rows.append((target_id, "ID{} dx:{:+6.1f} dy:{:+6.1f}cm z:{:.2f}m".format(
                        target_id, tx * 100.0, ty * 100.0, tz
                    ), green))
                else:
                    hud_rows.append((target_id, "ID{} dx:   --  dy:   --cm z:  --m".format(target_id), (120, 120, 120)))
            row_sizes = [cv2.getTextSize(text, font, 0.42, 1) for _, text, _ in hud_rows]
            padding, row_gap = 6, 5
            hud_width = max(size[0][0] for size in row_sizes) + padding * 2
            row_heights = [size[0][1] + size[1] for size in row_sizes]
            hud_height = padding * 2 + sum(row_heights) + row_gap * (len(hud_rows) - 1)
            hud_x = min(8, max(0, width - hud_width))
            hud_y = min(8, max(0, height - hud_height))
            cv2.rectangle(image, (hud_x, hud_y), (hud_x + hud_width, hud_y + hud_height), dark, -1)
            text_y = hud_y + padding
            for (_, text, color), ((_, text_height), baseline) in zip(hud_rows, row_sizes):
                text_y += text_height
                cv2.putText(image, text, (hud_x + padding, text_y), font, 0.42, color, 1, cv2.LINE_AA)
                text_y += baseline + row_gap
    if ring is not None:
        px, py, _lateral, _vertical, _distance, score = ring
        ring_points = np.array([[int(px + 8 * np.cos(angle)), int(py + 8 * np.sin(angle))] for angle in np.linspace(0.0, 2.0 * np.pi, 25, endpoint=False)], dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(image, [ring_points], True, (0, 165, 255), 2, cv2.LINE_AA)
        ring_label = "R {:.2f}".format(score) if score > 0.0 else "R"
        (text_width, text_height), _baseline = cv2.getTextSize(ring_label, font, 0.40, 1)
        text_x = int(round(px - text_width / 2.0))
        text_y = int(round(py - 8 - 6))
        if text_y - text_height < 0:
            text_y = int(round(py + 8 + 6 + text_height))
        text_x = min(max(0, text_x), max(0, width - text_width))
        text_y = min(max(text_height, text_y), max(text_height, height - 1))
        text_origin = (text_x, text_y)
        cv2.putText(image, ring_label, text_origin, font, 0.40, (0, 0, 0), 2, cv2.LINE_AA)
        cv2.putText(image, ring_label, text_origin, font, 0.40, (0, 165, 255), 1, cv2.LINE_AA)


class TargetDetector(Node):
    def __init__(self):
        super().__init__("shoot_target_detector")
        share = Path(get_package_share_directory("shoot_vision_ros2"))
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("camera_frame", "camera_optical_frame")
        self.declare_parameter("tag_size", 0.07)
        self.declare_parameter("simulation_mode", False)
        self.simulation_mode = bool(self.get_parameter("simulation_mode").value)
        self.declare_parameter("ring_diameter", 0.45 if self.simulation_mode else 0.34)
        self.declare_parameter("ring_min_score", 0.45)
        self.declare_parameter("ring_max_distance", 2.5 if self.simulation_mode else 4.5)
        self.declare_parameter("processing_rate", 5.0)
        self.declare_parameter("illumination_preprocess", True)
        self.declare_parameter("illumination_clip_limit", 2.0)
        self.declare_parameter("illumination_grid_size", 8)
        self.declare_parameter("illumination_target_luma", 128.0)
        self.declare_parameter("draw_top_left_hud", True)
        self.draw_top_left_hud = bool(self.get_parameter("draw_top_left_hud").value)
        env_undistort = os.environ.get("CAMERA_UNDISTORT", "0").strip().lower() in (
            "1", "true", "yes", "on"
        )
        self.declare_parameter("undistort_image", True if self.simulation_mode else env_undistort)
        self.declare_parameter(
            "aruco_dict_mode",
            os.environ.get("ARUCO_DICT_MODE", "alvar_5x5").strip().lower(),
        )
        self.declare_parameter(
            "aruco_pose_mode",
            os.environ.get("ARUCO_POSE_MODE", "fixed_distance").strip().lower(),
        )
        self.declare_parameter(
            "fixed_target_distance",
            float(os.environ.get("FIXED_TARGET_DISTANCE", "1.35")),
        )
        self.declare_parameter(
            "aruco_min_side_px",
            float(os.environ.get("ARUCO_MIN_SIDE_PX", "9.0")),
        )
        self.declare_parameter(
            "aruco_max_side_px",
            float(os.environ.get("ARUCO_MAX_SIDE_PX", "140.0")),
        )
        self.declare_parameter(
            "aruco_lk_max_miss", int(os.environ.get("ARUCO_LK_MAX_MISS", "8") or "8")
        )
        raw_aim_x = os.environ.get("AIM_PIXEL_X", "").strip()
        raw_aim_y = os.environ.get("AIM_PIXEL_Y", "").strip()
        self.declare_parameter("aim_pixel_x", float(raw_aim_x) if raw_aim_x else 0.0)
        self.declare_parameter("aim_pixel_y", float(raw_aim_y) if raw_aim_y else 0.0)
        for kind in ("ring", "rotating", "moving"):
            kind_name = kind.upper()
            for axis, fallback in (("x", raw_aim_x), ("y", raw_aim_y)):
                env_value = os.environ.get("{}_AIM_PIXEL_{}".format(kind_name, axis.upper()), "").strip()
                value = env_value or fallback
                self.declare_parameter(
                    "{}_aim_pixel_{}".format(kind, axis),
                    float(value) if value else 0.0,
                )
        self.bridge = CvBridge()
        self.fx, self.fy, self.cx, self.cy = 671.38664, 668.23485, 332.71825, 274.53603
        self.distortion = np.asarray([-0.496545, 0.234349, -0.012381, -0.004793, 0.0], dtype=np.float64)
        self.camera_matrix = self._make_camera_matrix()
        self.tag_size = float(self.get_parameter("tag_size").value)
        self.aruco_pose_mode = str(
            self.get_parameter("aruco_pose_mode").value
        ).strip().lower()
        if self.aruco_pose_mode not in ("fixed_distance", "pnp"):
            raise ValueError("aruco_pose_mode must be 'fixed_distance' or 'pnp'")
        self.fixed_target_distance = float(
            self.get_parameter("fixed_target_distance").value
        )
        if self.fixed_target_distance <= 0.1:
            raise ValueError("fixed_target_distance must be greater than 0.1 m")
        self.aruco_min_side_px = float(self.get_parameter("aruco_min_side_px").value)
        self._lk_max_miss = max(0, int(self.get_parameter("aruco_lk_max_miss").value))
        self.aruco_max_side_px = float(self.get_parameter("aruco_max_side_px").value)
        self.aim_pixel_x = float(self.get_parameter("aim_pixel_x").value)
        self.aim_pixel_y = float(self.get_parameter("aim_pixel_y").value)
        for kind in ("ring", "rotating", "moving"):
            setattr(
                self, "{}_aim_pixel_x".format(kind),
                float(self.get_parameter("{}_aim_pixel_x".format(kind)).value),
            )
            setattr(
                self, "{}_aim_pixel_y".format(kind),
                float(self.get_parameter("{}_aim_pixel_y".format(kind)).value),
            )
        self.ring_diameter = float(self.get_parameter("ring_diameter").value)
        self.ring_min_score = float(self.get_parameter("ring_min_score").value)
        self.ring_max_distance = float(self.get_parameter("ring_max_distance").value)
        self.illumination_enabled = bool(self.get_parameter("illumination_preprocess").value)
        clip_limit = float(self.get_parameter("illumination_clip_limit").value)
        grid_size = int(self.get_parameter("illumination_grid_size").value)
        if clip_limit <= 0.0 or grid_size < 2:
            raise ValueError("illumination_clip_limit and illumination_grid_size must be positive")
        self.illumination_target_luma = float(self.get_parameter("illumination_target_luma").value)
        self.illumination_clahe = cv2.createCLAHE(
            clipLimit=clip_limit, tileGridSize=(grid_size, grid_size)
        )
        warmup_started = time.perf_counter()
        preprocess_illumination(
            np.zeros((480, 640, 3), dtype=np.uint8),
            self.illumination_clahe,
            self.illumination_enabled,
            self.illumination_target_luma,
        )
        self.get_logger().info(
            "Illumination preprocessing warmup completed in {:.2f}ms".format(
                (time.perf_counter() - warmup_started) * 1000.0
            )
        )
        self.processing_period_ns = int(
            1_000_000_000 / float(self.get_parameter("processing_rate").value)
        )
        if self.processing_period_ns <= 0:
            raise ValueError("processing_rate must be positive")
        self.last_image_stamp_ns = 0
        self.last_image_wall_ns = 0
        self.last_ring_diagnostic_wall = 0.0
        self.last_real_ring_wall = 0.0
        self.ring_luma_stats = (0.0, 0.0, 0.0)
        self.camera_frame = str(self.get_parameter("camera_frame").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.camera_info_received = False
        raw_dict_mode = str(self.get_parameter("aruco_dict_mode").value).strip().lower()
        if raw_dict_mode not in ("alvar_5x5", "aruco_4x4"):
            raise ValueError("aruco_dict_mode must be 'alvar_5x5' or 'aruco_4x4'")
        self.aruco_dict_mode = "aruco_4x4" if self.simulation_mode else raw_dict_mode
        self.undistort_image = bool(self.get_parameter("undistort_image").value)
        self.raw_camera_matrix = self.camera_matrix.copy()
        self.raw_distortion = self.distortion.copy()
        self.undistort_size = None
        self.undistort_map1 = None
        self.undistort_map2 = None
        self.active_target_id = 255 if self.simulation_mode else None
        if self.aruco_dict_mode == "alvar_5x5":
            self.dictionary = make_alvar_5x5_dictionary(9)
            self.detector_parameters = make_aruco_parameters(fast=False, border_bits=2)
        else:
            self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
            self.detector_parameters = make_aruco_parameters(
                fast=not self.simulation_mode, border_bits=1
            )
        self.aruco_detector = cv2.aruco.ArucoDetector(
            self.dictionary, self.detector_parameters
        )
        half = self.tag_size * 0.5
        self.tag_object_points = np.asarray(
            [
                [-half, half, 0.0],
                [half, half, 0.0],
                [half, -half, 0.0],
                [-half, -half, 0.0],
            ],
            dtype=np.float64,
        )
        self.ring_template = cv2.imread(str(share / "templates" / "52.png"), cv2.IMREAD_GRAYSCALE)
        if self.ring_template is None:
            raise FileNotFoundError("Installed grayscale ring target template 52.png is missing")
        if not self.simulation_mode and self.ring_template.shape == (133, 141):
            self.ring_template = self.ring_template[24:104, 33:113].copy()
        if self.simulation_mode:
            texture_path = Path(get_package_share_directory("shoot_bringup")) / "models/shoot_ring_target/materials/textures/ring_target.png"
            simulated = cv2.imread(str(texture_path), cv2.IMREAD_GRAYSCALE)
            if simulated is None:
                raise FileNotFoundError("Simulated ring texture is missing: {}".format(texture_path))
            self.ring_templates = [("sim_texture", simulated)]
        else:
            self.ring_templates = [("real_52", self.ring_template)]
        self.ring_scaled_templates = []
        match_scale = 0.5
        template_sizes = (
            (24, 32, 42, 54, 70, 90, 115, 145, 180, 220, 270, 320)
            if self.simulation_mode
            else (32, 40, 50, 60, 70, 80, 92, 106, 122, 145, 180, 220, 270)
        )
        for source_name, source in self.ring_templates:
            for size in template_sizes:
                width = int(size * match_scale)
                height = max(8, int(width * source.shape[0] / source.shape[1]))
                scaled = cv2.resize(source, (width, height), interpolation=cv2.INTER_AREA)
                self.ring_scaled_templates.append(
                    (source_name, scaled, width, height, width / match_scale, height / match_scale)
                )
        self._last_aruco_roi = None
        self._roi_streak = 0
        self._roi_refresh_interval = 0
        self._roi_margin = 120
        self._last_aruco_clahe_wall = 0.0
        if not self.simulation_mode:
            self._last_real_ring = None
            self._last_real_ring_stamp = None
            self._last_real_ring_valid_wall = 0.0
            self._last_real_ring_full_search_wall = 0.0
            self._last_real_ring_matched_width = 0.0
            self._y_band = None
            self._y_band_streak = 0
            self._y_band_refresh = 8
            self._y_band_margin = 80
            self._prev_gray_wall = 0.0
            self._tracked_markers = {}
        self._last_preview_wall = 0.0
        preview_fps = float(os.environ.get("PREVIEW_FPS", "30.0") or 30.0)
        if not math.isfinite(preview_fps) or preview_fps <= 0.0:
            preview_fps = 30.0
        self._preview_period = 1.0 / preview_fps
        self.detections_pub = self.create_publisher(MarkerArray, "/target/detections", 10)
        self.image_pub = self.create_publisher(Image, "/target/detection_image", 10)
        self.add_on_set_parameters_callback(self._on_parameters_change)
        self.create_subscription(CameraInfo, self.camera_info_topic, self.camera_info, 10)
        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self.image_callback,
            QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            ),
        )
        self.create_subscription(UInt8, "/shoot_sim/target_id", self.target_callback, 10)
        aim_u, aim_v = self._aim_center()
        aim_source = "custom" if (not self.simulation_mode and (self.aim_pixel_x > 0.0 or self.aim_pixel_y > 0.0)) else "optical_center"
        self.get_logger().info(
            "Target detector ready: dict_mode={}, undistort={}, IDs 1..8, tag_size={:.8f}m, "
            "pose_mode={} fixed_target_distance={:.3f}m, aim_center=({:.2f},{:.2f})[{}], and 52.png ring template".format(
                self.aruco_dict_mode, self.undistort_image, self.tag_size,
                self.aruco_pose_mode, self.fixed_target_distance, aim_u, aim_v, aim_source
            )
        )

    def _on_parameters_change(self, parameters):
        updates = {}
        aim_parameters = {
            "aim_pixel_x", "aim_pixel_y",
            "ring_aim_pixel_x", "ring_aim_pixel_y",
            "rotating_aim_pixel_x", "rotating_aim_pixel_y",
            "moving_aim_pixel_x", "moving_aim_pixel_y",
        }
        for parameter in parameters:
            if parameter.name not in aim_parameters and parameter.name not in ("fixed_target_distance", "aruco_min_side_px", "aruco_lk_max_miss"):
                continue
            value = int(parameter.value) if parameter.name == "aruco_lk_max_miss" else float(parameter.value)
            if parameter.name != "aruco_lk_max_miss" and not np.isfinite(value):
                return SetParametersResult(successful=False, reason="{} must be finite".format(parameter.name))
            if parameter.name == "fixed_target_distance" and value <= 0.1:
                return SetParametersResult(
                    successful=False,
                    reason="fixed_target_distance must be greater than 0.1 m",
                )
            if parameter.name == "aruco_min_side_px" and not 4.0 <= value <= 60.0:
                return SetParametersResult(successful=False, reason="aruco_min_side_px must be in 4..60")
            if parameter.name == "aruco_lk_max_miss" and not 0 <= value <= 15:
                return SetParametersResult(successful=False, reason="aruco_lk_max_miss must be in 0..15")
            updates[parameter.name] = value

        self.aim_pixel_x = updates.get("aim_pixel_x", self.aim_pixel_x)
        self.aim_pixel_y = updates.get("aim_pixel_y", self.aim_pixel_y)
        for name in aim_parameters:
            if name in updates:
                setattr(self, name, updates[name])
        self.fixed_target_distance = updates.get(
            "fixed_target_distance", self.fixed_target_distance
        )
        self.aruco_min_side_px = updates.get("aruco_min_side_px", self.aruco_min_side_px)
        self._lk_max_miss = updates.get("aruco_lk_max_miss", self._lk_max_miss)
        return SetParametersResult(successful=True)

    def target_callback(self, message):
        previous_target_id = self.active_target_id
        self.active_target_id = int(message.data)
        def target_group(target_id):
            if target_id is None:
                return None
            if target_id == 0:
                return 0
            if 1 <= target_id <= 5:
                return 1
            if 6 <= target_id <= 8:
                return 6
            if target_id == 255:
                return 255
            return None

        if not self.simulation_mode and target_group(previous_target_id) != target_group(self.active_target_id):
            self._tracked_markers.clear()
            self._last_aruco_roi = None
            self._roi_streak = 0
            self._y_band = None
            self._y_band_streak = 0
        if self.active_target_id != previous_target_id:
            self._roi_streak = 0
        if self.active_target_id == 255 and not self.simulation_mode:
            self._last_real_ring = None
            self._last_real_ring_stamp = None
            self._last_real_ring_valid_wall = 0.0
            self._last_real_ring_full_search_wall = 0.0
            self._last_real_ring_matched_width = 0.0
            self._tracked_markers.clear()

    def _make_camera_matrix(self):
        return np.asarray([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]], dtype=np.float64)

    def camera_info(self, message):
        if len(message.k) == 9 and message.k[0] > 0.0:
            self.raw_camera_matrix = np.asarray(message.k, dtype=np.float64).reshape(3, 3)
            if len(message.d) >= 4:
                self.raw_distortion = np.asarray(message.d, dtype=np.float64)
            self._set_detection_calibration()
            if not self.camera_info_received:
                self.get_logger().info(
                    "CameraInfo active topic={} frame={} size={}x{} fx={:.3f} fy={:.3f} "
                    "cx={:.3f} cy={:.3f} distortion_model={}".format(
                        self.camera_info_topic, message.header.frame_id,
                        message.width, message.height, self.fx, self.fy,
                        self.cx, self.cy, message.distortion_model,
                    )
                )
                self.camera_info_received = True

    def _set_detection_calibration(self, image_size=None):
        self.undistort_map1 = self.undistort_map2 = None
        self.undistort_size = None
        if self.simulation_mode:
            self.fx, self.fy = float(self.raw_camera_matrix[0, 0]), float(self.raw_camera_matrix[1, 1])
            self.cx, self.cy = float(self.raw_camera_matrix[0, 2]), float(self.raw_camera_matrix[1, 2])
            self.camera_matrix = self._make_camera_matrix()
            self.distortion = self.raw_distortion.copy()
        elif not self.undistort_image or not np.any(self.raw_distortion):
            self.camera_matrix = self.raw_camera_matrix.copy()
            self.distortion = self.raw_distortion.copy()
        else:
            width, height = image_size or (640, 480)
            self.camera_matrix, _roi = cv2.getOptimalNewCameraMatrix(
                self.raw_camera_matrix, self.raw_distortion,
                (width, height), 0, (width, height),
            )
            self.undistort_map1, self.undistort_map2 = cv2.initUndistortRectifyMap(
                self.raw_camera_matrix, self.raw_distortion, None,
                self.camera_matrix, (width, height), cv2.CV_16SC2,
            )
            self.undistort_size = (width, height)
            self.distortion = np.zeros(5, dtype=np.float64)
        self.fx, self.fy = float(self.camera_matrix[0, 0]), float(self.camera_matrix[1, 1])
        self.cx, self.cy = float(self.camera_matrix[0, 2]), float(self.camera_matrix[1, 2])

    def _prepare_undistort(self, image):
        height, width = image.shape[:2]
        if (self.simulation_mode or not self.undistort_image
                or not self.camera_info_received or not np.any(self.raw_distortion)):
            return image
        if self.undistort_size != (width, height):
            self._set_detection_calibration((width, height))
        return cv2.remap(image, self.undistort_map1, self.undistort_map2, cv2.INTER_LINEAR)

    def _prepare_gray_undistort(self, gray):
        height, width = gray.shape[:2]
        if (not self.undistort_image or not self.camera_info_received
                or not np.any(self.raw_distortion)):
            return gray
        if self.undistort_size != (width, height):
            self._set_detection_calibration((width, height))
        return cv2.remap(gray, self.undistort_map1, self.undistort_map2, cv2.INTER_LINEAR)

    @staticmethod
    def _valid_marker_detections(corners, ids):
        if ids is None or len(ids) == 0:
            return [], None
        valid_indices = [
            index for index, marker_id in enumerate(ids.flatten())
            if int(marker_id) in range(1, 9)
        ]
        if not valid_indices:
            return [], None
        return [corners[index] for index in valid_indices], ids[valid_indices]

    def _update_aruco_roi(self, corners, image_shape):
        points = np.concatenate(
            [np.asarray(corner, dtype=np.float32).reshape(4, 2) for corner in corners],
            axis=0,
        )
        height, width = image_shape[:2]
        x0 = max(0, int(np.floor(points[:, 0].min())) - self._roi_margin)
        y0 = max(0, int(np.floor(points[:, 1].min())) - self._roi_margin)
        x1 = min(width, int(np.ceil(points[:, 0].max())) + self._roi_margin + 1)
        y1 = min(height, int(np.ceil(points[:, 1].max())) + self._roi_margin + 1)
        self._last_aruco_roi = (x0, y0, x1, y1)

    def _detect_real_markers(self, gray):
        # 实车先以 2× 图像解码，再用局部模板块接力短暂漏检。
        # 检出与接力结果共同更新固定槽位 HUD。
        now_wall = time.monotonic()

        def _run_upscaled_detect(sub_gray, x_offset=0, y_offset=0):
            upscaled = cv2.resize(
                sub_gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_LINEAR
            )
            full_corners, full_ids, _ = self.aruco_detector.detectMarkers(upscaled)
            corners, ids = self._valid_marker_detections(full_corners, full_ids)
            translation = np.array([[[float(x_offset), float(y_offset)]]], dtype=np.float32)
            corners = [np.asarray(corner, dtype=np.float32) * 0.5 + translation for corner in corners]
            return corners, ids

        height, width = gray.shape[:2]
        use_y_band = (
            self._y_band is not None
            and self._y_band_streak < self._y_band_refresh
            and (self._y_band[1] - self._y_band[0]) < height * 0.75
        )
        required_codes = (
            2 if self.active_target_id is not None and 1 <= self.active_target_id <= 5
            else 1 if self.active_target_id is not None and 6 <= self.active_target_id <= 8
            else 0
        )
        roi_fallback = False
        use_2d_roi = False
        if required_codes and self._roi_streak > 0 and self._roi_streak < self._y_band_refresh and self._last_aruco_roi:
            rx0, ry0, rx1, ry1 = self._last_aruco_roi
            roi_width, roi_height = rx1 - rx0, ry1 - ry0
            use_2d_roi = (
                0 < roi_width < width * 0.75
                and 0 < roi_height < height * 0.75
            )
        if use_2d_roi:
            rx0, ry0, rx1, ry1 = self._last_aruco_roi
            corners, ids = _run_upscaled_detect(gray[ry0:ry1, rx0:rx1], rx0, ry0)
            stage_ids = set(range(1, 6)) if required_codes == 2 else set(range(6, 9))
            detected_stage_ids = set() if ids is None else {
                int(marker_id) for marker_id in ids.flatten()
                if int(marker_id) in stage_ids
            }
            roi_count = len(detected_stage_ids)
            if roi_count < required_codes:
                corners, ids = _run_upscaled_detect(gray, 0, 0)
                self._roi_streak = 0
                roi_fallback = True
            else:
                self._roi_streak += 3 if required_codes == 1 and 7 not in detected_stage_ids else 1
        elif use_y_band:
            y0, y1 = self._y_band
            corners, ids = _run_upscaled_detect(gray[y0:y1, :], 0, y0)
            if corners:
                self._y_band_streak += 1
            else:
                corners, ids = _run_upscaled_detect(gray, 0, 0)
                self._y_band_streak = 0
        else:
            corners, ids = _run_upscaled_detect(gray, 0, 0)
            self._y_band_streak = 0
        if (
            not corners and self.illumination_enabled
            and now_wall - self._last_aruco_clahe_wall >= 0.10
        ):
            self._last_aruco_clahe_wall = now_wall
            corners, ids = _run_upscaled_detect(self.illumination_clahe.apply(gray), 0, 0)
        detected_map = {}
        next_tracked = {}
        for index, corner in enumerate(corners):
            target_id = int(ids[index][0])
            points = np.asarray(corner, dtype=np.float32).reshape(4, 2).copy()
            detected_map[target_id] = points
            x0 = max(0, int(np.floor(points[:, 0].min())) - 3)
            y0 = max(0, int(np.floor(points[:, 1].min())) - 3)
            x1 = min(width, int(np.ceil(points[:, 0].max())) + 4)
            y1 = min(height, int(np.ceil(points[:, 1].max())) + 4)
            if x1 - x0 < 10:
                x0 = max(0, min(x0, width - 10))
                x1 = x0 + 10
            if y1 - y0 < 10:
                y0 = max(0, min(y0, height - 10))
                y1 = y0 + 10
            patch = gray[y0:y1, x0:x1].copy()
            next_tracked[target_id] = (points, patch, (x0, y0), 0)

        elapsed = now_wall - self._prev_gray_wall
        if (
            self._lk_max_miss > 0
            and self._tracked_markers
            and 0.0 <= elapsed <= 0.15
        ):
            missing = [
                (target_id, points, patch, (px0, py0), missed)
                for target_id, (points, patch, (px0, py0), missed) in self._tracked_markers.items()
                if target_id not in detected_map and missed < self._lk_max_miss
            ]
            real_centers = [points.mean(axis=0) for points in detected_map.values()]
            search_pad = 10
            for target_id, old_points, patch, (px0, py0), missed_count in missing:
                patch_height, patch_width = patch.shape[:2]
                base_px0 = int(round(px0))
                base_py0 = int(round(py0))
                sx0 = max(0, base_px0 - search_pad)
                sy0 = max(0, base_py0 - search_pad)
                sx1 = min(width, base_px0 + patch_width + search_pad)
                sy1 = min(height, base_py0 + patch_height + search_pad)
                search_roi = gray[sy0:sy1, sx0:sx1]
                if search_roi.shape[0] < patch_height or search_roi.shape[1] < patch_width:
                    continue
                match = cv2.matchTemplate(search_roi, patch, cv2.TM_CCOEFF_NORMED)
                _min_score, score, _min_loc, max_loc = cv2.minMaxLoc(match)
                if score < 0.75:
                    continue
                peak_x, peak_y = float(max_loc[0]), float(max_loc[1])
                if 0 < max_loc[0] < match.shape[1] - 1 and 0 < max_loc[1] < match.shape[0] - 1:
                    neighborhood = match[max_loc[1]-1:max_loc[1]+2, max_loc[0]-1:max_loc[0]+2].astype(np.float64)
                    center = neighborhood[1, 1]
                    denom_x = neighborhood[1, 0] - 2.0 * center + neighborhood[1, 2]
                    denom_y = neighborhood[0, 1] - 2.0 * center + neighborhood[2, 1]
                    if abs(denom_x) > 1e-9:
                        peak_x += max(-0.5, min(0.5, -0.5 * (neighborhood[1, 2] - neighborhood[1, 0]) / denom_x))
                    if abs(denom_y) > 1e-9:
                        peak_y += max(-0.5, min(0.5, -0.5 * (neighborhood[2, 1] - neighborhood[0, 1]) / denom_y))
                new_px0 = sx0 + peak_x
                new_py0 = sy0 + peak_y
                du = new_px0 - px0
                dv = new_py0 - py0
                new_points = old_points + np.array([du, dv], dtype=np.float32)
                if (
                    np.any(new_points[:, 0] < 0.0)
                    or np.any(new_points[:, 0] > width - 1)
                    or np.any(new_points[:, 1] < 0.0)
                    or np.any(new_points[:, 1] > height - 1)
                ):
                    continue
                side_lengths = np.linalg.norm(
                    np.roll(new_points, -1, axis=0) - new_points, axis=1
                )
                avg_side = float(np.mean(side_lengths))
                if avg_side <= 0.0:
                    continue
                new_center = new_points.mean(axis=0)
                if any(
                    float(np.linalg.norm(new_center - center)) <= 0.6 * avg_side
                    for center in real_centers
                ):
                    continue
                corners.append(new_points.reshape(1, 4, 2))
                if ids is None:
                    ids = np.empty((0, 1), dtype=np.int32)
                ids = np.vstack((ids, np.array([[target_id]], dtype=ids.dtype)))
                next_tracked[target_id] = (
                    new_points.copy(), patch, (new_px0, new_py0), missed_count + 1
                )

        self._prev_gray_wall = now_wall
        self._tracked_markers = next_tracked

        if corners:
            points = np.concatenate([corner.reshape(-1, 2) for corner in corners], axis=0)
            y_min = int(np.floor(points[:, 1].min()))
            y_max = int(np.ceil(points[:, 1].max()))
            self._y_band = (
                max(0, y_min - self._y_band_margin),
                min(height, y_max + self._y_band_margin),
            )
            self._update_aruco_roi(corners, gray.shape)
            if not roi_fallback and required_codes:
                current_ids = set(int(value) for value in ids.flatten()) if ids is not None else set()
                current_count = (
                    sum(1 <= value <= 5 for value in current_ids) if required_codes == 2
                    else sum(6 <= value <= 8 for value in current_ids)
                )
                if current_count >= required_codes:
                    if not use_2d_roi:
                        self._roi_streak = 1
                else:
                    self._roi_streak = 0
            elif not required_codes:
                self._roi_streak = 0
        else:
            self._y_band = None
            self._last_aruco_roi = None
            self._y_band_streak = 0
            self._roi_streak = 0
        return corners, ids

    def _solve_real_marker_pose(self, image_points):
        image_points = np.asarray(image_points, dtype=np.float64).reshape(4, 2)
        ok, rvec, tvec = cv2.solvePnP(
            self.tag_object_points,
            image_points,
            self.camera_matrix,
            self.distortion,
            flags=cv2.SOLVEPNP_IPPE_SQUARE,
        )
        if not ok:
            return None
        projected, _ = cv2.projectPoints(
            self.tag_object_points, rvec, tvec,
            self.camera_matrix, self.distortion,
        )
        reprojection_rms = float(np.sqrt(np.mean(np.sum(
            (projected.reshape(4, 2) - image_points) ** 2, axis=1
        ))))
        tx, ty, tz = tvec.reshape(3)
        if reprojection_rms > 4.0 or not 0.4 <= tz <= 3.0:
            return None
        return rvec, tvec, float(tx), float(ty), float(tz), reprojection_rms

    def _solve_real_marker_pose_fixed_distance(self, image_points, target_id):
        pts = np.asarray(image_points, dtype=np.float64).reshape(4, 2)
        sides = np.linalg.norm(np.roll(pts, -1, axis=0) - pts, axis=1)
        avg_side = float(np.mean(sides))
        if (avg_side < self.aruco_min_side_px
                or avg_side > self.aruco_max_side_px
                or float(np.min(sides)) <= 0.0
                or float(np.max(sides) / np.min(sides)) > 1.8):
            return None
        u = float(np.mean(pts[:, 0]))
        v = float(np.mean(pts[:, 1]))
        tz = self.fixed_target_distance
        aim_u, aim_v = self._aim_center_for_target(target_id)
        tx = (u - aim_u) * tz / self.fx
        ty = (v - aim_v) * tz / self.fy
        return None, None, float(tx), float(ty), float(tz), 0.0

    def _aim_center(self):
        if self.simulation_mode:
            return self.cx, self.cy
        aim_u = self.aim_pixel_x if self.aim_pixel_x > 0.0 else self.cx
        aim_v = self.aim_pixel_y if self.aim_pixel_y > 0.0 else self.cy
        return aim_u, aim_v

    def _aim_center_for_target(self, target_id):
        if self.simulation_mode:
            return self.cx, self.cy
        if target_id is None:
            target_id = 0
        if target_id == 0:
            x_name, y_name = "ring_aim_pixel_x", "ring_aim_pixel_y"
        elif 1 <= target_id <= 5:
            x_name, y_name = "rotating_aim_pixel_x", "rotating_aim_pixel_y"
        elif 6 <= target_id <= 8:
            x_name, y_name = "moving_aim_pixel_x", "moving_aim_pixel_y"
        else:
            x_name = y_name = None
        target_x = getattr(self, x_name, 0.0) if x_name else 0.0
        target_y = getattr(self, y_name, 0.0) if y_name else 0.0
        aim_u = target_x if target_x > 0.0 else self.aim_pixel_x
        aim_v = target_y if target_y > 0.0 else self.aim_pixel_y
        return (
            aim_u if aim_u > 0.0 else self.cx,
            aim_v if aim_v > 0.0 else self.cy,
        )

    def _marker(self, marker_id, stamp, x, y, z, size, color):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.camera_frame
        marker.ns = "shoot_targets"
        marker.id = int(marker_id)
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = float(z)
        marker.pose.orientation.w = 1.0
        marker.scale.x = float(size)
        marker.scale.y = float(size)
        marker.scale.z = 0.012
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color[0], color[1], color[2], 0.9
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 250_000_000
        return marker

    def _find_concentric_ring(
        self, gray_roi, offset_x=0.0, offset_y=0.0, expected_radius=None,
        min_layers=2, aim_u=None,
    ):
        blurred = cv2.GaussianBlur(gray_roi, (5, 5), 1.0)
        edges = cv2.Canny(blurred, 50, 140)
        contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)
        candidates = []
        for contour in contours:
            if len(contour) < 15:
                continue
            try:
                (cx, cy), (ma, major), _angle = cv2.fitEllipse(contour)
            except cv2.error:
                continue
            minor_axis, major_axis = min(ma, major), max(ma, major)
            if minor_axis < 10.0 or major_axis / minor_axis > 1.35:
                continue
            radius = 0.25 * (ma + major)
            if expected_radius is None:
                if not 8.0 <= radius <= 140.0:
                    continue
            elif not 0.18 * expected_radius <= radius <= 1.25 * expected_radius:
                continue
            a, b = major_axis * 0.5, minor_axis * 0.5
            ellipse_perimeter = math.pi * (3.0 * (a + b) - math.sqrt((3.0 * a + b) * (a + 3.0 * b)))
            perimeter_ratio = cv2.arcLength(contour, True) / max(ellipse_perimeter, 1e-6)
            if not 0.65 <= perimeter_ratio <= 1.35:
                continue
            candidates.append((float(cx), float(cy), float(radius)))

        candidates.sort(key=lambda candidate: candidate[2], reverse=True)
        clusters = []
        for candidate in candidates:
            cx, cy, radius = candidate
            matching = None
            for cluster in clusters:
                outer_x, outer_y, outer_radius = cluster[0]
                if math.hypot(cx - outer_x, cy - outer_y) <= max(4.5, 0.12 * outer_radius):
                    matching = cluster
                    break
            if matching is None:
                clusters.append([candidate])
            else:
                matching.append(candidate)

        valid = []
        for cluster in clusters:
            layers = []
            for candidate in cluster:
                if all(abs(candidate[2] - layer[2]) >= 3.0 for layer in layers):
                    layers.append(candidate)
            if len(layers) < min_layers:
                continue
            radii = [layer[2] for layer in layers]
            if max(radii) / min(radii) < 1.25:
                continue
            center_x = float(np.mean([layer[0] for layer in layers]))
            center_y = float(np.mean([layer[1] for layer in layers]))
            valid.append((layers, center_x, center_y, max(radii), len(layers)))
        if not valid:
            return None
        layers, center_x, center_y, outer_radius, layer_count = max(
            valid,
            key=lambda cluster: (
                cluster[4],
                -abs(cluster[1] + offset_x - aim_u) if aim_u is not None else 0.0,
                cluster[3],
            ),
        )
        return center_x + offset_x, center_y + offset_y, outer_radius, layer_count

    @staticmethod
    def _subpixel_match_peak(scores, location):
        peak_x, peak_y = float(location[0]), float(location[1])
        height, width = scores.shape[:2]
        x, y = location
        if 0 < x < width - 1 and 0 < y < height - 1:
            neighborhood = scores[y-1:y+2, x-1:x+2].astype(np.float64)
            center = neighborhood[1, 1]
            denom_x = neighborhood[1, 0] - 2.0 * center + neighborhood[1, 2]
            denom_y = neighborhood[0, 1] - 2.0 * center + neighborhood[2, 1]
            if abs(denom_x) > 1e-9:
                peak_x += max(-0.5, min(0.5, -0.5 * (neighborhood[1, 2] - neighborhood[1, 0]) / denom_x))
            if abs(denom_y) > 1e-9:
                peak_y += max(-0.5, min(0.5, -0.5 * (neighborhood[2, 1] - neighborhood[0, 1]) / denom_y))
        return peak_x, peak_y

    def _ring_detection(self, gray, image, roi_hint=None):
        aim_u, aim_v = self._aim_center_for_target(0)
        match_scale = 0.5
        best_any = None
        best_valid = None
        out_of_range = 0
        local_match = False
        if roi_hint is not None and not self.simulation_mode:
            hint_x, hint_y, matched_width = roi_hint
            search_pad = max(90, int(matched_width * 1.1))
            image_height, image_width = gray.shape[:2]
            roi_x0 = max(0, int(hint_x) - search_pad)
            roi_x1 = min(image_width, int(hint_x) + search_pad)
            roi_y0 = max(0, int(hint_y) - search_pad)
            roi_y1 = min(image_height, int(hint_y) + search_pad)
            local_roi = gray[roi_y0:roi_y1, roi_x0:roi_x1]
            if local_roi.size > 0:
                search_image = cv2.resize(
                    local_roi,
                    (max(1, int(local_roi.shape[1] * match_scale)), max(1, int(local_roi.shape[0] * match_scale))),
                    interpolation=cv2.INTER_AREA,
                )
                nearest_templates = sorted(
                    self.ring_scaled_templates,
                    key=lambda entry: abs(max(entry[4], entry[5]) - matched_width),
                )[:3]
                for source_name, template, width, height, full_width, full_height in nearest_templates:
                    if width >= search_image.shape[1] or height >= search_image.shape[0]:
                        continue
                    scores = cv2.matchTemplate(search_image, template, cv2.TM_CCOEFF_NORMED)
                    _, score, _, location = cv2.minMaxLoc(scores)
                    peak_x, peak_y = self._subpixel_match_peak(scores, location)
                    distance = self.fx * self.ring_diameter / max(full_width, full_height)
                    candidate = (
                        float(score), source_name,
                        roi_x0 + (peak_x + width / 2.0) / match_scale,
                        roi_y0 + (peak_y + height / 2.0) / match_scale,
                        full_width, full_height, distance,
                    )
                    if best_any is None or candidate[0] > best_any[0]:
                        best_any = candidate
                    if distance > self.ring_max_distance:
                        out_of_range += 1
                        continue
                    if best_valid is None or candidate[0] > best_valid[0]:
                        best_valid = candidate
                local_match = best_valid is not None and best_valid[0] >= self.ring_min_score

            if not local_match:
                if time.monotonic() - self._last_real_ring_full_search_wall < 0.2:
                    return None
                roi_hint = None

        if roi_hint is None or self.simulation_mode:
            if not self.simulation_mode:
                self._last_real_ring_full_search_wall = time.monotonic()
            search_image = cv2.resize(
                gray,
                (max(1, int(gray.shape[1] * match_scale)), max(1, int(gray.shape[0] * match_scale))),
                interpolation=cv2.INTER_AREA,
            )
            for source_name, template, width, height, full_width, full_height in self.ring_scaled_templates:
                if width >= search_image.shape[1] or height >= search_image.shape[0]:
                    continue
                scores = cv2.matchTemplate(search_image, template, cv2.TM_CCOEFF_NORMED)
                _, score, _, location = cv2.minMaxLoc(scores)
                peak_x, peak_y = self._subpixel_match_peak(scores, location)
                distance = self.fx * self.ring_diameter / max(full_width, full_height)
                candidate = (
                    float(score), source_name,
                    (peak_x + width / 2.0) / match_scale,
                    (peak_y + height / 2.0) / match_scale,
                    full_width, full_height, distance,
                )
                if best_any is None or candidate[0] > best_any[0]:
                    best_any = candidate
                if distance > self.ring_max_distance:
                    out_of_range += 1
                    continue
                if best_valid is None or candidate[0] > best_valid[0]:
                    best_valid = candidate

        use_template = local_match or (best_valid is not None and best_valid[0] >= self.ring_min_score)
        hough_count = 0
        hough_details = []
        hough_valid = []
        circles = None
        result = None
        method = "none"
        if not use_template:
            if self.simulation_mode:
                hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
                small = cv2.resize(gray, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
                circles = cv2.HoughCircles(
                    cv2.GaussianBlur(small, (5, 5), .7), cv2.HOUGH_GRADIENT,
                    1, 10, param1=80, param2=30, minRadius=6, maxRadius=63,
                )
                if circles is not None:
                    hough_count = len(circles[0])
                    for px, py, radius in circles[0] * 2:
                        x, y, r = int(px), int(py), max(3, int(radius * .35))
                        region = hsv[max(0, y-r):y+r+1, max(0, x-r):x+r+1]
                        yellow = cv2.inRange(region, (15, 100, 35), (38, 255, 255))
                        yellow_count = cv2.countNonZero(yellow)
                        distance = self.fx * self.ring_diameter / (2 * radius)
                        if yellow_count < 8:
                            reason = "yellow<8"
                        elif distance > self.ring_max_distance:
                            reason = "distance>max"
                        else:
                            reason = "accepted"
                            hough_valid.append((yellow_count, -abs(px - aim_u), px, py, radius, distance))
                        hough_details.append(
                            "r={:.1f}:yellow={}:d={:.2f}:{}".format(radius, yellow_count, distance, reason)
                        )
            else:
                concentric = self._find_concentric_ring(
                    gray, 0.0, 0.0, expected_radius=None, min_layers=3, aim_u=aim_u
                )
                if concentric is not None:
                    px, py, radius, layer_count = concentric
                    distance = self.fx * self.ring_diameter / (2.0 * radius)
                    if distance <= self.ring_max_distance:
                        result_lateral = (px - aim_u) * distance / self.fx
                        result_vertical = (py - aim_v) * distance / self.fy
                        result = (px, py, result_lateral, result_vertical, distance, 0.0)
                        method = "concentric:layers={}".format(layer_count)
                        if not self.simulation_mode:
                            self._last_real_ring_matched_width = radius * 2.0

        if use_template:
            score, _source, px, py, width, height, distance = best_valid
            if not self.simulation_mode:
                self._last_real_ring_matched_width = max(width, height)
            if not self.simulation_mode:
                half_width = int(max(width, height) * 0.65)
                image_height, image_width = gray.shape[:2]
                x0, x1 = max(0, int(px) - half_width), min(image_width, int(px) + half_width)
                y0, y1 = max(0, int(py) - half_width), min(image_height, int(py) + half_width)
                refined = self._find_concentric_ring(
                    gray[y0:y1, x0:x1], x0, y0,
                    expected_radius=max(width, height) * 0.5,
                    min_layers=2, aim_u=aim_u,
                )
                if refined is not None:
                    refined_x, refined_y, _radius, _layers = refined
                    if math.hypot(refined_x - px, refined_y - py) <= 0.18 * max(width, height):
                        px, py = refined_x, refined_y
            lateral = (px - aim_u) * distance / self.fx
            vertical = (py - aim_v) * distance / self.fy
            result = (px, py, lateral, vertical, distance, score)
            method = "template:{}".format(_source)
        elif self.simulation_mode and hough_valid:
            yellow_count, _center_score, px, py, radius, distance = max(hough_valid)
            result = (
                px, py,
                (px - aim_u) * distance / self.fx,
                (py - aim_v) * distance / self.fy,
                distance, 0.0,
            )
            method = "hough:yellow={}".format(yellow_count)

        now_wall = time.monotonic()
        if self.simulation_mode and self.active_target_id == 0 and now_wall - self.last_ring_diagnostic_wall >= 1.0:
            self.last_ring_diagnostic_wall = now_wall
            any_text = "none" if best_any is None else (
                "score={:.3f},template={},size={:.0f}x{:.0f},distance={:.2f}m".format(
                    best_any[0], best_any[1], best_any[4], best_any[5], best_any[6]
                )
            )
            valid_text = "none" if best_valid is None else (
                "score={:.3f},template={},size={:.0f}x{:.0f},distance={:.2f}m".format(
                    best_valid[0], best_valid[1], best_valid[4], best_valid[5], best_valid[6]
                )
            )
            raw_std, processed_std, processed_mean = self.ring_luma_stats
            self.get_logger().info(
                "RING_DIAG result={} best_any=[{}] best_in_range=[{}] "
                "score_min={:.2f} distance_max={:.2f}m out_of_range_scales={} "
                "hough_count={} hough_candidates=[{}] clahe_gray_std={:.1f}->{:.1f} mean={:.1f}".format(
                    method, any_text, valid_text, self.ring_min_score, self.ring_max_distance,
                    out_of_range, hough_count, ";".join(hough_details) or "none",
                    raw_std, processed_std, processed_mean,
                )
            )
        return result

    def image_callback(self, message):
        if self.active_target_id == 255:
            return
        if self.simulation_mode:
            stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
            if stamp_ns and self.last_image_stamp_ns:
                if stamp_ns - self.last_image_stamp_ns < self.processing_period_ns:
                    return
            if stamp_ns:
                self.last_image_stamp_ns = stamp_ns
        else:
            now_wall_ns = time.monotonic_ns()
            if self.last_image_wall_ns and now_wall_ns - self.last_image_wall_ns < self.processing_period_ns:
                return
            self.last_image_wall_ns = now_wall_ns
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except Exception as error:
            self.get_logger().error("cv_bridge image conversion failed: {}".format(error))
            return
        if not self.simulation_mode:
            self._image_callback_real(message, image)
            return
        image = self._prepare_undistort(image)
        ring_active = not self.simulation_mode or self.active_target_id in (None, 0)
        raw_gray_std = float(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY).std()) if ring_active else 0.0
        preprocess_started = time.perf_counter()
        image = preprocess_illumination(
            image,
            self.illumination_clahe,
            self.illumination_enabled,
            self.illumination_target_luma,
        )
        preprocess_ms = (time.perf_counter() - preprocess_started) * 1000.0
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        if ring_active:
            self.ring_luma_stats = (raw_gray_std, float(gray.std()), float(gray.mean()))
        annotated = None if self.simulation_mode else image.copy()
        output = MarkerArray()
        corners, ids, _rejected = detect_aruco(
            gray, self.dictionary, self.detector_parameters, self.aruco_detector
        )
        aruco_items = []
        if ids is not None and len(ids):
            for index, raw_id in enumerate(ids.flatten()):
                target_id = int(raw_id)
                if target_id not in range(1, 9):
                    continue
                ok, rvec, tvec = cv2.solvePnP(
                    self.tag_object_points,
                    np.asarray(corners[index], dtype=np.float64).reshape(4, 2),
                    self.camera_matrix,
                    self.distortion,
                    flags=cv2.SOLVEPNP_IPPE_SQUARE,
                )
                if not ok:
                    continue
                tx, ty, tz = tvec.reshape(3)
                if not self.simulation_mode and not 0.4 <= tz <= 3.0:
                    continue
                output.markers.append(self._marker(target_id, message.header.stamp, tx, ty, tz, self.tag_size, (0.15, 0.85, 0.25)))
                if annotated is not None:
                    aruco_items.append((corners[index], target_id, tx, ty, tz))
                    cv2.drawFrameAxes(annotated, self.camera_matrix, self.distortion, rvec, tvec, self.tag_size * 0.45)

        ring = None
        now_wall = time.monotonic()
        ring_stage_allowed = self.active_target_id in (None, 0)
        ring_rate_allowed = (
            self.simulation_mode or now_wall - self.last_real_ring_wall >= 0.2
        )
        if ring_stage_allowed and ring_rate_allowed:
            ring = self._ring_detection(gray, image)
            if not self.simulation_mode:
                self.last_real_ring_wall = now_wall
        if ring is not None:
            px, py, lateral, vertical, distance, score = ring
            output.markers.append(self._marker(0, message.header.stamp, lateral, vertical, distance, 0.45, (0.95, 0.35, 0.15)))
        if annotated is not None:
            draw_detection_overlay(
                annotated, self.cx, self.cy, aruco_items, ring, self.draw_top_left_hud
            )
        self.detections_pub.publish(output)
        self.get_logger().debug(
            "TIMING target_preprocess_ms={:.2f} enabled={}".format(
                preprocess_ms, self.illumination_enabled
            )
        )
        if annotated is not None:
            try:
                annotated_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                annotated_msg.header = message.header
                self.image_pub.publish(annotated_msg)
            except Exception as error:
                self.get_logger().warning("Could not publish detection preview: {}".format(error))

    def _image_callback_real(self, message, raw_image):
        gray = cv2.cvtColor(raw_image, cv2.COLOR_BGR2GRAY)
        gray = self._prepare_gray_undistort(gray)
        if self.active_target_id == 0:
            corners, ids = [], None
        elif self.active_target_id is None or 1 <= self.active_target_id <= 8:
            corners, ids = self._detect_real_markers(gray)
        else:
            corners, ids = [], None
        output = MarkerArray()
        aruco_items = []
        if ids is not None and len(ids) > 0:
            for index, raw_id in enumerate(ids.flatten()):
                target_id = int(raw_id)
                if target_id == 0:
                    continue
                if self.active_target_id is not None:
                    if 1 <= self.active_target_id <= 5 and target_id not in range(1, 6):
                        continue
                    if 6 <= self.active_target_id <= 8 and target_id not in range(6, 9):
                        continue
                if self.aruco_pose_mode == "fixed_distance":
                    pose = self._solve_real_marker_pose_fixed_distance(
                        corners[index], target_id
                    )
                else:
                    pose = self._solve_real_marker_pose(corners[index])
                if pose is None:
                    continue
                rvec, tvec, tx, ty, tz, _reprojection_rms = pose
                output.markers.append(self._marker(
                    target_id, message.header.stamp, tx, ty, tz,
                    self.tag_size, (0.15, 0.85, 0.25),
                ))
                aruco_items.append((corners[index], target_id, tx, ty, tz, rvec, tvec))

        ring = None
        ring_stamp = message.header.stamp
        now_wall = time.monotonic()
        ring_allowed = self.active_target_id in (None, 0)
        if not ring_allowed:
            self._last_real_ring = None
            self._last_real_ring_stamp = None
            self._last_real_ring_valid_wall = 0.0
            self._last_real_ring_matched_width = 0.0
            self._last_real_ring_full_search_wall = 0.0
        elif (
            self._last_real_ring is not None
            and now_wall - self._last_real_ring_valid_wall <= 0.5
            and self._last_real_ring_matched_width > 0.0
        ):
            ring = self._ring_detection(
                gray,
                raw_image,
                roi_hint=(
                    self._last_real_ring[0],
                    self._last_real_ring[1],
                    self._last_real_ring_matched_width,
                ),
            )
            if ring is not None:
                self._last_real_ring = ring
                self._last_real_ring_stamp = message.header.stamp
                self._last_real_ring_valid_wall = now_wall
            else:
                ring = self._last_real_ring
                ring_stamp = self._last_real_ring_stamp or message.header.stamp
        elif now_wall - self._last_real_ring_full_search_wall >= 0.2:
            ring = self._ring_detection(gray, raw_image)
            if ring is not None:
                self._last_real_ring = ring
                self._last_real_ring_stamp = message.header.stamp
                self._last_real_ring_valid_wall = now_wall
        elif (
            self._last_real_ring is not None
            and now_wall - self._last_real_ring_valid_wall <= 0.5
        ):
            ring = self._last_real_ring
            ring_stamp = self._last_real_ring_stamp or message.header.stamp
        if ring is not None:
            _px, _py, lateral, vertical, distance, _score = ring
            output.markers.append(self._marker(
                0, ring_stamp, lateral, vertical, distance,
                0.45, (0.95, 0.35, 0.15),
            ))
        self.detections_pub.publish(output)

        if (self.image_pub.get_subscription_count() > 0
                and now_wall - self._last_preview_wall >= self._preview_period):
            preview = self._prepare_undistort(raw_image).copy()
            aim_target_id = self.active_target_id if self.active_target_id is not None else 0
            aim_u, aim_v = self._aim_center_for_target(aim_target_id)
            preview_items = [(c, marker_id, tx, ty, tz) for c, marker_id, tx, ty, tz, _r, _t in aruco_items]
            draw_detection_overlay(
                preview, aim_u, aim_v, preview_items, ring, self.draw_top_left_hud
            )
            try:
                preview_msg = self.bridge.cv2_to_imgmsg(preview, encoding="bgr8")
                preview_msg.header = message.header
                self.image_pub.publish(preview_msg)
                self._last_preview_wall = now_wall
            except Exception as error:
                self.get_logger().warning("Could not publish detection preview: {}".format(error))


def main(args=None):
    rclpy.init(args=args)
    node = TargetDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
