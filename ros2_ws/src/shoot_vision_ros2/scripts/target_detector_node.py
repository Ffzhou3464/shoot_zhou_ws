#!/usr/bin/env python3
"""ArUco and ring-target detector publishing camera-frame target poses."""

from pathlib import Path
import time

import cv2
cv2.setNumThreads(2)
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import UInt8
from visualization_msgs.msg import Marker, MarkerArray

from illumination import preprocess_illumination


def make_aruco_parameters():
    parameters = cv2.aruco.DetectorParameters()
    parameters.adaptiveThreshWinSizeMin = 5
    parameters.adaptiveThreshWinSizeMax = 31
    parameters.adaptiveThreshWinSizeStep = 6
    parameters.minMarkerPerimeterRate = 0.01
    parameters.maxMarkerPerimeterRate = 4.0
    parameters.maxErroneousBitsInBorderRate = 0.35
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    parameters.cornerRefinementWinSize = 5
    parameters.cornerRefinementMaxIterations = 30
    parameters.cornerRefinementMinAccuracy = 0.1
    return parameters


def detect_aruco(gray, dictionary, parameters):
    detector = cv2.aruco.ArucoDetector(dictionary, parameters)
    return detector.detectMarkers(gray)


def draw_detection_overlay(image, cx, cy, aruco_items, ring=None):
    center = (int(cx), int(cy))
    cv2.drawMarker(image, center, (255, 255, 0), cv2.MARKER_CROSS, 28, 2)
    for marker_corners, target_id, tx, tz in aruco_items:
        polygon = np.asarray(marker_corners, dtype=np.int32).reshape((-1, 1, 2))
        cv2.polylines(image, [polygon], True, (0, 255, 0), 4, cv2.LINE_AA)
        x, y = polygon.reshape((-1, 2))[0]
        label = "ID:{} dx:{:+.1f}cm z:{:.2f}m".format(target_id, tx * 100.0, tz)
        cv2.putText(
            image, label, (int(x), max(22, int(y) - 10)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 0), 2, cv2.LINE_AA,
        )
    if ring is not None:
        px, py, lateral, _vertical, _distance, score = ring
        cv2.circle(image, (int(px), int(py)), 8, (0, 165, 255), 2)
        cv2.putText(
            image, "RING dx:{:+.1f}cm {:.2f}".format(lateral * 100.0, score),
            (int(px) + 8, int(py)), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
            (0, 165, 255), 2, cv2.LINE_AA,
        )


class TargetDetector(Node):
    def __init__(self):
        super().__init__("shoot_target_detector")
        share = Path(get_package_share_directory("shoot_vision_ros2"))
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("camera_frame", "camera_optical_frame")
        self.declare_parameter("tag_size", 0.07)
        self.declare_parameter("ring_diameter", 0.45)
        self.declare_parameter("ring_min_score", 0.45)
        self.declare_parameter("ring_max_distance", 2.5)
        self.declare_parameter("processing_rate", 5.0)
        self.declare_parameter("illumination_preprocess", True)
        self.declare_parameter("illumination_clip_limit", 2.0)
        self.declare_parameter("illumination_grid_size", 8)
        self.declare_parameter("illumination_target_luma", 128.0)
        self.declare_parameter("simulation_mode", False)
        self.declare_parameter("undistort_image", True)
        self.bridge = CvBridge()
        self.fx, self.fy, self.cx, self.cy = 671.38664, 668.23485, 332.71825, 274.53603
        self.distortion = np.asarray([-0.496545, 0.234349, -0.012381, -0.004793, 0.0], dtype=np.float64)
        self.camera_matrix = self._make_camera_matrix()
        self.tag_size = float(self.get_parameter("tag_size").value)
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
        self.simulation_mode = bool(self.get_parameter("simulation_mode").value)
        self.undistort_image = bool(self.get_parameter("undistort_image").value)
        self.raw_camera_matrix = self.camera_matrix.copy()
        self.raw_distortion = self.distortion.copy()
        self.undistort_size = None
        self.undistort_map1 = None
        self.undistort_map2 = None
        self.active_target_id = 255 if self.simulation_mode else None
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector_parameters = make_aruco_parameters()
        self.ring_template = cv2.imread(str(share / "templates" / "52.png"), cv2.IMREAD_GRAYSCALE)
        if self.ring_template is None:
            raise FileNotFoundError("Installed grayscale ring target template 52.png is missing")
        texture_path = Path(get_package_share_directory("shoot_bringup")) / "models/shoot_ring_target/materials/textures/ring_target.png"
        simulated = cv2.imread(str(texture_path), cv2.IMREAD_GRAYSCALE)
        if simulated is None:
            raise FileNotFoundError("Simulated ring texture is missing: {}".format(texture_path))
        self.ring_templates = (
            [("sim_texture", simulated)]
            if self.simulation_mode
            else [("real_52", self.ring_template)]
        )
        self.detections_pub = self.create_publisher(MarkerArray, "/target/detections", 10)
        self.image_pub = self.create_publisher(Image, "/target/detection_image", 10)
        self.create_subscription(CameraInfo, self.camera_info_topic, self.camera_info, 10)
        self.create_subscription(
            Image,
            str(self.get_parameter("image_topic").value),
            self.image_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(UInt8, "/shoot_sim/target_id", self.target_callback, 10)
        self.get_logger().info(
            "Target detector ready: ArUco 4x4 IDs 1..8, tag_size={:.8f}m, "
            "and 52.png ring template".format(self.tag_size)
        )

    def target_callback(self, message):
        self.active_target_id = int(message.data)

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
        marker.scale.x = 0.012
        marker.scale.y = float(size)
        marker.scale.z = float(size)
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color[0], color[1], color[2], 0.9
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 250_000_000
        return marker

    def _ring_detection(self, gray, image):
        match_scale = 0.5
        search_image = cv2.resize(
            gray,
            (max(1, int(gray.shape[1] * match_scale)), max(1, int(gray.shape[0] * match_scale))),
            interpolation=cv2.INTER_AREA,
        )
        best_any = None
        best_valid = None
        out_of_range = 0
        for source_name, source in self.ring_templates:
            for size in (24, 32, 42, 54, 70, 90, 115, 145, 180, 220, 270, 320):
                width = int(size * match_scale)
                height = max(8, int(width * source.shape[0] / source.shape[1]))
                if width >= search_image.shape[1] or height >= search_image.shape[0]:
                    continue
                template = cv2.resize(source, (width, height), interpolation=cv2.INTER_AREA)
                scores = cv2.matchTemplate(search_image, template, cv2.TM_CCOEFF_NORMED)
                _, score, _, location = cv2.minMaxLoc(scores)
                full_width = width / match_scale
                full_height = height / match_scale
                distance = self.fx * self.ring_diameter / max(full_width, full_height)
                candidate = (
                    float(score), source_name,
                    (location[0] + width / 2.0) / match_scale,
                    (location[1] + height / 2.0) / match_scale,
                    full_width, full_height, distance,
                )
                if best_any is None or candidate[0] > best_any[0]:
                    best_any = candidate
                if distance > self.ring_max_distance:
                    out_of_range += 1
                    continue
                if best_valid is None or candidate[0] > best_valid[0]:
                    best_valid = candidate

        use_template = best_valid is not None and best_valid[0] >= self.ring_min_score
        hough_count = 0
        hough_details = []
        hough_valid = []
        circles = None
        if not use_template:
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
                    hough_valid.append((yellow_count, -abs(px-self.cx), px, py, radius, distance))
                hough_details.append(
                    "r={:.1f}:yellow={}:d={:.2f}:{}".format(radius, yellow_count, distance, reason)
                )

        result = None
        method = "none"
        if use_template:
            score, _source, px, py, width, height, distance = best_valid
            lateral = (px - self.cx) * distance / self.fx
            vertical = (py - self.cy) * distance / self.fy
            result = (px, py, lateral, vertical, distance, score)
            method = "template:{}".format(_source)
        elif hough_valid:
            yellow_count, _center_score, px, py, radius, distance = max(hough_valid)
            result = (
                px, py,
                (px-self.cx)*distance/self.fx,
                (py-self.cy)*distance/self.fy,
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
        if self.simulation_mode and self.active_target_id == 255:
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
            gray, self.dictionary, self.detector_parameters
        )
        aruco_items = []
        if ids is not None and len(ids):
            half = self.tag_size * 0.5
            object_points = np.asarray(
                [
                    [-half, half, 0.0],
                    [half, half, 0.0],
                    [half, -half, 0.0],
                    [-half, -half, 0.0],
                ],
                dtype=np.float64,
            )
            for index, raw_id in enumerate(ids.flatten()):
                target_id = int(raw_id)
                if target_id not in range(1, 9):
                    continue
                ok, rvec, tvec = cv2.solvePnP(
                    object_points,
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
                    aruco_items.append((corners[index], target_id, tx, tz))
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
            draw_detection_overlay(annotated, self.cx, self.cy, aruco_items, ring)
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
