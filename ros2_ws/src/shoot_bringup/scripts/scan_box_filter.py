#!/usr/bin/env python3

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan


def _filter_shadows(ranges, angle_increment, min_angle_deg, max_angle_deg, wrap_around):
    """Remove the farther return at adjacent beams that form a shadow edge."""
    n = ranges.size
    if n < 2:
        return

    first = ranges
    second = np.roll(ranges, -1)
    valid = np.isfinite(ranges) & (ranges > 0.0)
    pair_valid = valid & np.roll(valid, -1)
    if not wrap_around:
        pair_valid[-1] = False

    d_theta = abs(float(angle_increment))
    psi = np.abs(np.degrees(np.arctan2(
        second * np.sin(d_theta),
        first - second * np.cos(d_theta),
    )))
    shadow_edge = pair_valid & ((psi < min_angle_deg) | (psi > max_angle_deg))
    farther_first = shadow_edge & (first > second)
    farther_second = shadow_edge & (second > first)
    ranges[farther_first] = float('nan')
    ranges[np.roll(farther_second, 1)] = float('nan')


def _filter_speckles(
    ranges,
    angles,
    range_min,
    range_max,
    max_gap,
    min_cluster_size,
    wrap_around,
):
    """Remove isolated returns and small edge-burr clusters shorter than min_cluster_size."""
    valid = (
        np.isfinite(ranges)
        & (ranges >= range_min)
        & (ranges <= range_max)
    )
    safe_r = np.where(valid, ranges, 0.0)
    pts_x = safe_r * np.cos(angles)
    pts_y = safe_r * np.sin(angles)
    prev_r = np.roll(safe_r, 1)
    dist_prev = np.hypot(pts_x - np.roll(pts_x, 1), pts_y - np.roll(pts_y, 1))
    gap_limit = max_gap + 0.015 * np.minimum(safe_r, prev_r)
    connected_prev = valid & np.roll(valid, 1) & (dist_prev <= gap_limit)
    if not wrap_around:
        connected_prev[0] = False

    n = ranges.size
    keep = np.zeros(n, dtype=bool)
    min_pts = max(1, int(min_cluster_size))
    segment_starts = valid & np.r_[
        True, (~valid[:-1] | ~connected_prev[1:])
    ]
    segment_ends = valid & np.r_[
        (~valid[1:] | ~connected_prev[1:]), True
    ]
    starts = np.flatnonzero(segment_starts)
    ends = np.flatnonzero(segment_ends) + 1
    if starts.size:
        segment_sizes = ends - starts
        valid_indices = np.flatnonzero(valid)
        segment_ids = np.cumsum(segment_starts)[valid_indices] - 1
        keep[valid_indices] = segment_sizes[segment_ids] >= min_pts

    if connected_prev[0] and valid[0] and valid[-1]:
        head_breaks = np.flatnonzero(~valid[1:] | ~connected_prev[1:])
        head = int(head_breaks[0] + 1) if head_breaks.size else n
        tail_breaks = np.flatnonzero(~connected_prev[1:]) + 1
        tail = int(tail_breaks[-1]) if tail_breaks.size else 0
        if tail >= head and (head + (n - tail)) >= min_pts:
            keep[:head] = True
            keep[tail:] = True

    ranges[valid & (~keep)] = float('nan')


def filter_scan(
    scan,
    min_x,
    max_x,
    min_y,
    max_y,
    filter_speckles=True,
    speckle_max_gap=0.05,
    min_cluster_size=2,
    extra_boxes=None,
    filter_shadows=True,
    shadow_min_angle_deg=10.0,
    shadow_max_angle_deg=170.0,
):
    """Return a copy with robot-body returns and small isolated edge burrs removed."""
    ranges = np.asarray(scan.ranges, dtype=np.float64)
    filtered_ranges = ranges.copy()
    angles = (
        float(scan.angle_min)
        + np.arange(ranges.size, dtype=np.float64) * float(scan.angle_increment)
    )
    range_min = float(scan.range_min)
    range_max = float(scan.range_max)
    valid = (
        np.isfinite(ranges)
        & (ranges >= range_min)
        & (ranges <= range_max)
    )
    indices = np.flatnonzero(valid)
    x = ranges[indices] * np.cos(angles[indices])
    y = ranges[indices] * np.sin(angles[indices])
    inside = (
        (x >= min_x)
        & (x <= max_x)
        & (y >= min_y)
        & (y <= max_y)
    )
    for box_min_x, box_max_x, box_min_y, box_max_y in (extra_boxes or ()):
        inside |= (
            (x >= box_min_x)
            & (x <= box_max_x)
            & (y >= box_min_y)
            & (y <= box_max_y)
        )
    filtered_ranges[indices[inside]] = float('nan')

    if filter_shadows and filtered_ranges.size >= 3:
        wrap_around = abs(float(scan.angle_max) - float(scan.angle_min)) >= 6.0
        _filter_shadows(
            filtered_ranges,
            float(scan.angle_increment),
            float(shadow_min_angle_deg),
            float(shadow_max_angle_deg),
            wrap_around,
        )

    if filter_speckles and filtered_ranges.size >= 3 and speckle_max_gap > 0.0:
        wrap_around = abs(float(scan.angle_max) - float(scan.angle_min)) >= 6.0
        _filter_speckles(
            filtered_ranges,
            angles,
            range_min,
            range_max,
            float(speckle_max_gap),
            min_cluster_size,
            wrap_around,
        )

    filtered_scan = LaserScan()
    filtered_scan.header = scan.header
    filtered_scan.angle_min = scan.angle_min
    filtered_scan.angle_max = scan.angle_max
    filtered_scan.angle_increment = scan.angle_increment
    filtered_scan.time_increment = scan.time_increment
    filtered_scan.scan_time = scan.scan_time
    filtered_scan.range_min = scan.range_min
    filtered_scan.range_max = scan.range_max
    filtered_scan.ranges = filtered_ranges.tolist()
    filtered_scan.intensities = scan.intensities
    return filtered_scan


class ScanBoxFilter(Node):
    def __init__(self):
        super().__init__('scan_box_filter')
        input_topic = str(self.declare_parameter('input_topic', '/scan_raw').value)
        output_topic = str(self.declare_parameter('output_topic', '/scan').value)
        self.min_x = float(self.declare_parameter('min_x', -0.25).value)
        self.max_x = float(self.declare_parameter('max_x', 0.125).value)
        self.min_y = float(self.declare_parameter('min_y', -0.165).value)
        self.max_y = float(self.declare_parameter('max_y', 0.165).value)
        self.filter_speckles = bool(self.declare_parameter('filter_speckles', True).value)
        self.filter_shadows = bool(self.declare_parameter('filter_shadows', True).value)
        self.shadow_min_angle_deg = float(
            self.declare_parameter('shadow_min_angle_deg', 10.0).value
        )
        self.shadow_max_angle_deg = float(
            self.declare_parameter('shadow_max_angle_deg', 170.0).value
        )
        self.speckle_max_gap = float(self.declare_parameter('speckle_max_gap', 0.05).value)
        self.min_cluster_size = int(self.declare_parameter('min_cluster_size', 2).value)
        extra_min_x = float(self.declare_parameter('extra_min_x', 1.0).value)
        extra_max_x = float(self.declare_parameter('extra_max_x', -1.0).value)
        extra_min_y = float(self.declare_parameter('extra_min_y', 1.0).value)
        extra_max_y = float(self.declare_parameter('extra_max_y', -1.0).value)
        self.extra_boxes = (
            [(extra_min_x, extra_max_x, extra_min_y, extra_max_y)]
            if extra_min_x <= extra_max_x and extra_min_y <= extra_max_y
            else []
        )
        # RELIABLE serves all BEST_EFFORT SLAM/Nav2 subscribers and default RELIABLE tools over local SHM.
        output_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = self.create_publisher(LaserScan, output_topic, output_qos)
        self.subscription = self.create_subscription(
            LaserScan,
            input_topic,
            self.scan_callback,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'Filtering {input_topic} -> {output_topic} within '
            f'x=[{self.min_x}, {self.max_x}], y=[{self.min_y}, {self.max_y}]'
        )

    def scan_callback(self, scan):
        self.publisher.publish(
            filter_scan(
                scan,
                self.min_x,
                self.max_x,
                self.min_y,
                self.max_y,
                filter_speckles=self.filter_speckles,
                speckle_max_gap=self.speckle_max_gap,
                min_cluster_size=self.min_cluster_size,
                extra_boxes=self.extra_boxes,
                filter_shadows=self.filter_shadows,
                shadow_min_angle_deg=self.shadow_min_angle_deg,
                shadow_max_angle_deg=self.shadow_max_angle_deg,
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ScanBoxFilter()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
