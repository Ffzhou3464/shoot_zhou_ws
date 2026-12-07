#!/usr/bin/env python3
from copy import deepcopy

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
    start = None
    for idx in range(n):
        if not valid[idx]:
            if start is not None and (idx - start) >= min_pts:
                keep[start:idx] = True
            start = None
        elif start is None:
            start = idx
        elif not connected_prev[idx]:
            if (idx - start) >= min_pts:
                keep[start:idx] = True
            start = idx
    if start is not None and (n - start) >= min_pts:
        keep[start:n] = True

    if connected_prev[0] and valid[0] and valid[-1]:
        head = 0
        while head < n and valid[head] and (head == 0 or connected_prev[head]):
            head += 1
        tail = n - 1
        while tail > 0 and connected_prev[tail]:
            tail -= 1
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

    filtered_scan = deepcopy(scan)
    filtered_scan.ranges = filtered_ranges.tolist()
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
