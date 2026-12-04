#!/usr/bin/env python3
from copy import deepcopy

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import LaserScan


def filter_scan(scan, min_x, max_x, min_y, max_y, filter_speckles=True, speckle_max_gap=0.15):
    """Return a copy with robot-body returns and isolated edge speckles removed."""
    ranges = np.asarray(scan.ranges, dtype=np.float64)
    filtered_ranges = ranges.copy()
    angles = (
        float(scan.angle_min)
        + np.arange(ranges.size, dtype=np.float64) * float(scan.angle_increment)
    )
    valid = (
        np.isfinite(ranges)
        & (ranges >= float(scan.range_min))
        & (ranges <= float(scan.range_max))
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
    filtered_ranges[indices[inside]] = float('nan')

    if filter_speckles and filtered_ranges.size >= 3 and speckle_max_gap > 0.0:
        valid_after = (
            np.isfinite(filtered_ranges)
            & (filtered_ranges >= float(scan.range_min))
            & (filtered_ranges <= float(scan.range_max))
        )
        prev_r = np.roll(filtered_ranges, 1)
        next_r = np.roll(filtered_ranges, -1)
        prev_ok = np.roll(valid_after, 1) & (np.abs(filtered_ranges - prev_r) <= speckle_max_gap)
        next_ok = np.roll(valid_after, -1) & (np.abs(filtered_ranges - next_r) <= speckle_max_gap)
        speckles = valid_after & (~prev_ok) & (~next_ok)
        filtered_ranges[speckles] = float('nan')

    filtered_scan = deepcopy(scan)
    filtered_scan.ranges = filtered_ranges.tolist()
    return filtered_scan


class ScanBoxFilter(Node):
    def __init__(self):
        super().__init__('scan_box_filter')
        input_topic = str(self.declare_parameter('input_topic', '/scan_raw').value)
        output_topic = str(self.declare_parameter('output_topic', '/scan').value)
        self.min_x = float(self.declare_parameter('min_x', -0.28).value)
        self.max_x = float(self.declare_parameter('max_x', 0.12).value)
        self.min_y = float(self.declare_parameter('min_y', -0.175).value)
        self.max_y = float(self.declare_parameter('max_y', 0.175).value)
        self.filter_speckles = bool(self.declare_parameter('filter_speckles', True).value)
        self.speckle_max_gap = float(self.declare_parameter('speckle_max_gap', 0.15).value)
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
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ScanBoxFilter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
