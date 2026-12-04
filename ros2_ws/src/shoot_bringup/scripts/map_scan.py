#!/usr/bin/env python3
"""Publish a simulation-only LaserScan ray-cast against the static shoot map."""

import math
import random
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from map_io import parse_map_yaml, read_pgm


class StaticMapScan(Node):
    def __init__(self):
        super().__init__("static_map_scan")
        default_yaml = str(Path(get_package_share_directory("shoot_bringup")) / "maps" / "shoot.yaml")
        self.declare_parameter("map_yaml", default_yaml)
        self.declare_parameter("odom_topic", "/sim/ground_truth_odom")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("frame_id", "laser_link")
        self.declare_parameter("update_rate", 10.0)
        self.declare_parameter("range_min", 0.1)
        self.declare_parameter("range_max", 12.0)
        self.declare_parameter("samples", 180)
        self.declare_parameter("angle_min", -3.14)
        self.declare_parameter("angle_max", 3.14)
        # base_footprint -> base_link (0.04 m) -> laser_link (0.06 m)
        self.declare_parameter("laser_x", 0.10)
        self.declare_parameter("laser_y", 0.0)
        self.declare_parameter("map_offset_x", 0.0)
        self.declare_parameter("map_offset_y", 0.0)
        self.declare_parameter("map_offset_yaw", 0.0)
        self.declare_parameter("noise_enabled", False)
        self.declare_parameter("seed", 42)
        self.declare_parameter("range_noise_std", 0.015)
        self.declare_parameter("dropout_prob", 0.03)
        self.declare_parameter("outlier_prob", 0.005)
        self.declare_parameter("extrinsic_x_err", 0.005)
        self.declare_parameter("extrinsic_y_err", 0.005)
        self.declare_parameter("extrinsic_yaw_err", 0.01)

        map_yaml = Path(self.get_parameter("map_yaml").value)
        (
            self.resolution,
            self.origin_x,
            self.origin_y,
            occupied_threshold,
            negate,
            image_path,
        ) = parse_map_yaml(map_yaml)
        self.width, self.height, pixels = read_pgm(image_path)
        self.occupied = bytearray(self.width * self.height)
        for map_y in range(self.height):
            image_row = self.height - 1 - map_y
            for map_x in range(self.width):
                gray = pixels[image_row * self.width + map_x]
                probability = gray / 255.0 if negate else 1.0 - gray / 255.0
                self.occupied[map_y * self.width + map_x] = probability > occupied_threshold

        self.odom = None
        self.samples = int(self.get_parameter("samples").value)
        self.angle_min = float(self.get_parameter("angle_min").value)
        self.angle_max = float(self.get_parameter("angle_max").value)
        self.range_min = float(self.get_parameter("range_min").value)
        self.range_max = float(self.get_parameter("range_max").value)
        self.laser_x = float(self.get_parameter("laser_x").value)
        self.laser_y = float(self.get_parameter("laser_y").value)
        self.map_offset_x = float(self.get_parameter("map_offset_x").value)
        self.map_offset_y = float(self.get_parameter("map_offset_y").value)
        self.map_offset_yaw = float(self.get_parameter("map_offset_yaw").value)
        self.update_rate = float(self.get_parameter("update_rate").value)
        self.noise_enabled = bool(self.get_parameter("noise_enabled").value)
        self.range_noise_std = float(self.get_parameter("range_noise_std").value)
        self.dropout_prob = float(self.get_parameter("dropout_prob").value)
        self.outlier_prob = float(self.get_parameter("outlier_prob").value)
        self.rng = random.Random(int(self.get_parameter("seed").value))
        self.extrinsic_x_offset = 0.0
        self.extrinsic_y_offset = 0.0
        self.extrinsic_yaw_offset = 0.0
        if self.noise_enabled:
            if not 0.0 <= self.dropout_prob <= 1.0 or not 0.0 <= self.outlier_prob <= 1.0:
                raise ValueError("dropout_prob and outlier_prob must be in [0, 1]")
            self.extrinsic_x_offset = self.rng.gauss(
                0.0, float(self.get_parameter("extrinsic_x_err").value)
            )
            self.extrinsic_y_offset = self.rng.gauss(
                0.0, float(self.get_parameter("extrinsic_y_err").value)
            )
            self.extrinsic_yaw_offset = self.rng.gauss(
                0.0, float(self.get_parameter("extrinsic_yaw_err").value)
            )
        if self.samples < 2 or self.range_min <= 0 or self.range_max <= self.range_min or self.update_rate <= 0:
            raise ValueError("Invalid static map scan dimensions or rates")
        if self.angle_max <= self.angle_min:
            raise ValueError("angle_max must be greater than angle_min")
        angle_increment = (self.angle_max - self.angle_min) / (self.samples - 1)
        self.local_rays = [
            (math.cos(self.angle_min + index * angle_increment),
             math.sin(self.angle_min + index * angle_increment))
            for index in range(self.samples)
        ]

        self.scan_pub = self.create_publisher(
            LaserScan, str(self.get_parameter("scan_topic").value), 10
        )
        self.create_subscription(Odometry, str(self.get_parameter("odom_topic").value), self.odom_callback, 10)
        self.create_timer(1.0 / self.update_rate, self.publish_scan)
        self.get_logger().info(
            "Map-based simulation scan enabled from {}; this is not a physical or Gazebo GPU lidar reading".format(
                map_yaml
            )
        )

    def odom_callback(self, msg):
        self.odom = msg

    def cell_occupied(self, cell_x, cell_y):
        if cell_x < 0 or cell_x >= self.width or cell_y < 0 or cell_y >= self.height:
            return None
        return self.occupied[cell_y * self.width + cell_x] != 0

    def raycast(self, x0, y0, direction_x, direction_y):
        cell_x = math.floor((x0 - self.origin_x) / self.resolution)
        cell_y = math.floor((y0 - self.origin_y) / self.resolution)
        occupied = self.cell_occupied(cell_x, cell_y)
        if occupied is None:
            return self.range_max
        if occupied:
            return self.range_min

        if direction_x > 0.0:
            step_x = 1
            boundary_x = self.origin_x + (cell_x + 1) * self.resolution
            next_x = (boundary_x - x0) / direction_x
            delta_x = self.resolution / direction_x
        elif direction_x < 0.0:
            step_x = -1
            boundary_x = self.origin_x + cell_x * self.resolution
            next_x = (boundary_x - x0) / direction_x
            delta_x = -self.resolution / direction_x
        else:
            step_x = 0
            next_x = math.inf
            delta_x = math.inf

        if direction_y > 0.0:
            step_y = 1
            boundary_y = self.origin_y + (cell_y + 1) * self.resolution
            next_y = (boundary_y - y0) / direction_y
            delta_y = self.resolution / direction_y
        elif direction_y < 0.0:
            step_y = -1
            boundary_y = self.origin_y + cell_y * self.resolution
            next_y = (boundary_y - y0) / direction_y
            delta_y = -self.resolution / direction_y
        else:
            step_y = 0
            next_y = math.inf
            delta_y = math.inf

        while True:
            if next_x <= next_y:
                distance = next_x
                cell_x += step_x
                next_x += delta_x
            else:
                distance = next_y
                cell_y += step_y
                next_y += delta_y
            if distance > self.range_max:
                return self.range_max
            occupied = self.cell_occupied(cell_x, cell_y)
            if occupied is None:
                return self.range_max
            if occupied:
                return max(self.range_min, distance)
        return self.range_max

    def publish_scan(self):
        if self.odom is None:
            return

        pose = self.odom.pose.pose
        q = pose.orientation
        odom_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        offset_cos = math.cos(self.map_offset_yaw)
        offset_sin = math.sin(self.map_offset_yaw)
        map_x = self.map_offset_x + offset_cos * pose.position.x - offset_sin * pose.position.y
        map_y = self.map_offset_y + offset_sin * pose.position.x + offset_cos * pose.position.y
        yaw = self.map_offset_yaw + odom_yaw + self.extrinsic_yaw_offset
        yaw_cos = math.cos(yaw)
        yaw_sin = math.sin(yaw)
        laser_x = self.laser_x + self.extrinsic_x_offset
        laser_y = self.laser_y + self.extrinsic_y_offset
        sensor_x = map_x + yaw_cos * laser_x - yaw_sin * laser_y
        sensor_y = map_y + yaw_sin * laser_x + yaw_cos * laser_y
        angle_increment = (self.angle_max - self.angle_min) / (self.samples - 1)

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = str(self.get_parameter("frame_id").value)
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / self.update_rate
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = []
        for ray_x, ray_y in self.local_rays:
            measured_range = self.raycast(
                sensor_x,
                sensor_y,
                yaw_cos * ray_x - yaw_sin * ray_y,
                yaw_sin * ray_x + yaw_cos * ray_y,
            )
            if self.noise_enabled:
                if self.rng.random() < self.dropout_prob:
                    measured_range = math.inf
                elif self.rng.random() < self.outlier_prob:
                    measured_range = self.range_min + self.rng.random() * min(
                        0.5, self.range_max - self.range_min
                    )
                elif measured_range < self.range_max:
                    measured_range += self.rng.gauss(0.0, self.range_noise_std)
                    measured_range = max(self.range_min, min(self.range_max, measured_range))
            scan.ranges.append(measured_range)
        self.scan_pub.publish(scan)


def main():
    rclpy.init()
    node = StaticMapScan()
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
