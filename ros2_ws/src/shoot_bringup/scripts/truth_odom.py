#!/usr/bin/env python3
"""Publish local, body-frame odometry from Gazebo's world pose stream."""

import math
import random

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TruthOdometry(Node):
    def __init__(self):
        super().__init__("truth_odometry")
        self.origin = None
        self.previous = None
        self.dead_reckoning = [0.0, 0.0, 0.0]
        self.declare_parameter("noise_enabled", False)
        self.declare_parameter("seed", 42)
        self.declare_parameter("scale_x", 0.985)
        self.declare_parameter("scale_y", 0.92)
        self.declare_parameter("scale_yaw", 0.98)
        self.declare_parameter("cross_coupling_y_to_yaw", 0.04)
        self.declare_parameter("vel_noise_xy", 0.015)
        self.declare_parameter("vel_noise_yaw", 0.02)
        self.declare_parameter("yaw_drift_rate", 0.004)
        self.noise_enabled = bool(self.get_parameter("noise_enabled").value)
        self.scale_x = float(self.get_parameter("scale_x").value)
        self.scale_y = float(self.get_parameter("scale_y").value)
        self.scale_yaw = float(self.get_parameter("scale_yaw").value)
        self.cross_coupling_y_to_yaw = float(
            self.get_parameter("cross_coupling_y_to_yaw").value
        )
        self.vel_noise_xy = float(self.get_parameter("vel_noise_xy").value)
        self.vel_noise_yaw = float(self.get_parameter("vel_noise_yaw").value)
        self.yaw_drift_rate = float(self.get_parameter("yaw_drift_rate").value)
        self.rng = random.Random(int(self.get_parameter("seed").value))
        self.publisher = self.create_publisher(Odometry, "/wheel_odom", 10)
        self.create_subscription(
            Odometry, "/sim/ground_truth_odom", self.ground_truth_callback, 10
        )

    def ground_truth_callback(self, source):
        pose = source.pose.pose
        timestamp_ns = source.header.stamp.sec * 1_000_000_000 + source.header.stamp.nanosec
        current = (
            pose.position.x,
            pose.position.y,
            yaw_from_quaternion(pose.orientation),
            timestamp_ns,
        )

        if self.origin is None:
            self.origin = current
            self.previous = current
            self.get_logger().info(
                "Local odom origin captured at Gazebo spawn pose ({:.3f}, {:.3f}, {:.1f}deg)".format(
                    current[0], current[1], math.degrees(current[2])
                )
            )
            self.publish_odometry(source, 0.0, 0.0, 0.0)
            return

        previous = self.previous
        dt = (timestamp_ns - previous[3]) / 1_000_000_000.0
        if dt <= 0.0:
            return

        if self.noise_enabled:
            delta_yaw = wrap_angle(current[2] - previous[2])
            midpoint_yaw = previous[2] + 0.5 * delta_yaw
            dx = current[0] - previous[0]
            dy = current[1] - previous[1]
            midpoint_cos = math.cos(midpoint_yaw)
            midpoint_sin = math.sin(midpoint_yaw)
            velocity_x = (midpoint_cos * dx + midpoint_sin * dy) / dt
            velocity_y = (-midpoint_sin * dx + midpoint_cos * dy) / dt
            velocity_x = velocity_x * self.scale_x + self.rng.gauss(0.0, self.vel_noise_xy)
            velocity_y = velocity_y * self.scale_y + self.rng.gauss(0.0, self.vel_noise_xy)
            angular_z = (
                self.scale_yaw * delta_yaw / dt
                + self.cross_coupling_y_to_yaw * velocity_y
                + self.yaw_drift_rate
                + self.rng.gauss(0.0, self.vel_noise_yaw)
            )
            integrated_yaw = self.dead_reckoning[2] + angular_z * dt
            integrated_midpoint_yaw = self.dead_reckoning[2] + 0.5 * angular_z * dt
            odom_x = self.dead_reckoning[0] + (
                math.cos(integrated_midpoint_yaw) * velocity_x
                - math.sin(integrated_midpoint_yaw) * velocity_y
            ) * dt
            odom_y = self.dead_reckoning[1] + (
                math.sin(integrated_midpoint_yaw) * velocity_x
                + math.cos(integrated_midpoint_yaw) * velocity_y
            ) * dt
            odom_yaw = wrap_angle(integrated_yaw)
            self.dead_reckoning[:] = (odom_x, odom_y, odom_yaw)
            self.publish_odometry(
                source, odom_x, odom_y, odom_yaw, velocity_x, velocity_y, angular_z
            )
        else:
            origin_yaw = self.origin[2]
            origin_cos = math.cos(origin_yaw)
            origin_sin = math.sin(origin_yaw)
            map_dx = current[0] - self.origin[0]
            map_dy = current[1] - self.origin[1]
            odom_x = origin_cos * map_dx + origin_sin * map_dy
            odom_y = -origin_sin * map_dx + origin_cos * map_dy
            odom_yaw = wrap_angle(current[2] - origin_yaw)

            previous_dx = current[0] - previous[0]
            previous_dy = current[1] - previous[1]
            current_cos = math.cos(current[2])
            current_sin = math.sin(current[2])
            velocity_x = (current_cos * previous_dx + current_sin * previous_dy) / dt
            velocity_y = (current_cos * previous_dy - current_sin * previous_dx) / dt
            angular_z = wrap_angle(current[2] - previous[2]) / dt
            self.publish_odometry(
                source, odom_x, odom_y, odom_yaw, velocity_x, velocity_y, angular_z
            )
        self.previous = current

    def publish_odometry(self, source, x, y, yaw, velocity_x=0.0, velocity_y=0.0, angular_z=0.0):
        output = Odometry()
        output.header = source.header
        output.header.frame_id = "odom"
        output.child_frame_id = "base_footprint"
        output.pose.pose.position.x = x
        output.pose.pose.position.y = y
        output.pose.pose.orientation.z = math.sin(yaw * 0.5)
        output.pose.pose.orientation.w = math.cos(yaw * 0.5)
        output.twist.twist.linear.x = velocity_x
        output.twist.twist.linear.y = velocity_y
        output.twist.twist.angular.z = angular_z

        for index in (0, 7, 14, 21, 28, 35):
            output.pose.covariance[index] = 1_000_000.0
            output.twist.covariance[index] = 1_000_000.0
        if self.noise_enabled:
            output.pose.covariance[0] = 0.02
            output.pose.covariance[7] = 0.02
            output.pose.covariance[35] = 0.05
            output.twist.covariance[0] = 0.03
            output.twist.covariance[7] = 0.04
            output.twist.covariance[35] = 0.05
        else:
            for index in (0, 7, 35):
                output.pose.covariance[index] = 0.0001
            for index in (0, 7, 35):
                output.twist.covariance[index] = 0.01
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = TruthOdometry()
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
