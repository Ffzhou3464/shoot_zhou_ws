#!/usr/bin/env python3
"""Add sensor and actuator imperfections to the realistic simulation path."""

import copy
import math
import random
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu


class SimulationDisturbance(Node):
    def __init__(self):
        super().__init__("simulation_disturbance")
        self.declare_parameter("seed", 42)
        self.declare_parameter("gyro_bias_z", 0.004)
        self.declare_parameter("gyro_noise_std", 0.008)
        self.declare_parameter("yaw_noise_std", 0.008)
        self.declare_parameter("cmd_delay_s", 0.06)
        self.declare_parameter("cmd_lag_tau_s", 0.05)
        self.declare_parameter("linear_deadzone", 0.005)
        self.declare_parameter("angular_deadzone", 0.01)
        self.rng = random.Random(int(self.get_parameter("seed").value))
        self.gyro_bias_z = float(self.get_parameter("gyro_bias_z").value)
        self.gyro_noise_std = float(self.get_parameter("gyro_noise_std").value)
        self.yaw_noise_std = float(self.get_parameter("yaw_noise_std").value)
        self.cmd_delay_s = float(self.get_parameter("cmd_delay_s").value)
        self.cmd_lag_tau_s = float(self.get_parameter("cmd_lag_tau_s").value)
        self.linear_deadzone = float(self.get_parameter("linear_deadzone").value)
        self.angular_deadzone = float(self.get_parameter("angular_deadzone").value)
        if self.cmd_delay_s < 0.0 or self.cmd_lag_tau_s < 0.0:
            raise ValueError("cmd_delay_s and cmd_lag_tau_s must be non-negative")

        self.imu_pub = self.create_publisher(Imu, "/imu/data", 10)
        self.create_subscription(Imu, "/sim/raw_imu", self.on_imu, 10)
        self.cmd_queue = deque()
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.cmd_pub = self.create_publisher(Twist, "/sim/cmd_vel_delayed", 10)
        self.last_timer_ns = None
        self.delayed_twist = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.create_timer(1.0 / 50.0, self.publish_delayed_cmd)
        self.get_logger().info(
            "Simulation disturbances enabled: imu bias={:.4f} rad/s, cmd delay={:.3f}s, lag tau={:.3f}s".format(
                self.gyro_bias_z, self.cmd_delay_s, self.cmd_lag_tau_s
            )
        )

    def on_imu(self, message):
        noisy = copy.deepcopy(message)
        yaw_noise = self.rng.gauss(0.0, self.yaw_noise_std)
        half = 0.5 * yaw_noise
        cosine = math.cos(half)
        sine = math.sin(half)
        q = message.orientation
        noisy.orientation.x = cosine * q.x - sine * q.y
        noisy.orientation.y = cosine * q.y + sine * q.x
        noisy.orientation.z = cosine * q.z + sine * q.w
        noisy.orientation.w = cosine * q.w - sine * q.z
        # A small deterministic-seed random walk models changing gyro zero bias.
        self.gyro_bias_z += self.rng.gauss(0.0, 0.00001)
        noisy.angular_velocity.z += self.gyro_bias_z + self.rng.gauss(
            0.0, self.gyro_noise_std
        )
        noisy.orientation_covariance = [0.0] * 9
        noisy.orientation_covariance[0] = 0.01
        noisy.orientation_covariance[4] = 0.01
        noisy.orientation_covariance[8] = self.yaw_noise_std * self.yaw_noise_std
        noisy.angular_velocity_covariance = [0.0] * 9
        noisy.angular_velocity_covariance[0] = 0.01
        noisy.angular_velocity_covariance[4] = 0.01
        noisy.angular_velocity_covariance[8] = (
            self.gyro_noise_std * self.gyro_noise_std
            + self.gyro_bias_z * self.gyro_bias_z
        )
        noisy.linear_acceleration_covariance = [0.0] * 9
        noisy.linear_acceleration_covariance[0] = 0.05
        noisy.linear_acceleration_covariance[4] = 0.05
        noisy.linear_acceleration_covariance[8] = 0.05
        self.imu_pub.publish(noisy)

    def on_cmd_vel(self, message):
        now_ns = self.get_clock().now().nanoseconds
        self.cmd_queue.append(
            (
                now_ns,
                (
                    message.linear.x,
                    message.linear.y,
                    message.linear.z,
                    message.angular.x,
                    message.angular.y,
                    message.angular.z,
                ),
            )
        )

    def publish_delayed_cmd(self):
        now_ns = self.get_clock().now().nanoseconds
        cutoff_ns = now_ns - int(self.cmd_delay_s * 1e9)
        while len(self.cmd_queue) > 1 and self.cmd_queue[1][0] <= cutoff_ns:
            self.cmd_queue.popleft()
        desired = [0.0] * 6
        if self.cmd_queue and self.cmd_queue[0][0] <= cutoff_ns:
            desired = list(self.cmd_queue[0][1])

        for index in (0, 1, 2):
            if abs(desired[index]) <= self.linear_deadzone:
                desired[index] = 0.0
        for index in (3, 4, 5):
            if abs(desired[index]) <= self.angular_deadzone:
                desired[index] = 0.0

        if self.last_timer_ns is None:
            dt = 1.0 / 50.0
        else:
            dt = max(0.0, (now_ns - self.last_timer_ns) / 1e9)
        self.last_timer_ns = now_ns
        if self.cmd_lag_tau_s == 0.0:
            alpha = 1.0
        else:
            alpha = dt / (self.cmd_lag_tau_s + dt)
        for index, target in enumerate(desired):
            self.delayed_twist[index] += alpha * (target - self.delayed_twist[index])
            if index < 3 and abs(self.delayed_twist[index]) <= self.linear_deadzone:
                self.delayed_twist[index] = 0.0
            elif index >= 3 and abs(self.delayed_twist[index]) <= self.angular_deadzone:
                self.delayed_twist[index] = 0.0

        output = Twist()
        output.linear.x, output.linear.y, output.linear.z = self.delayed_twist[:3]
        output.angular.x, output.angular.y, output.angular.z = self.delayed_twist[3:]
        self.cmd_pub.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = SimulationDisturbance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
