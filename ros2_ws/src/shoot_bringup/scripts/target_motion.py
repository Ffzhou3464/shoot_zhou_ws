#!/usr/bin/env python3
"""Drive the simulation target joints from simulation time."""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Float64MultiArray


class TargetMotion(Node):
    def __init__(self):
        super().__init__("shoot_target_motion")
        self.declare_parameter("rotation_speed", 1.0)
        self.declare_parameter("moving_speed", 0.25)
        self.declare_parameter("moving_travel", 0.15)
        self.declare_parameter("update_rate", 30.0)
        self.rotation_speed = float(self.get_parameter("rotation_speed").value)
        self.moving_speed = float(self.get_parameter("moving_speed").value)
        self.moving_travel = float(self.get_parameter("moving_travel").value)
        self.update_rate = float(self.get_parameter("update_rate").value)
        if self.moving_travel <= 0.0 or self.moving_speed < 0.0 or self.update_rate <= 0.0:
            raise ValueError("moving_travel and update_rate must be positive; moving_speed cannot be negative")
        self.rotating_pub = self.create_publisher(
            Float64, "/model/shoot_rotating_target/joint/rotor_joint/cmd_vel", 10
        )
        self.moving_pub = self.create_publisher(
            Float64, "/model/shoot_moving_target/joint/moving_slide/cmd_vel", 10
        )
        self.state_pub = self.create_publisher(Float64MultiArray, "/shoot_sim/target_state", 10)
        self.start_time = None
        self.create_timer(1.0 / self.update_rate, self.update)

    def update(self):
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return
        if self.start_time is None:
            self.start_time = now
        elapsed = (now - self.start_time).nanoseconds / 1e9
        angular = Float64()
        angular.data = self.rotation_speed
        self.rotating_pub.publish(angular)
        moving = Float64()
        if self.moving_speed == 0.0:
            moving.data = 0.0
        else:
            omega = self.moving_speed / self.moving_travel
            moving.data = self.moving_speed * math.cos(omega * elapsed)
        self.moving_pub.publish(moving)
        state = Float64MultiArray()
        moving_offset = (
            0.0 if self.moving_speed == 0.0
            else self.moving_travel * math.sin(self.moving_speed / self.moving_travel * elapsed)
        )
        state.data = [self.rotation_speed * elapsed, moving_offset, elapsed]
        self.state_pub.publish(state)


def main(args=None):
    rclpy.init(args=args)
    node = TargetMotion()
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
