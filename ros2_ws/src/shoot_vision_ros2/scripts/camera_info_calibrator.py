#!/usr/bin/env python3
"""Publish the original camera calibration for Gazebo-rendered images."""

from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo


class CameraInfoCalibrator(Node):
    def __init__(self):
        super().__init__("shoot_camera_info_calibrator")
        share = Path(get_package_share_directory("shoot_vision_ros2"))
        self.declare_parameter(
            "calibration_file", str(share / "config" / "camera_calibration.yaml")
        )
        self.declare_parameter("source_topic", "/camera/gz_camera_info")
        self.declare_parameter("target_topic", "/camera/camera_info")
        calibration_file = Path(str(self.get_parameter("calibration_file").value))
        with calibration_file.open("r", encoding="utf-8") as stream:
            calibration = yaml.safe_load(stream)
        self.width = int(calibration["image_width"])
        self.height = int(calibration["image_height"])
        self.distortion_model = str(calibration.get("distortion_model") or calibration["camera_model"])
        self.distortion = list(calibration["distortion_coefficients"]["data"])
        self.camera_matrix = list(calibration["camera_matrix"]["data"])
        self.rectification = list(calibration["rectification_matrix"]["data"])
        self.projection = list(calibration["projection_matrix"]["data"])
        if (
            len(self.distortion) != 5
            or len(self.camera_matrix) != 9
            or len(self.rectification) != 9
            or len(self.projection) != 12
        ):
            raise ValueError("Camera calibration matrix dimensions are invalid")
        self.publisher = self.create_publisher(
            CameraInfo, str(self.get_parameter("target_topic").value), 10
        )
        self.subscription = self.create_subscription(
            CameraInfo,
            str(self.get_parameter("source_topic").value),
            self.publish_calibrated_info,
            10,
        )
        self.get_logger().info(
            "Publishing {}x{} CameraInfo from {}".format(
                self.width,
                self.height,
                calibration_file,
            )
        )

    def publish_calibrated_info(self, source):
        if source.width != self.width or source.height != self.height:
            self.get_logger().error(
                "Image size {}x{} does not match calibration {}x{}".format(
                    source.width,
                    source.height,
                    self.width,
                    self.height,
                )
            )
            return
        output = CameraInfo()
        output.header = source.header
        output.width = self.width
        output.height = self.height
        output.distortion_model = self.distortion_model
        output.d = self.distortion
        output.k = self.camera_matrix
        output.r = self.rectification
        output.p = self.projection
        output.binning_x = source.binning_x
        output.binning_y = source.binning_y
        output.roi = source.roi
        self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = CameraInfoCalibrator()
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
