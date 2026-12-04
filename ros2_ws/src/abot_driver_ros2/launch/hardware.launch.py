from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("abot_driver_ros2"))
    calibration_file = (
        "/ws/real_maps/imu_calibration.yaml"
        if Path("/ws/real_maps").is_dir()
        else str(Path.home() / ".ros" / "imu_calibration.yaml")
    )
    model_share = Path(get_package_share_directory("abot_model"))
    urdf_file = model_share / "urdf" / "abot_model.urdf"
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{
            "robot_description": urdf_file.read_text(encoding="utf-8-sig"),
            "use_sim_time": False,
        }],
        output="screen",
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[{"use_sim_time": False}],
        output="screen",
    )
    camera_optical_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_optical_frame_publisher",
        arguments=[
            "--x", "0.08", "--y", "0", "--z", "0",
            "--roll", "-1.57079632679", "--pitch", "0", "--yaw", "-1.57079632679",
            "--frame-id", "camera_link", "--child-frame-id", "camera_optical_frame",
        ],
        parameters=[{"use_sim_time": False}],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("base_port", default_value="/dev/abot"),
        DeclareLaunchArgument("shoot_port", default_value="/dev/shoot"),
        DeclareLaunchArgument("fire_pulse_ms", default_value="180"),
        DeclareLaunchArgument("perform_calibration", default_value="false"),
        DeclareLaunchArgument("imu_calibration_file", default_value=calibration_file),
        DeclareLaunchArgument("use_shooter", default_value="true"),
        DeclareLaunchArgument("use_ekf", default_value="true"),
        robot_state_publisher,
        joint_state_publisher,
        camera_optical_tf,
        Node(
            package="abot_driver_ros2",
            executable="abot_base_driver",
            name="abot_base_driver",
            output="screen",
            parameters=[str(share / "config" / "driver.yaml"), {
                "use_sim_time": False,
                "serial_port": LaunchConfiguration("base_port"),
            }],
        ),
        Node(
            package="abot_driver_ros2",
            executable="abot_imu_filter",
            name="abot_imu_filter",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "perform_calibration": ParameterValue(
                    LaunchConfiguration("perform_calibration"), value_type=bool
                ),
                "calibration_duration_s": 60.0,
                "cutoff_hz": 25.0,
                "calibration_file": LaunchConfiguration("imu_calibration_file"),
            }],
        ),
        Node(
            package="abot_driver_ros2",
            executable="abot_shoot_driver",
            name="abot_shoot_driver",
            output="screen",
            parameters=[{
                "use_sim_time": False,
                "serial_port": LaunchConfiguration("shoot_port"),
                "baud_rate": 9600,
                "fire_pulse_ms": ParameterValue(
                    LaunchConfiguration("fire_pulse_ms"), value_type=int
                ),
            }],
            condition=IfCondition(LaunchConfiguration("use_shooter")),
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[str(share / "config" / "hardware_ekf.yaml"), {"use_sim_time": False}],
            remappings=[("odometry/filtered", "/odom")],
            condition=IfCondition(LaunchConfiguration("use_ekf")),
        ),
    ])
