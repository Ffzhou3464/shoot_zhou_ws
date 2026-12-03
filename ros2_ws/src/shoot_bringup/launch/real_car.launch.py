from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("shoot_bringup"))
    driver_share = Path(get_package_share_directory("abot_driver_ros2"))
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    vision_share = Path(get_package_share_directory("shoot_vision_ros2"))

    hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(driver_share / "launch" / "hardware.launch.py")),
        launch_arguments={
            "base_port": LaunchConfiguration("base_port"),
            "shoot_port": LaunchConfiguration("shoot_port"),
            "perform_calibration": LaunchConfiguration("perform_calibration"),
            "imu_calibration_file": LaunchConfiguration("imu_calibration_file"),
            "use_shooter": LaunchConfiguration("use_shooter"),
            "use_ekf": LaunchConfiguration("use_ekf"),
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_hardware")),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_share / "launch" / "bringup_launch.py")),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": str(bringup_share / "config" / "nav2_params_real.yaml"),
            "slam_params_file": str(bringup_share / "config" / "slam_toolbox.yaml"),
            "use_sim_time": "false",
            "slam": LaunchConfiguration("use_slam"),
            "autostart": "true",
            "use_composition": "False",
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_navigation")),
    )
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(vision_share / "launch" / "vision.launch.py")),
        launch_arguments={
            "use_sim_time": "false",
            "clue_service": "true",
            "target_detection": "true",
            "calibrate_camera_info": "false",
            "simulation_mode": "false",
            "target_processing_rate": "50.0",
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_vision")),
    )

    lidar = Node(
        package="rplidar_ros",
        executable="rplidar_composition",
        name="rplidar_node",
        output="screen",
        parameters=[{
            "serial_port": LaunchConfiguration("serial_port"),
            "serial_baudrate": ParameterValue(
                LaunchConfiguration("serial_baudrate"), value_type=int
            ),
            "frame_id": LaunchConfiguration("lidar_frame"),
            "inverted": False,
            "angle_compensate": True,
        }],
        condition=IfCondition(LaunchConfiguration("use_lidar")),
    )
    camera = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="v4l2_camera",
        output="screen",
        parameters=[{
            "video_device": LaunchConfiguration("video_device"),
            "image_size": [640, 480],
        }],
        remappings=[
            ("image_raw", "/camera/image_raw"),
            ("camera_info", "/camera/camera_info"),
        ],
        condition=IfCondition(LaunchConfiguration("use_camera")),
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            str(bringup_share / "config" / "fastdds_local_shm.xml"),
        ),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("use_hardware", default_value="true"),
        DeclareLaunchArgument("use_navigation", default_value="true"),
        DeclareLaunchArgument("use_vision", default_value="true"),
        DeclareLaunchArgument("perform_calibration", default_value="false"),
        DeclareLaunchArgument("imu_calibration_file", default_value=(
            "/ws/real_maps/imu_calibration.yaml"
            if Path("/ws/real_maps").is_dir()
            else str(Path.home() / ".ros" / "imu_calibration.yaml")
        )),
        DeclareLaunchArgument("use_shooter", default_value="true"),
        DeclareLaunchArgument("use_ekf", default_value="true"),
        DeclareLaunchArgument("base_port", default_value="/dev/abot"),
        DeclareLaunchArgument("shoot_port", default_value="/dev/shoot"),
        DeclareLaunchArgument("use_lidar", default_value="true"),
        DeclareLaunchArgument("serial_port", default_value="/dev/rplidar"),
        DeclareLaunchArgument("serial_baudrate", default_value="115200"),
        DeclareLaunchArgument("lidar_frame", default_value="laser_link"),
        DeclareLaunchArgument("use_camera", default_value="true"),
        DeclareLaunchArgument("video_device", default_value="/dev/video0"),
        DeclareLaunchArgument("use_slam", default_value="false"),
        hardware_launch,
        lidar,
        camera,
        navigation,
        vision,
    ])
