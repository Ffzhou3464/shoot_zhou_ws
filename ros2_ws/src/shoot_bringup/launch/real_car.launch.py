from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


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
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(nav2_share / "launch" / "bringup_launch.py")),
        launch_arguments={
            "map": LaunchConfiguration("map"),
            "params_file": str(bringup_share / "config" / "nav2_params_real.yaml"),
            "use_sim_time": "false",
            "slam": "False",
            "autostart": "true",
            "use_composition": "False",
        }.items(),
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
    )

    return LaunchDescription([
        SetEnvironmentVariable(
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            str(bringup_share / "config" / "fastdds_local_shm.xml"),
        ),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("base_port", default_value="/dev/abot"),
        DeclareLaunchArgument("shoot_port", default_value="/dev/shoot"),
        hardware_launch,
        navigation,
        vision,
    ])
