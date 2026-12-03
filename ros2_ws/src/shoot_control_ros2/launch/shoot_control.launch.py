from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = Path(get_package_share_directory("shoot_control_ros2"))
    bringup_share = Path(get_package_share_directory("shoot_bringup"))
    fastdds_profile = bringup_share / "config" / "fastdds_local_shm.xml"
    mp3_dir = next(
        (
            parent / "src" / "robot_slam" / "mp3"
            for parent in (package_share, *package_share.parents)
            if (parent / "src" / "robot_slam" / "mp3").is_dir()
        ),
        Path(""),
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(fastdds_profile)),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("mock_clue", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("clue_settle", default_value="0.35"),
            DeclareLaunchArgument("navigation_timeout_sec", default_value="180.0"),
            DeclareLaunchArgument("vision_alignment", default_value="true"),
            DeclareLaunchArgument("vision_timeout_sec", default_value="20.0"),
            DeclareLaunchArgument("moving_fire_lead", default_value="0.0"),
            DeclareLaunchArgument("rotating_fire_lead", default_value="0.0"),
            DeclareLaunchArgument("omni_cruise_speed", default_value="0.68"),
            DeclareLaunchArgument("omni_corner_speed", default_value="0.34"),
            DeclareLaunchArgument("fast_omni_executor", default_value="true"),
            Node(
                package="shoot_control_ros2",
                executable="shoot_control_ros2",
                name="shoot_control_ros2",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "auto_start": ParameterValue(
                            LaunchConfiguration("auto_start"), value_type=bool
                        ),
                        "mock_clue": ParameterValue(
                            LaunchConfiguration("mock_clue"), value_type=bool
                        ),
                        "clue_settle": ParameterValue(
                            LaunchConfiguration("clue_settle"), value_type=float
                        ),
                        "navigation_timeout_sec": ParameterValue(
                            LaunchConfiguration("navigation_timeout_sec"), value_type=float
                        ),
                        "vision_alignment": ParameterValue(
                            LaunchConfiguration("vision_alignment"), value_type=bool
                        ),
                        "vision_timeout_sec": ParameterValue(
                            LaunchConfiguration("vision_timeout_sec"), value_type=float
                        ),
                        "moving_fire_lead": ParameterValue(
                            LaunchConfiguration("moving_fire_lead"), value_type=float
                        ),
                        "rotating_fire_lead": ParameterValue(
                            LaunchConfiguration("rotating_fire_lead"), value_type=float
                        ),
                        "omni_cruise_speed": ParameterValue(
                            LaunchConfiguration("omni_cruise_speed"), value_type=float
                        ),
                        "omni_corner_speed": ParameterValue(
                            LaunchConfiguration("omni_corner_speed"), value_type=float
                        ),
                        "fast_omni_executor": ParameterValue(
                            LaunchConfiguration("fast_omni_executor"), value_type=bool
                        ),
                        "mp3_dir": str(mp3_dir),
                    }
                ],
            ),
        ]
    )
