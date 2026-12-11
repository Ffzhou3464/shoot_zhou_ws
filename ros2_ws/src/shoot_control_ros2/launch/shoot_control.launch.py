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
    mp3_dir = package_share / "mp3"

    return LaunchDescription(
        [
            SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(fastdds_profile)),
            DeclareLaunchArgument("auto_start", default_value="false"),
            DeclareLaunchArgument("start_trigger_file", default_value=""),
            DeclareLaunchArgument("mock_clue", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("clue_settle", default_value="0.25"),
            DeclareLaunchArgument("navigation_timeout_sec", default_value="45.0"),
            DeclareLaunchArgument("post_shot_dwell_sec", default_value="0.30"),
            DeclareLaunchArgument("allow_ring_blind_fire", default_value="false"),
            DeclareLaunchArgument("real_trim_pos_tolerance", default_value="0.020"),
            DeclareLaunchArgument("real_trim_yaw_tolerance_deg", default_value="1.5"),
            DeclareLaunchArgument("field_origin_offset_x", default_value="0.0"),
            DeclareLaunchArgument("field_origin_offset_y", default_value="0.0"),
            DeclareLaunchArgument("field_origin_offset_yaw", default_value="0.0"),
            DeclareLaunchArgument("vision_alignment", default_value="true"),
            DeclareLaunchArgument("vision_timeout_sec", default_value="12.0"),
            DeclareLaunchArgument("moving_fire_lead", default_value="0.0"),
            DeclareLaunchArgument("rotating_fire_lead", default_value="0.0"),
            DeclareLaunchArgument("rotating_fire_x_tol", default_value="0.015"),
            DeclareLaunchArgument("rotating_cross_tol", default_value="0.010"),
            DeclareLaunchArgument("moving_cross_tol", default_value="0.010"),
            DeclareLaunchArgument("hub_smooth_alpha", default_value="0.25"),
            DeclareLaunchArgument("direct_bay_transfer", default_value="true"),
            DeclareLaunchArgument("direct_bay_speed", default_value="0.60"),
            DeclareLaunchArgument("omni_cruise_speed", default_value="0.68"),
            DeclareLaunchArgument("omni_corner_speed", default_value="0.34"),
            DeclareLaunchArgument("fast_omni_executor", default_value="true"),
            DeclareLaunchArgument("rotating_y_high", default_value="-0.28"),
            DeclareLaunchArgument("rotating_y_low", default_value="-0.50"),
            DeclareLaunchArgument("rotating_use_y", default_value="true"),
            DeclareLaunchArgument("moving_stable_frames", default_value="2"),
            DeclareLaunchArgument("skip_moving_center_align", default_value="false"),
            DeclareLaunchArgument("align_clue_board", default_value="true"),
            DeclareLaunchArgument("vision_lateral_tolerance", default_value="0.010"),
            DeclareLaunchArgument("real_waypoints_file", default_value="/ws/real_maps/real_waypoints.yaml"),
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
                        "start_trigger_file": LaunchConfiguration("start_trigger_file"),
                        "mock_clue": ParameterValue(
                            LaunchConfiguration("mock_clue"), value_type=bool
                        ),
                        "clue_settle": ParameterValue(
                            LaunchConfiguration("clue_settle"), value_type=float
                        ),
                        "navigation_timeout_sec": ParameterValue(
                            LaunchConfiguration("navigation_timeout_sec"), value_type=float
                        ),
                        "post_shot_dwell_sec": ParameterValue(
                            LaunchConfiguration("post_shot_dwell_sec"), value_type=float
                        ),
                        "allow_ring_blind_fire": ParameterValue(
                            LaunchConfiguration("allow_ring_blind_fire"), value_type=bool
                        ),
                        "real_trim_pos_tolerance": ParameterValue(
                            LaunchConfiguration("real_trim_pos_tolerance"), value_type=float
                        ),
                        "real_trim_yaw_tolerance_deg": ParameterValue(
                            LaunchConfiguration("real_trim_yaw_tolerance_deg"), value_type=float
                        ),
                        "field_origin_offset_x": ParameterValue(
                            LaunchConfiguration("field_origin_offset_x"), value_type=float
                        ),
                        "field_origin_offset_y": ParameterValue(
                            LaunchConfiguration("field_origin_offset_y"), value_type=float
                        ),
                        "field_origin_offset_yaw": ParameterValue(
                            LaunchConfiguration("field_origin_offset_yaw"), value_type=float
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
                        "rotating_fire_x_tol": ParameterValue(LaunchConfiguration("rotating_fire_x_tol"), value_type=float),
                        "rotating_cross_tol": ParameterValue(LaunchConfiguration("rotating_cross_tol"), value_type=float),
                        "moving_cross_tol": ParameterValue(LaunchConfiguration("moving_cross_tol"), value_type=float),
                        "hub_smooth_alpha": ParameterValue(LaunchConfiguration("hub_smooth_alpha"), value_type=float),
                        "direct_bay_transfer": ParameterValue(LaunchConfiguration("direct_bay_transfer"), value_type=bool),
                        "direct_bay_speed": ParameterValue(LaunchConfiguration("direct_bay_speed"), value_type=float),
                        "rotating_y_high": ParameterValue(
                            LaunchConfiguration("rotating_y_high"), value_type=float
                        ),
                        "rotating_y_low": ParameterValue(LaunchConfiguration("rotating_y_low"), value_type=float),
                        "rotating_use_y": ParameterValue(LaunchConfiguration("rotating_use_y"), value_type=bool),
                        "moving_stable_frames": ParameterValue(LaunchConfiguration("moving_stable_frames"), value_type=int),
                        "skip_moving_center_align": ParameterValue(LaunchConfiguration("skip_moving_center_align"), value_type=bool),
                        "align_clue_board": ParameterValue(LaunchConfiguration("align_clue_board"), value_type=bool),
                        "vision_lateral_tolerance": ParameterValue(LaunchConfiguration("vision_lateral_tolerance"), value_type=float),
                        "real_waypoints_file": LaunchConfiguration("real_waypoints_file"),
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
