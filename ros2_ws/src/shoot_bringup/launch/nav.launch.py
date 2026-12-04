from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = Path(get_package_share_directory("shoot_bringup"))
    fastdds_profile = bringup_share / "config" / "fastdds_local_shm.xml"
    nav2_share = Path(get_package_share_directory("nav2_bringup"))
    sim_launch = bringup_share / "launch" / "sim.launch.py"
    vision_launch = Path(get_package_share_directory("shoot_vision_ros2")) / "launch" / "vision.launch.py"
    nav2_launch = nav2_share / "launch" / "bringup_launch.py"
    map_file = bringup_share / "maps" / "shoot.yaml"
    params_file = bringup_share / "config" / "nav2_params.yaml"
    realistic_params_file = bringup_share / "config" / "nav2_params_realistic.yaml"
    rviz_file = nav2_share / "rviz" / "nav2_default_view.rviz"

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim_launch)),
        launch_arguments={
            "headless": LaunchConfiguration("headless"),
            "scan_source": LaunchConfiguration("scan_source"),
            "render_engine": LaunchConfiguration("render_engine"),
            "realistic_sim": LaunchConfiguration("realistic_sim"),
            "sim_seed": LaunchConfiguration("sim_seed"),
        }.items(),
    )

    def navigation(params_path, condition):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav2_launch)),
            launch_arguments={
                "map": str(map_file),
                "params_file": str(params_path),
                "use_sim_time": "true",
                "slam": "False",
                "autostart": "true",
                "use_composition": "False",
            }.items(),
            condition=condition,
        )
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(vision_launch)),
        launch_arguments={
            "use_sim_time": "true",
            "clue_service": LaunchConfiguration("use_clue_vision"),
            "target_detection": "true",
            "calibrate_camera_info": "true",
            "illumination_preprocess": LaunchConfiguration("illumination_preprocess"),
            "simulation_mode": "true",
            "target_processing_rate": "10.0",
            # The simulated camera supplies its own intrinsics; the real calibration
            # is still published separately for hardware runs.
            "target_camera_info_topic": "/camera/gz_camera_info",
            "target_tag_size": "0.04921875",
        }.items(),
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", str(rviz_file)],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable("FASTRTPS_DEFAULT_PROFILES_FILE", str(fastdds_profile)),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("scan_source", default_value="map"),
        DeclareLaunchArgument("render_engine", default_value="ogre"),
        DeclareLaunchArgument("realistic_sim", default_value="false"),
        DeclareLaunchArgument("sim_seed", default_value="42"),
        DeclareLaunchArgument("use_clue_vision", default_value="true"),
        DeclareLaunchArgument("illumination_preprocess", default_value="true"),
        sim,
        vision,
        TimerAction(
            period=8.0,
            actions=[
                navigation(params_file, UnlessCondition(LaunchConfiguration("realistic_sim"))),
                navigation(realistic_params_file, IfCondition(LaunchConfiguration("realistic_sim"))),
            ],
        ),
        rviz,
    ])
