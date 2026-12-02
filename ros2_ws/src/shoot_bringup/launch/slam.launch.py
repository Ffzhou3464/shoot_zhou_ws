from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = Path(get_package_share_directory("shoot_bringup"))
    sim = Path(get_package_share_directory("shoot_bringup")) / "launch" / "sim.launch.py"
    params = share / "config" / "slam_toolbox.yaml"
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("render_engine", default_value="ogre"),
        DeclareLaunchArgument("scan_source", default_value="map"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim)),
            launch_arguments={
                "headless": LaunchConfiguration("headless"),
                "render_engine": LaunchConfiguration("render_engine"),
                "scan_source": LaunchConfiguration("scan_source"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(Path(get_package_share_directory("slam_toolbox")) / "launch" / "online_async_launch.py")
            ),
            launch_arguments={"use_sim_time": "true", "slam_params_file": str(params)}.items(),
        ),
    ])
