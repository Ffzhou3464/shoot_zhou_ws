from ament_index_python.packages import get_packages_with_prefixes
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def build_lidar(context, *args, **kwargs):
    packages = get_packages_with_prefixes()
    if "rplidar_ros" in packages:
        package, executable = "rplidar_ros", "rplidar_composition"
        parameters = {}
    elif "sllidar_ros2" in packages:
        package, executable = "sllidar_ros2", "sllidar_node"
        parameters = {"channel_type": "serial"}
    else:
        raise RuntimeError("Neither rplidar_ros nor sllidar_ros2 is installed")
    parameters.update({
        "serial_port": LaunchConfiguration("serial_port"),
        "serial_baudrate": ParameterValue(LaunchConfiguration("serial_baudrate"), value_type=int),
        "frame_id": LaunchConfiguration("frame_id"),
        "inverted": False,
        "angle_compensate": True,
    })
    return [Node(
        package=package,
        executable=executable,
        name="rplidar_node" if package == "rplidar_ros" else "sllidar_node",
        output="screen",
        parameters=[parameters],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/rplidar"),
        DeclareLaunchArgument("serial_baudrate", default_value="115200"),
        DeclareLaunchArgument("frame_id", default_value="laser_link"),
        OpaqueFunction(function=build_lidar),
    ])
