import sys

from ament_index_python.packages import get_packages_with_prefixes
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def build_lidar(context, *args, **kwargs):
    packages = get_packages_with_prefixes()
    if "rplidar_ros" in packages:
        package, executable = "rplidar_ros", "rplidar_node"
        parameters = {"channel_type": "serial"}
    elif "sllidar_ros2" in packages:
        package, executable = "sllidar_ros2", "sllidar_node"
        parameters = {"channel_type": "serial"}
    else:
        raise RuntimeError("Neither rplidar_ros nor sllidar_ros2 is installed")

    serial_port = LaunchConfiguration("serial_port").perform(context)
    serial_baudrate = int(LaunchConfiguration("serial_baudrate").perform(context))
    scan_topic = LaunchConfiguration("scan_topic").perform(context)
    parameters.update({
        "serial_port": serial_port,
        "serial_baudrate": serial_baudrate,
        "frame_id": LaunchConfiguration("frame_id"),
        "inverted": False,
        "angle_compensate": True,
    })
    scan_mode = LaunchConfiguration("scan_mode").perform(context).strip()
    if scan_mode:
        parameters["scan_mode"] = scan_mode
    try:
        scan_frequency = float(LaunchConfiguration("scan_frequency").perform(context))
    except ValueError:
        scan_frequency = 0.0
    if scan_frequency > 0.0:
        parameters["scan_frequency"] = scan_frequency

    # Stop any continuous scan stream left by an ungraceful shutdown before opening the SDK channel.
    reset_script = (
        "import os, sys, termios, time\n"
        "port, baud = sys.argv[1], int(sys.argv[2])\n"
        "if not os.path.exists(port):\n"
        "    sys.exit(0)\n"
        "baud_map = {baud: value for baud, value in (\n"
        "    (115200, getattr(termios, 'B115200', None)),\n"
        "    (230400, getattr(termios, 'B230400', None)),\n"
        "    (256000, getattr(termios, 'B256000', None)),\n"
        "    (1000000, getattr(termios, 'B1000000', None)),\n"
        ") if value is not None}\n"
        "fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)\n"
        "try:\n"
        "    attrs = termios.tcgetattr(fd)\n"
        "    attrs[0] = 0; attrs[1] = 0\n"
        "    attrs[2] = termios.CS8 | termios.CLOCAL | termios.CREAD\n"
        "    attrs[3] = 0\n"
        "    attrs[4] = attrs[5] = baud_map.get(baud, termios.B115200)\n"
        "    termios.tcsetattr(fd, termios.TCSANOW, attrs)\n"
        "    os.write(fd, b'\\xA5\\x25')\n"
        "    time.sleep(0.05)\n"
        "    termios.tcflush(fd, termios.TCIOFLUSH)\n"
        "finally:\n"
        "    os.close(fd)\n"
        "time.sleep(0.05)\n"
    )
    reset_process = ExecuteProcess(
        cmd=[sys.executable, "-c", reset_script, serial_port, str(serial_baudrate)],
        output="screen",
    )
    lidar_node = Node(
        package=package,
        executable=executable,
        name="rplidar_node" if package == "rplidar_ros" else "sllidar_node",
        output="screen",
        parameters=[parameters],
        remappings=[("scan", scan_topic)],
    )
    return [
        reset_process,
        RegisterEventHandler(
            OnProcessExit(target_action=reset_process, on_exit=[lidar_node])
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("serial_port", default_value="/dev/rplidar"),
        DeclareLaunchArgument("serial_baudrate", default_value="1000000"),
        DeclareLaunchArgument("scan_mode", default_value="DenseBoost"),
        DeclareLaunchArgument("scan_frequency", default_value="10.0"),
        DeclareLaunchArgument("frame_id", default_value="laser_link"),
        DeclareLaunchArgument("scan_topic", default_value="scan"),
        OpaqueFunction(function=build_lidar),
    ])
