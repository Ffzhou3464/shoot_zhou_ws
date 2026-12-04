from pathlib import Path
import os
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_setup(context, *args, **kwargs):
    bringup_share = Path(get_package_share_directory("shoot_bringup"))
    model_share = Path(get_package_share_directory("abot_model"))
    urdf_file = model_share / "urdf" / "abot_model.urdf"
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    realistic_sim = LaunchConfiguration("realistic_sim").perform(context).lower() == "true"
    sim_seed = int(LaunchConfiguration("sim_seed").perform(context))
    scan_source = LaunchConfiguration("scan_source").perform(context).lower()
    render_engine = LaunchConfiguration("render_engine").perform(context).lower()
    if scan_source not in {"map", "gazebo"}:
        raise RuntimeError("scan_source must be 'map' or 'gazebo'")
    if render_engine not in {"ogre", "ogre2"}:
        raise RuntimeError("render_engine must be 'ogre' or 'ogre2'")
    if scan_source == "gazebo" and render_engine != "ogre2":
        raise RuntimeError("The Gazebo GPU lidar path requires render_engine:=ogre2")
    model_file = model_share / ("model.sdf" if scan_source == "map" else "model_gazebo.sdf")
    world_file = bringup_share / "worlds" / "shoot_world_{}.sdf".format(render_engine)

    gz_args = "-r {} {}".format(
        "-s --headless-rendering" if headless else "",
        shlex.quote(str(world_file)),
    ).strip()
    gz_launch = Path(get_package_share_directory("ros_gz_sim")) / "launch" / "gz_sim.launch.py"

    description = urdf_file.read_text(encoding="utf-8-sig")
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        parameters=[{"robot_description": description, "use_sim_time": True}],
        output="screen",
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[{"use_sim_time": True}],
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
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    map_to_odom_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="simulation_map_to_odom",
        arguments=[
            "--x", "-1.58", "--y", "1.62", "--z", "0",
            "--roll", "0", "--pitch", "0", "--yaw", "-1.57079632679",
            "--frame-id", "map", "--child-frame-id", "odom",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )
    bridge_args = [
        "/world/shoot_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        "/sim/ground_truth_odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        "/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
        "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        "/world/shoot_world/model/shoot_rotating_target/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model",
        "/world/shoot_world/model/shoot_moving_target/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model",
        "/model/shoot_rotating_target/joint/rotor_joint/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
        "/model/shoot_moving_target/joint/moving_slide/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
    ]
    if scan_source == "gazebo":
        bridge_args.append("/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan")

    bridge_remappings = [
        ("/world/shoot_world/clock", "/clock"),
        ("/camera/camera_info", "/camera/gz_camera_info"),
        ("/world/shoot_world/model/shoot_rotating_target/joint_state", "/shoot_sim/rotating_joint_state"),
        ("/world/shoot_world/model/shoot_moving_target/joint_state", "/shoot_sim/moving_joint_state"),
    ]
    if realistic_sim:
        bridge_remappings.extend([
            ("/imu/data", "/sim/raw_imu"),
            ("/cmd_vel", "/sim/cmd_vel_delayed"),
        ])

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        arguments=bridge_args,
        parameters=[{"use_sim_time": True}],
        remappings=bridge_remappings,
        output="screen",
    )
    shoot_sim = Node(
        package="shoot_bringup",
        executable="shoot_sim.py",
        name="shoot_sim",
        parameters=[
            {
                "use_sim_time": True,
                "projectile_speed": ParameterValue(LaunchConfiguration("projectile_speed"), value_type=float),
                "rotation_speed": ParameterValue(LaunchConfiguration("rotation_speed"), value_type=float),
                "moving_speed": ParameterValue(LaunchConfiguration("moving_speed"), value_type=float),
                "moving_travel": ParameterValue(LaunchConfiguration("moving_travel"), value_type=float),
                "trigger_delay_s": 0.09 if realistic_sim else 0.0,
                "spread_yaw_deg": 0.6 if realistic_sim else 0.0,
                "spread_pitch_deg": 0.4 if realistic_sim else 0.0,
                "seed": sim_seed,
                "check_collisions": True,
            }
        ],
        output="screen",
    )
    target_motion = Node(
        package="shoot_bringup",
        executable="target_motion.py",
        name="shoot_target_motion",
        parameters=[
            {
                "use_sim_time": True,
                "rotation_speed": ParameterValue(LaunchConfiguration("rotation_speed"), value_type=float),
                "moving_speed": ParameterValue(LaunchConfiguration("moving_speed"), value_type=float),
                "moving_travel": ParameterValue(LaunchConfiguration("moving_travel"), value_type=float),
            }
        ],
        output="screen",
    )
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[str(bringup_share / "config" / "ekf.yaml"), {"use_sim_time": True}],
        remappings=[("odometry/filtered", "/odom")],
        output="screen",
    )
    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz_launch)),
        launch_arguments={
            "gz_args": gz_args,
            "on_exit_shutdown": "true",
        }.items(),
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        name="spawn_abot",
        arguments=[
            "-world", "shoot_world",
            "-file", str(model_file),
            "-name", "abot",
            "-x", "-1.58",
            "-y", "1.62",
            "-z", "0.016",
            "-Y", "-1.57079632679",
        ],
        output="screen",
    )
    map_scan = Node(
        package="shoot_bringup",
        executable="map_scan.py",
        name="static_map_scan",
        parameters=[
            {
                "use_sim_time": True,
                "map_yaml": str(bringup_share / "maps" / "shoot.yaml"),
                "noise_enabled": realistic_sim,
                "seed": sim_seed,
            }
        ],
        output="screen",
    )
    truth_odom = Node(
        package="shoot_bringup",
        executable="truth_odom.py",
        name="truth_odometry",
        parameters=[
            {
                "use_sim_time": True,
                "noise_enabled": realistic_sim,
                "seed": sim_seed,
            }
        ],
        output="screen",
    )
    disturbance = Node(
        package="shoot_bringup",
        executable="sim_disturbance.py",
        name="simulation_disturbance",
        parameters=[{"use_sim_time": True, "seed": sim_seed}],
        output="screen",
    )

    actions = [
        SetEnvironmentVariable("GZ_PARTITION", "shoot_zhou_ws_jazzy"),
        SetEnvironmentVariable(
            "GZ_SIM_RESOURCE_PATH",
            str(bringup_share / "models") + (":" + os.environ["GZ_SIM_RESOURCE_PATH"] if os.environ.get("GZ_SIM_RESOURCE_PATH") else ""),
        ),
        bridge,
        robot_state_publisher,
        joint_state_publisher,
        camera_optical_tf,
    ]
    if not realistic_sim:
        actions.append(map_to_odom_tf)
    actions.extend([
        shoot_sim,
        target_motion,
        ekf,
        gz_server,
        TimerAction(period=5.0, actions=[spawn]),
        truth_odom,
    ])
    if realistic_sim:
        actions.append(disturbance)
    if scan_source == "map":
        actions.append(map_scan)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "headless",
            default_value="true",
            description="Run Gazebo without its GUI while retaining server-side sensor rendering",
        ),
        DeclareLaunchArgument(
            "scan_source",
            default_value="map",
            description="Laser scan input: map ray-cast for this simulation, or Gazebo GPU lidar",
        ),
        DeclareLaunchArgument(
            "render_engine",
            default_value="ogre",
            description="Gazebo sensor renderer: ogre for VM compatibility or ogre2 for GPU lidar",
        ),
        DeclareLaunchArgument(
            "realistic_sim",
            default_value="false",
            description="Enable seeded odometry, scan, IMU and actuator disturbances with AMCL TF",
        ),
        DeclareLaunchArgument("sim_seed", default_value="42"),
        DeclareLaunchArgument("rotation_speed", default_value="1.0"),
        DeclareLaunchArgument("moving_speed", default_value="0.25"),
        DeclareLaunchArgument("moving_travel", default_value="0.15"),
        DeclareLaunchArgument("projectile_speed", default_value="15.0"),
        OpaqueFunction(function=launch_setup),
    ])
